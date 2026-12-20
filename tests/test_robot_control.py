
import math
import os
import tempfile
import unittest

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from fastapi import HTTPException

from backend.robot_mqtt_consumer import init_db, save_message
from backend.routes import robots
from scripts.pi_robot_bridge import (
    build_command_ack_payload,
    build_heartbeat_payload,
    build_pose_payload,
    build_status_payload,
    classify_clearance_m,
    estimate_corridor_clearance_m,
)


def fake_request(host="127.0.0.1"):
    return SimpleNamespace(client=SimpleNamespace(host=host))


class TestRobotControlAndClearance(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.db_path = Path(self.tmpdir.name) / "robot_live.sqlite3"
        init_db(self.db_path)
        self.prev_env = os.environ.get("ROBOT_LIVE_DB_PATH")
        os.environ["ROBOT_LIVE_DB_PATH"] = str(self.db_path)

    def tearDown(self):
        if self.prev_env is None:
            os.environ.pop("ROBOT_LIVE_DB_PATH", None)
        else:
            os.environ["ROBOT_LIVE_DB_PATH"] = self.prev_env
        self.tmpdir.cleanup()

    def _seed_online_fresh_robot(self):
        save_message(
            "status",
            build_status_payload("robot01", "ONLINE"),
            db_path=self.db_path,
        )
        save_message(
            "heartbeat",
            build_heartbeat_payload("robot01", tf_available=True),
            db_path=self.db_path,
        )
        save_message(
            "pose",
            build_pose_payload("robot01", "map", 0.5, 0.5, 0.0, 0.1),
            db_path=self.db_path,
        )

    def test_lidar_corridor_clearance_classification(self):
        # 1. Clear corridor (all hits > 3.0m away -> outside 2.5m forward box)
        n = 61
        angle_min = -math.radians(60)
        inc = math.radians(120) / (n - 1)
        open_ranges = [4.0] * n
        c_open, rays = estimate_corridor_clearance_m(
            open_ranges, angle_min, inc, 0.1, 10.0
        )
        self.assertGreaterEqual(rays, 50)
        self.assertIsNotNone(c_open)
        self.assertGreaterEqual(c_open, 1.90)
        self.assertEqual(classify_clearance_m(c_open), "OPEN")

        # 2. Blocked corridor: obstacle wall right across front at 1.2m
        blocked_ranges = [1.2] * n
        c_blocked, _ = estimate_corridor_clearance_m(
            blocked_ranges, angle_min, inc, 0.1, 10.0
        )
        self.assertIsNotNone(c_blocked)
        self.assertLess(c_blocked, 0.60)
        self.assertEqual(classify_clearance_m(c_blocked), "BLOCKED")

        # 3. Missing / all inf scan -> UNKNOWN
        c_unk, _ = estimate_corridor_clearance_m(
            [float("inf")] * n, angle_min, inc, 0.1, 10.0
        )
        self.assertIsNone(c_unk)
        self.assertEqual(classify_clearance_m(c_unk), "UNKNOWN")

    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_estop_blocks_goal_until_cleared(self, mock_pub):
        self._seed_online_fresh_robot()

        # Engage E-STOP
        res = robots.trigger_estop(
            "robot01",
            robots.EstopInput(action="STOP", reason="Test emergency"),
            fake_request(),
        )
        self.assertTrue(res["estop_active"])
        mock_pub.assert_called_once()
        self.assertEqual(
            mock_pub.call_args.args[0], "firescout/robot/robot01/estop"
        )

        # Goal must be blocked by E-STOP interlock (409)
        with self.assertRaises(HTTPException) as ctx:
            robots.send_robot_goal(
                "robot01",
                robots.GoalInput(x=1.5, y=0.5, yaw=0.0),
                fake_request(),
            )
        self.assertEqual(ctx.exception.status_code, 409)

        # Clear E-STOP -> Goal now succeeds
        robots.trigger_estop(
            "robot01",
            robots.EstopInput(action="CLEAR", reason="Safe to resume"),
            fake_request(),
        )
        goal_res = robots.send_robot_goal(
            "robot01",
            robots.GoalInput(x=1.5, y=0.5, yaw=0.0),
            fake_request(),
        )
        self.assertEqual(goal_res["status"], "DISPATCHED")
        self.assertAlmostEqual(goal_res["distance_m"], 1.0, places=2)

    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_goal_rejects_remote_host_and_far_distance(self, mock_pub):
        self._seed_online_fresh_robot()

        with self.assertRaises(HTTPException) as ctx_host:
            robots.send_robot_goal(
                "robot01",
                robots.GoalInput(x=1.0, y=0.5, yaw=0.0),
                fake_request(host="10.81.124.99"),
            )
        self.assertEqual(ctx_host.exception.status_code, 403)

        with self.assertRaises(HTTPException) as ctx_far:
            robots.send_robot_goal(
                "robot01",
                robots.GoalInput(x=50.0, y=0.5, yaw=0.0),
                fake_request(),
            )
        self.assertEqual(ctx_far.exception.status_code, 422)
        mock_pub.assert_not_called()

    def test_command_ack_ingestion_with_clearance(self):
        self._seed_online_fresh_robot()

        ack = build_command_ack_payload(
            robot_id="robot01",
            command_id="ins_123456",
            status="SUCCEEDED",
            detail="LiDAR clearance=0.42m (BLOCKED)",
            estop_active=False,
            clearance_m=0.42,
            edge_state="BLOCKED",
            edge_id="edge_A1_A2",
        )
        save_message("command_ack", ack, db_path=self.db_path)

        state = robots.get_robot("robot01")
        last_cmd = state["control"]["last_command"]
        self.assertEqual(last_cmd["command_id"], "ins_123456")
        self.assertEqual(last_cmd["status"], "SUCCEEDED")
        self.assertAlmostEqual(last_cmd["clearance_m"], 0.42)
        self.assertEqual(last_cmd["edge_state"], "BLOCKED")


if __name__ == "__main__":
    unittest.main(verbosity=2)
