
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
    build_collision_payload,
    build_command_ack_payload,
    build_heartbeat_payload,
    build_pose_payload,
    build_status_payload,
    classify_clearance_m,
    estimate_corridor_clearance_m,
    parse_teleop_payload,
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
        robots._TELEOP_CLIENT_STATE.clear()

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

    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_mode_switch_and_wasd_teleop_interlocks(self, mock_pub):
        self._seed_online_fresh_robot()

        # Default mode is AUTO_NODE_NAV -> non-stop WASD teleop must be rejected (409)
        with self.assertRaises(HTTPException) as ctx:
            robots.send_robot_teleop(
                "robot01",
                robots.TeleopInput(keys=["W"], speed_scale=0.75, ttl_ms=450),
                fake_request(),
            )
        self.assertEqual(ctx.exception.status_code, 409)

        # Switch to MANUAL_WASD -> cancels Nav2 and unlocks WASD
        mode_res = robots.set_robot_mode(
            "robot01",
            robots.ModeInput(mode="MANUAL_WASD"),
            fake_request(),
        )
        self.assertEqual(mode_res["control_mode"], "MANUAL_WASD")

        # Now Nav2 goal must be blocked by mode interlock (409)
        with self.assertRaises(HTTPException) as ctx_goal:
            robots.send_robot_goal(
                "robot01",
                robots.GoalInput(x=1.0, y=0.5, yaw=0.0),
                fake_request(),
            )
        self.assertEqual(ctx_goal.exception.status_code, 409)

        # WASD teleop now succeeds and matches pi_robot_bridge.parse_teleop_payload
        mock_pub.reset_mock()
        teleop_res = robots.send_robot_teleop(
            "robot01",
            robots.TeleopInput(keys=["W", "A"], speed_scale=0.5, ttl_ms=450),
            fake_request(),
        )
        self.assertFalse(teleop_res["stopped"])
        self.assertEqual(teleop_res["keys"], ["W", "A"])

        topic, payload = mock_pub.call_args.args[:2]
        self.assertEqual(topic, "firescout/robot/robot01/teleop")
        parsed = parse_teleop_payload(payload, expected_robot_id="robot01")
        self.assertIsNotNone(parsed)
        lin, ang, ttl = parsed
        self.assertAlmostEqual(lin, 0.10, places=3)
        self.assertAlmostEqual(ang, 0.625, places=3)
        self.assertAlmostEqual(ttl, 0.45, places=2)

        # Engage E-STOP -> WASD teleop must be blocked immediately (409)
        robots.trigger_estop(
            "robot01",
            robots.EstopInput(action="STOP", reason="Test E-STOP"),
            fake_request(),
        )
        with self.assertRaises(HTTPException) as ctx_estop:
            robots.send_robot_teleop(
                "robot01",
                robots.TeleopInput(keys=["W"]),
                fake_request(),
            )
        self.assertEqual(ctx_estop.exception.status_code, 409)

    @patch("backend.routes.robots.get_sensor_node_for_nav")
    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_auto_navigate_to_node_computes_standoff(self, mock_pub, mock_node):
        self._seed_online_fresh_robot()  # robot at (0.5, 0.5)

        # Node at (2.5, 0.5) -> 2.0m east; with 0.8m standoff -> target (1.7, 0.5, yaw=0)
        mock_node.return_value = {
            "node_id": "firescout_node_01",
            "map_id": "live_robot01",
            "map_x": 2.5,
            "map_y": 0.5,
            "map_frame": "map",
        }
        res = robots.navigate_robot_to_node(
            "robot01",
            robots.NavigateToNodeInput(node_id="firescout_node_01", standoff_m=0.8),
            fake_request(),
        )
        self.assertEqual(res["status"], "DISPATCHED")
        self.assertAlmostEqual(res["target_pose"]["x"], 1.7, places=3)
        self.assertAlmostEqual(res["target_pose"]["y"], 0.5, places=3)
        self.assertAlmostEqual(res["target_pose"]["yaw"], 0.0, places=3)
        self.assertAlmostEqual(res["travel_distance_m"], 1.2, places=3)

        # Unplaced node -> 422
        mock_node.return_value = {
            "node_id": "firescout_node_02",
            "map_id": None,
            "map_x": None,
            "map_y": None,
            "map_frame": "map",
        }
        with self.assertRaises(HTTPException) as ctx:
            robots.navigate_robot_to_node(
                "robot01",
                robots.NavigateToNodeInput(node_id="firescout_node_02"),
                fake_request(),
            )
        self.assertEqual(ctx.exception.status_code, 422)

    def test_collision_monitor_event_heartbeat_and_offline_reset(self):
        self._seed_online_fresh_robot()

        # 1. Collision STOP event from Pi
        save_message(
            "collision",
            build_collision_payload(
                robot_id="robot01",
                action_type=1,
                polygon_name="PolygonStop",
                mode="teleop",
                collision_monitor_active=True,
            ),
            db_path=self.db_path,
        )
        c1 = robots.get_robot("robot01")["collision"]
        self.assertTrue(c1["monitor_active"])
        self.assertTrue(c1["blocked"])
        self.assertTrue(c1["active"])
        self.assertEqual(c1["action"], "STOP")
        self.assertEqual(c1["polygon_name"], "PolygonStop")
        self.assertEqual(c1["mode"], "teleop")

        # 2. Heartbeat clears collision when area is clear
        save_message(
            "heartbeat",
            build_heartbeat_payload(
                robot_id="robot01",
                tf_available=True,
                collision_blocked=False,
                collision_action="CLEAR",
                collision_polygon="",
                collision_monitor_active=True,
            ),
            db_path=self.db_path,
        )
        c2 = robots.get_robot("robot01")["collision"]
        self.assertTrue(c2["monitor_active"])
        self.assertFalse(c2["blocked"])
        self.assertFalse(c2["active"])
        self.assertEqual(c2["action"], "CLEAR")

        # 3. Robot goes OFFLINE -> collision state becomes stale & inactive
        save_message(
            "status",
            build_status_payload("robot01", "OFFLINE"),
            db_path=self.db_path,
        )
        c3 = robots.get_robot("robot01")["collision"]
        self.assertTrue(c3["stale"])
        self.assertFalse(c3["monitor_active"])
        self.assertFalse(c3["blocked"])

    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_initial_pose_global_loc_and_waypoints_with_progress_ack(self, mock_pub):
        self._seed_online_fresh_robot()

        # 1. SET_INITIAL_POSE
        init_res = robots.set_robot_initial_pose(
            "robot01",
            robots.InitialPoseInput(x=0.2, y=-0.3, yaw=1.57),
            fake_request(),
        )
        self.assertEqual(init_res["status"], "DISPATCHED")
        topic, payload = mock_pub.call_args.args[:2]
        self.assertEqual(topic, "firescout/robot/robot01/command")
        self.assertEqual(payload["command_type"], "SET_INITIAL_POSE")
        self.assertAlmostEqual(payload["pose"]["x"], 0.2)

        # 2. GLOBAL_LOCALIZATION
        gloc_res = robots.trigger_global_localization("robot01", fake_request())
        self.assertEqual(gloc_res["status"], "DISPATCHED")
        self.assertEqual(
            mock_pub.call_args.args[1]["command_type"], "GLOBAL_LOCALIZATION"
        )

        # 3. NAVIGATE_WAYPOINTS
        wps_res = robots.send_robot_waypoints(
            "robot01",
            robots.WaypointsInput(
                waypoints=[
                    robots.WaypointPose(x=1.0, y=0.5, yaw=0.0),
                    robots.WaypointPose(x=2.0, y=1.0, yaw=0.7),
                ],
                loops=1,
            ),
            fake_request(),
        )
        self.assertEqual(wps_res["status"], "DISPATCHED")
        self.assertEqual(wps_res["waypoint_total"], 2)
        self.assertEqual(
            mock_pub.call_args.args[1]["command_type"], "NAVIGATE_WAYPOINTS"
        )
        self.assertEqual(mock_pub.call_args.args[1]["number_of_loops"], 1)

        # 4. IN_PROGRESS & SUCCEEDED waypoint ACK ingestion
        save_message(
            "command_ack",
            build_command_ack_payload(
                robot_id="robot01",
                command_id=wps_res["command_id"],
                status="IN_PROGRESS",
                detail="Navigating to waypoint 2/2",
                estop_active=False,
                waypoint_index=1,
                waypoint_total=2,
            ),
            db_path=self.db_path,
        )
        last_cmd = robots.get_robot("robot01")["control"]["last_command"]
        self.assertEqual(last_cmd["status"], "IN_PROGRESS")
        self.assertEqual(last_cmd["waypoint_index"], 1)
        self.assertEqual(last_cmd["waypoint_total"], 2)

        save_message(
            "command_ack",
            build_command_ack_payload(
                robot_id="robot01",
                command_id=wps_res["command_id"],
                status="SUCCEEDED",
                detail="Finished 2 waypoints (missed indices: [1])",
                estop_active=False,
                waypoint_total=2,
                missed_waypoints=[1],
            ),
            db_path=self.db_path,
        )
        done_cmd = robots.get_robot("robot01")["control"]["last_command"]
        self.assertEqual(done_cmd["status"], "SUCCEEDED")
        self.assertEqual(done_cmd["missed_waypoints"], [1])

    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_teleop_immediate_stop_payload_and_race_guard(self, mock_pub):
        self._seed_online_fresh_robot()
        robots.set_robot_mode(
            "robot01",
            robots.ModeInput(mode="MANUAL_WASD"),
            fake_request(),
        )
        mock_pub.reset_mock()

        # 1. Release stop publishes exact {"robot_id": "robot01", "stop": True} with qos=1
        stop_res = robots.send_robot_teleop(
            "robot01",
            robots.TeleopInput(keys=[], stop=True, seq=2, session_id="sess_a"),
            fake_request(),
        )
        self.assertTrue(stop_res["stopped"])
        mock_pub.assert_called_once_with(
            "firescout/robot/robot01/teleop",
            {"robot_id": "robot01", "stop": True},
            qos=1,
        )
        parsed = parse_teleop_payload(
            mock_pub.call_args.args[1], expected_robot_id="robot01"
        )
        self.assertIsNotNone(parsed)
        self.assertEqual((parsed[0], parsed[1]), (0.0, 0.0))

        # 2. Out-of-order HTTP race: an older move (seq=1) arriving AFTER stop (seq=2)
        #    must be dropped immediately before publishing to MQTT.
        mock_pub.reset_mock()
        ooo_res = robots.send_robot_teleop(
            "robot01",
            robots.TeleopInput(
                keys=["W"], speed_scale=0.75, ttl_ms=180, seq=1, session_id="sess_a"
            ),
            fake_request(),
        )
        self.assertTrue(ooo_res["stopped"])
        self.assertTrue(ooo_res.get("dropped_stale"))
        mock_pub.assert_not_called()

        # 3. If a stop arrives while an in-flight move is checking DB state,
        #    the stale move must be dropped rather than published after stop.
        mock_pub.reset_mock()
        real_get_robot = robots.get_robot

        def get_robot_with_concurrent_stop(robot_id: str):
            state = real_get_robot(robot_id)
            robots.send_robot_teleop(
                robot_id,
                robots.TeleopInput(keys=[], stop=True, seq=4, session_id="sess_a"),
                fake_request(),
            )
            return state

        with patch(
            "backend.routes.robots.get_robot",
            side_effect=get_robot_with_concurrent_stop,
        ):
            stale_res = robots.send_robot_teleop(
                "robot01",
                robots.TeleopInput(
                    keys=["W"], speed_scale=0.75, ttl_ms=180, seq=3, session_id="sess_a"
                ),
                fake_request(),
            )

        self.assertTrue(stale_res["stopped"])
        # Only the stop packet was published; the stale "W" move was dropped.
        mock_pub.assert_called_once_with(
            "firescout/robot/robot01/teleop",
            {"robot_id": "robot01", "stop": True},
            qos=1,
        )

    @patch("backend.routes.robots.get_alerting_placed_nodes")
    @patch("backend.routes.robots.publish_robot_mqtt")
    def test_mode3_auto_alert_response_fire_and_gas_interlocks(
        self, mock_pub, mock_alerts
    ):
        self._seed_online_fresh_robot()  # robot at (0.5, 0.5)

        gas_alert = {
            "node_id": "firescout_node_01",
            "map_id": "live_robot01",
            "map_x": 2.5,
            "map_y": 0.5,
            "state": "POSSIBLE_GAS_LEAK",
            "label": "Possible Gas Leak",
            "confidence": 0.79,
        }
        fire_alert = {
            "node_id": "firescout_node_02",
            "map_id": "live_robot01",
            "map_x": 0.5,
            "map_y": 2.5,
            "state": "POSSIBLE_FIRE",
            "label": "Possible Fire",
            "confidence": 0.87,
        }
        mock_alerts.return_value = [gas_alert]

        # 1. In default Mode 1 (AUTO_NODE_NAV), must NOT auto-dispatch
        res_mode1 = robots.evaluate_auto_alert_dispatch("robot01")
        self.assertFalse(res_mode1["dispatched"])
        self.assertEqual(res_mode1["reason"], "mode_not_armed")
        mock_pub.assert_not_called()

        # 2. Switch to Mode 3 (AUTO_ALERT_RESPONSE) -> immediately dispatches on gas leak
        mode_res = robots.set_robot_mode(
            "robot01",
            robots.ModeInput(
                mode="AUTO_ALERT_RESPONSE", standoff_m=0.6, cooldown_seconds=30
            ),
            fake_request(),
        )
        self.assertEqual(mode_res["control_mode"], "AUTO_ALERT_RESPONSE")
        self.assertTrue(mode_res["auto_dispatch"]["dispatched"])
        self.assertEqual(mode_res["auto_dispatch"]["node_id"], "firescout_node_01")
        self.assertEqual(mode_res["auto_dispatch"]["alert_state"], "POSSIBLE_GAS_LEAK")
        self.assertAlmostEqual(
            mode_res["auto_dispatch"]["target_pose"]["x"], 1.9, places=2
        )

        # 3. Repeated evaluation on same node while navigating / within cooldown -> blocked
        mock_pub.reset_mock()
        res_again = robots.evaluate_auto_alert_dispatch("robot01")
        self.assertFalse(res_again["dispatched"])
        self.assertIn(
            res_again["reason"], ("already_navigating_to_node", "cooldown_active")
        )
        mock_pub.assert_not_called()

        # 4. Higher-priority POSSIBLE_FIRE on node_02 preempts gas leak immediately
        #    and dispatches via NAVIGATE_WAYPOINTS (same path as manual waypoints)
        mock_alerts.return_value = [gas_alert, fire_alert]
        res_fire = robots.evaluate_auto_alert_dispatch("robot01")
        self.assertTrue(res_fire["dispatched"])
        self.assertEqual(res_fire["node_id"], "firescout_node_02")
        self.assertEqual(res_fire["alert_state"], "POSSIBLE_FIRE")
        self.assertEqual(
            mock_pub.call_args.args[1]["command_type"], "NAVIGATE_WAYPOINTS"
        )
        self.assertEqual(len(mock_pub.call_args.args[1]["waypoints"]), 1)

        # 5. E-STOP locks Mode 3 auto-dispatch completely
        robots.trigger_estop(
            "robot01",
            robots.EstopInput(action="STOP", reason="Emergency lock"),
            fake_request(),
        )
        mock_pub.reset_mock()
        res_estop = robots.evaluate_auto_alert_dispatch("robot01")
        self.assertFalse(res_estop["dispatched"])
        self.assertEqual(res_estop["reason"], "estop_active")
        mock_pub.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
