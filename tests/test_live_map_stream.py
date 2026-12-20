
import json
import os
import tempfile
import unittest

from datetime import datetime, timedelta, timezone
from pathlib import Path

from PIL import Image

from backend.robot_mqtt_consumer import init_db, save_message
from backend.routes.robots import get_robot
from scripts.pi_robot_bridge import (
    build_heartbeat_payload,
    build_map_payload,
    build_obstacles_payload,
    build_pose_payload,
    build_status_payload,
    extract_scan_points_map_frame,
    quaternion_to_yaw,
)


class TestUnifiedRobotBridgeAndLiveMap(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.map_dir = Path(self.tmpdir.name) / "maps"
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

    def test_full_unified_bridge_payloads_end_to_end(self):
        # 1. Status ONLINE
        save_message(
            "status",
            build_status_payload("robot01", "ONLINE"),
            db_path=self.db_path,
        )
        # 2. Heartbeat TF available
        save_message(
            "heartbeat",
            build_heartbeat_payload("robot01", tf_available=True),
            db_path=self.db_path,
        )
        # 3. Pose TF2
        save_message(
            "pose",
            build_pose_payload(
                robot_id="robot01",
                frame_id="map",
                x=1.25,
                y=-0.45,
                yaw=1.57,
                tf_age_seconds=0.12,
            ),
            db_path=self.db_path,
        )

        api_state = get_robot("robot01")
        self.assertEqual(api_state["connection_status"], "ONLINE")
        self.assertEqual(api_state["pose_status"], "fresh")
        self.assertEqual(api_state["pose_reason"], "ok")
        self.assertAlmostEqual(api_state["pose"]["x"], 1.25)
        self.assertAlmostEqual(api_state["pose"]["y"], -0.45)
        self.assertAlmostEqual(api_state["pose"]["yaw"], 1.57)

    def test_encode_and_ingest_live_map_vertical_flip(self):
        # 4x2 ROS OccupancyGrid (row 0 = bottom in ROS, row 1 = top in ROS)
        grid = [
            100, 0, -1, 0,
            0, 0, 100, -1,
        ]
        payload = build_map_payload(
            robot_id="robot01",
            frame_id="map",
            width=4,
            height=2,
            resolution=0.05,
            origin=[-2.0, -1.0, 0.0],
            grid_data=grid,
        )

        manifest = save_message("map", payload, map_dir=self.map_dir)

        self.assertEqual(manifest["map_id"], "live_robot01")
        self.assertEqual(manifest["source"], "ros2_live_slam")
        self.assertEqual(manifest["width"], 4)
        self.assertEqual(manifest["height"], 2)
        self.assertAlmostEqual(manifest["resolution"], 0.05)

        latest_json = json.loads(
            (self.map_dir / "latest.json").read_text(encoding="utf-8")
        )
        self.assertEqual(latest_json["map_id"], "live_robot01")

        # Image y=0 must be ROS top row (r=1); Image y=1 must be ROS bottom row (r=0)
        with Image.open(self.map_dir / "live_robot01.png") as img:
            self.assertEqual(img.size, (4, 2))
            self.assertEqual(img.getpixel((0, 0))[0], 254)
            self.assertEqual(img.getpixel((2, 0))[0], 0)
            self.assertEqual(img.getpixel((3, 0))[0], 205)
            self.assertEqual(img.getpixel((0, 1))[0], 0)
            self.assertEqual(img.getpixel((1, 1))[0], 254)
            self.assertEqual(img.getpixel((2, 1))[0], 205)

    def test_reject_invalid_live_map_payloads(self):
        base = build_map_payload(
            robot_id="robot01",
            frame_id="map",
            width=2,
            height=2,
            resolution=0.05,
            origin=[0.0, 0.0, 0.0],
            grid_data=[0, 0, 0, 0],
        )

        with self.assertRaises(ValueError):
            save_message(
                "map", {**base, "robot_id": "robot99"}, map_dir=self.map_dir
            )

        with self.assertRaises(ValueError):
            save_message(
                "map", {**base, "is_simulated": True}, map_dir=self.map_dir
            )

        with self.assertRaises(ValueError):
            save_message(
                "map", {**base, "width": 10}, map_dir=self.map_dir
            )

        old_ts = (
            datetime.now(timezone.utc) - timedelta(seconds=60)
        ).isoformat()
        with self.assertRaises(ValueError):
            save_message(
                "map", {**base, "timestamp": old_ts}, map_dir=self.map_dir
            )

    def test_quaternion_to_yaw(self):
        self.assertAlmostEqual(quaternion_to_yaw(0.0, 0.0, 0.0, 1.0), 0.0)
        self.assertAlmostEqual(
            quaternion_to_yaw(0.0, 0.0, 0.70710678, 0.70710678),
            1.5707963,
            places=5
        )

    def test_live_lidar_obstacles_end_to_end(self):
        # Robot at (1.0, 2.0) facing +Y (yaw = pi/2):
        # A LaserScan hit at angle=0, range=1.5m in laser frame should map to (1.0, 3.5).
        points = extract_scan_points_map_frame(
            ranges=[1.5, float("inf"), 0.01, 2.0],
            angle_min=0.0,
            angle_increment=1.57079632679,
            range_min=0.1,
            range_max=10.0,
            tf_x=1.0,
            tf_y=2.0,
            tf_yaw=1.57079632679,
            max_points=10,
        )
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[0][0], 1.0, places=2)
        self.assertAlmostEqual(points[0][1], 3.5, places=2)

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
            "obstacles",
            build_obstacles_payload("robot01", "map", points),
            db_path=self.db_path,
        )

        api_state = get_robot("robot01")
        obs = api_state["obstacles"]
        self.assertEqual(obs["status"], "fresh")
        self.assertEqual(obs["point_count"], 2)
        self.assertAlmostEqual(obs["points"][0][1], 3.5, places=2)

        # When robot goes OFFLINE, obstacles become stale and points are hidden.
        save_message(
            "status",
            build_status_payload("robot01", "OFFLINE"),
            db_path=self.db_path,
        )
        offline_obs = get_robot("robot01")["obstacles"]
        self.assertEqual(offline_obs["status"], "stale")
        self.assertEqual(offline_obs["points"], [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
