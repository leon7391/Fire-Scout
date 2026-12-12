
import os
import sqlite3
import tempfile
import unittest

from contextlib import closing
from datetime import datetime, timedelta, timezone
from pathlib import Path

from fastapi import HTTPException

from backend.routes.robots import get_robot, list_robots


def iso(dt: datetime) -> str:
    return dt.astimezone(timezone.utc).isoformat()


def create_robot_db(path: Path, rows: list[tuple]) -> None:
    with closing(sqlite3.connect(path)) as db:
        db.execute("""
            CREATE TABLE robot_live_state (
                robot_id TEXT PRIMARY KEY,
                connection_state TEXT NOT NULL DEFAULT 'UNKNOWN',
                last_status_at TEXT,
                last_heartbeat_at TEXT,
                tf_status TEXT,
                frame_id TEXT,
                x REAL,
                y REAL,
                yaw REAL,
                last_pose_at TEXT,
                tf_age_seconds REAL,
                pose_source TEXT
            )
        """)
        db.executemany("""
            INSERT INTO robot_live_state VALUES (
                ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?
            )
        """, rows)
        db.commit()


class TestRobotLiveAPI(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.db_path = Path(self.tmpdir.name) / "robot_live.sqlite3"
        self.prev_env = os.environ.get("ROBOT_LIVE_DB_PATH")
        os.environ["ROBOT_LIVE_DB_PATH"] = str(self.db_path)

    def tearDown(self):
        if self.prev_env is None:
            os.environ.pop("ROBOT_LIVE_DB_PATH", None)
        else:
            os.environ["ROBOT_LIVE_DB_PATH"] = self.prev_env
        self.tmpdir.cleanup()

    def test_online_fresh_pose(self):
        now = datetime.now(timezone.utc)
        create_robot_db(self.db_path, [(
            "robot01", "ONLINE",
            iso(now - timedelta(seconds=20)),
            iso(now - timedelta(seconds=2)),
            "available", "map", 1.25, -0.5, 1.57,
            iso(now - timedelta(seconds=1)),
            0.12, "tf2"
        )])

        data = get_robot("robot01")

        self.assertEqual(data["robot_id"], "robot01")
        self.assertEqual(data["connection_status"], "ONLINE")
        self.assertTrue(data["is_online"])
        self.assertFalse(data["is_simulated"])
        self.assertEqual(data["pose_status"], "fresh")
        self.assertTrue(data["pose_fresh"])
        self.assertEqual(data["pose_reason"], "ok")
        self.assertAlmostEqual(data["pose"]["x"], 1.25)
        self.assertAlmostEqual(data["pose"]["y"], -0.5)
        self.assertAlmostEqual(data["pose"]["yaw"], 1.57)

    def test_stale_heartbeat_overrides_db_online_flag(self):
        now = datetime.now(timezone.utc)
        create_robot_db(self.db_path, [(
            "robot01", "ONLINE",
            iso(now - timedelta(minutes=10)),
            iso(now - timedelta(seconds=60)),
            "available", "map", 0.96, 0.04, 1.48,
            iso(now - timedelta(seconds=60)),
            0.13, "tf2"
        )])

        data = get_robot("robot01")

        self.assertEqual(data["raw_connection_state"], "ONLINE")
        self.assertEqual(data["connection_status"], "OFFLINE")
        self.assertFalse(data["is_online"])
        self.assertEqual(data["pose_status"], "stale")
        self.assertEqual(data["pose_reason"], "robot_offline")

    def test_explicit_offline_wins_even_with_recent_heartbeat(self):
        now = datetime.now(timezone.utc)
        create_robot_db(self.db_path, [(
            "robot01", "OFFLINE",
            iso(now - timedelta(seconds=1)),
            iso(now - timedelta(seconds=2)),
            "available", "map", 0.5, 0.5, 0.0,
            iso(now - timedelta(seconds=1)),
            0.1, "tf2"
        )])

        data = get_robot("robot01")

        self.assertEqual(data["connection_status"], "OFFLINE")
        self.assertEqual(data["pose_status"], "stale")
        self.assertEqual(data["pose_reason"], "robot_offline")

    def test_online_but_pose_expired_tf_unavailable_and_no_pose(self):
        now = datetime.now(timezone.utc)
        create_robot_db(self.db_path, [
            (
                "robot01", "ONLINE",
                iso(now - timedelta(seconds=5)),
                iso(now - timedelta(seconds=1)),
                "available", "map", 1.0, 2.0, 0.3,
                iso(now - timedelta(seconds=12)),
                0.2, "tf2"
            ),
            (
                "robot02", "ONLINE",
                iso(now - timedelta(seconds=5)),
                iso(now - timedelta(seconds=1)),
                "unavailable", "map", 1.0, 2.0, 0.3,
                iso(now - timedelta(seconds=1)),
                0.2, "tf2"
            ),
            (
                "robot03", "ONLINE",
                iso(now - timedelta(seconds=5)),
                iso(now - timedelta(seconds=1)),
                "available", None, None, None, None,
                None, None, None
            ),
        ])

        r1 = get_robot("robot01")
        self.assertEqual(r1["connection_status"], "ONLINE")
        self.assertEqual(r1["pose_status"], "stale")
        self.assertEqual(r1["pose_reason"], "pose_expired")

        r2 = get_robot("robot02")
        self.assertEqual(r2["connection_status"], "ONLINE")
        self.assertEqual(r2["pose_status"], "stale")
        self.assertEqual(r2["pose_reason"], "tf_unavailable")

        r3 = get_robot("robot03")
        self.assertEqual(r3["connection_status"], "ONLINE")
        self.assertEqual(r3["pose_status"], "unavailable")
        self.assertIsNone(r3["pose"])

        listing = list_robots()
        self.assertEqual(listing["count"], 3)

    def test_unknown_and_invalid_robot_404(self):
        create_robot_db(self.db_path, [])

        with self.assertRaises(HTTPException) as ctx1:
            get_robot("robot99")
        self.assertEqual(ctx1.exception.status_code, 404)

        with self.assertRaises(HTTPException) as ctx2:
            get_robot("bad$id")
        self.assertEqual(ctx2.exception.status_code, 404)


if __name__ == "__main__":
    unittest.main(verbosity=2)
