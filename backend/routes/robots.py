
import json
import math
import os
import re
import sqlite3

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

from fastapi import APIRouter, HTTPException


router = APIRouter(
    prefix="/api/robots",
    tags=["FIRE SCOUT Robot Live"]
)

BASE_DIR = Path(__file__).resolve().parents[2]
DEFAULT_DB_PATH = BASE_DIR / "data" / "robot_live.sqlite3"

ROBOT_ID_PATTERN = re.compile(r"^[a-zA-Z0-9_-]{1,64}$")

ROBOT_HEARTBEAT_TIMEOUT = int(
    os.getenv("ROBOT_HEARTBEAT_TIMEOUT_SECONDS", "15")
)
ROBOT_POSE_TIMEOUT = int(
    os.getenv("ROBOT_POSE_TIMEOUT_SECONDS", "5")
)
ROBOT_TF_MAX_AGE = float(
    os.getenv("ROBOT_TF_MAX_AGE_SECONDS", "2.0")
)
MAX_FUTURE_SKEW = 5.0


def get_db_path() -> Path:
    override = os.getenv("ROBOT_LIVE_DB_PATH")
    if override:
        return Path(override)
    return DEFAULT_DB_PATH


def parse_age_seconds(value, now: datetime) -> float | None:
    if not value:
        return None

    try:
        dt = datetime.fromisoformat(
            str(value).replace("Z", "+00:00")
        )
        if dt.tzinfo is None:
            dt = dt.replace(tzinfo=timezone.utc)

        return (now - dt.astimezone(timezone.utc)).total_seconds()
    except (ValueError, TypeError, AttributeError):
        return None


def is_finite_number(value) -> bool:
    if value is None or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (ValueError, TypeError):
        return False


def compute_obstacles_state(
    obs_row: dict | None,
    connection_status: str,
    now: datetime,
) -> dict:
    if obs_row is None:
        return {
            "status": "unavailable",
            "frame_id": None,
            "source": None,
            "last_scan_at": None,
            "age_seconds": None,
            "point_count": 0,
            "points": [],
        }

    scan_age = parse_age_seconds(obs_row.get("last_scan_at"), now)
    scan_fresh = (
        connection_status == "ONLINE"
        and scan_age is not None
        and -MAX_FUTURE_SKEW <= scan_age <= ROBOT_POSE_TIMEOUT
    )

    points = []
    if scan_fresh:
        try:
            parsed = json.loads(obs_row.get("points_json") or "[]")
            if isinstance(parsed, list):
                points = parsed
        except (ValueError, TypeError):
            points = []

    return {
        "status": "fresh" if scan_fresh else "stale",
        "frame_id": obs_row.get("frame_id"),
        "source": obs_row.get("source"),
        "last_scan_at": obs_row.get("last_scan_at"),
        "age_seconds": round(scan_age, 3) if scan_age is not None else None,
        "point_count": len(points) if scan_fresh else int(obs_row.get("point_count") or 0),
        "points": points,
    }


def compute_robot_state(
    row: dict,
    obs_row: dict | None = None,
    now: datetime | None = None
) -> dict:
    current = now or datetime.now(timezone.utc)

    raw_state = str(row.get("connection_state") or "UNKNOWN").upper()
    tf_status = row.get("tf_status")

    status_age = parse_age_seconds(row.get("last_status_at"), current)
    heartbeat_age = parse_age_seconds(row.get("last_heartbeat_at"), current)
    pose_age = parse_age_seconds(row.get("last_pose_at"), current)

    heartbeat_is_fresh = (
        heartbeat_age is not None
        and -MAX_FUTURE_SKEW <= heartbeat_age <= ROBOT_HEARTBEAT_TIMEOUT
    )

    # Never trust a stale ONLINE flag in SQLite when heartbeat has stopped.
    if raw_state == "OFFLINE":
        connection_status = "OFFLINE"
    elif heartbeat_is_fresh:
        connection_status = "ONLINE"
    elif heartbeat_age is not None or raw_state == "ONLINE":
        connection_status = "OFFLINE"
    else:
        connection_status = "UNKNOWN"

    x = row.get("x")
    y = row.get("y")
    yaw = row.get("yaw")
    frame_id = row.get("frame_id")
    pose_source = row.get("pose_source")
    tf_age = row.get("tf_age_seconds")

    has_valid_pose = (
        frame_id == "map"
        and pose_source == "tf2"
        and is_finite_number(x)
        and is_finite_number(y)
        and is_finite_number(yaw)
        and row.get("last_pose_at") is not None
    )

    pose_payload = (
        {
            "frame_id": frame_id,
            "x": float(x),
            "y": float(y),
            "yaw": float(yaw),
            "pose_source": pose_source,
        }
        if has_valid_pose
        else None
    )

    tf_age_valid = (
        is_finite_number(tf_age)
        and 0.0 <= float(tf_age) <= ROBOT_TF_MAX_AGE
    )
    pose_age_fresh = (
        pose_age is not None
        and -MAX_FUTURE_SKEW <= pose_age <= ROBOT_POSE_TIMEOUT
    )

    if not has_valid_pose:
        pose_status = "unavailable"
        pose_reason = "no_pose_data"
    elif connection_status != "ONLINE":
        pose_status = "stale"
        pose_reason = "robot_offline"
    elif tf_status != "available":
        pose_status = "stale"
        pose_reason = "tf_unavailable"
    elif not pose_age_fresh:
        pose_status = "stale"
        pose_reason = "pose_expired"
    elif not tf_age_valid:
        pose_status = "stale"
        pose_reason = "tf_age_exceeded"
    else:
        pose_status = "fresh"
        pose_reason = "ok"

    return {
        "robot_id": row["robot_id"],
        "connection_status": connection_status,
        "raw_connection_state": raw_state,
        "is_online": connection_status == "ONLINE",
        "is_simulated": False,
        "tf_status": tf_status,
        "last_status_at": row.get("last_status_at"),
        "status_age_seconds": (
            round(status_age, 3) if status_age is not None else None
        ),
        "last_heartbeat_at": row.get("last_heartbeat_at"),
        "heartbeat_age_seconds": (
            round(heartbeat_age, 3) if heartbeat_age is not None else None
        ),
        "pose_status": pose_status,
        "pose_fresh": pose_status == "fresh",
        "pose_reason": pose_reason,
        "last_pose_at": row.get("last_pose_at"),
        "pose_age_seconds": (
            round(pose_age, 3) if pose_age is not None else None
        ),
        "tf_age_seconds": (
            round(float(tf_age), 3) if is_finite_number(tf_age) else None
        ),
        "pose": pose_payload,
        "obstacles": compute_obstacles_state(obs_row, connection_status, current),
        "timeouts": {
            "heartbeat_seconds": ROBOT_HEARTBEAT_TIMEOUT,
            "pose_seconds": ROBOT_POSE_TIMEOUT,
            "tf_max_age_seconds": ROBOT_TF_MAX_AGE,
        },
    }


def fetch_robot_rows(robot_id: str | None = None) -> list[tuple[dict, dict | None]]:
    db_path = get_db_path()
    if not db_path.is_file():
        return []

    try:
        with closing(sqlite3.connect(db_path, timeout=5)) as db:
            db.row_factory = sqlite3.Row

            tables = {
                r[0]
                for r in db.execute("""
                    SELECT name FROM sqlite_master
                    WHERE type = 'table'
                """).fetchall()
            }

            if "robot_live_state" not in tables:
                return []

            has_obs = "robot_live_obstacles" in tables

            if robot_id is None:
                rows = db.execute("""
                    SELECT *
                    FROM robot_live_state
                    ORDER BY robot_id
                """).fetchall()
                obs_by_id = {}
                if has_obs:
                    for o in db.execute("SELECT * FROM robot_live_obstacles").fetchall():
                        obs_by_id[o["robot_id"]] = dict(o)
                return [(dict(r), obs_by_id.get(r["robot_id"])) for r in rows]

            row = db.execute("""
                SELECT *
                FROM robot_live_state
                WHERE robot_id = ?
            """, (robot_id,)).fetchone()

            if row is None:
                return []

            obs_row = None
            if has_obs:
                obs = db.execute("""
                    SELECT *
                    FROM robot_live_obstacles
                    WHERE robot_id = ?
                """, (robot_id,)).fetchone()
                obs_row = dict(obs) if obs is not None else None

            return [(dict(row), obs_row)]

    except sqlite3.Error as exc:
        raise HTTPException(
            status_code=503,
            detail=f"Robot live database unavailable: {exc}"
        )


@router.get("")
def list_robots():
    rows = fetch_robot_rows()
    items = [compute_robot_state(row, obs_row) for row, obs_row in rows]
    return {
        "count": len(items),
        "items": items
    }


@router.get("/{robot_id}")
def get_robot(robot_id: str):
    if not ROBOT_ID_PATTERN.fullmatch(robot_id):
        raise HTTPException(
            status_code=404,
            detail="Robot not found"
        )

    rows = fetch_robot_rows(robot_id)

    if not rows:
        raise HTTPException(
            status_code=404,
            detail="Robot not found"
        )

    row, obs_row = rows[0]
    return compute_robot_state(row, obs_row)
