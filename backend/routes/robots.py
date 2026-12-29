
import json
import math
import os
import re
import sqlite3
import threading
import uuid

from contextlib import closing
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Literal

from dotenv import load_dotenv
from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from ..auth import require_operator
from ..database import fetch_all, fetch_one
from ..fire_assessment import analyze_fire_condition, reading_mq2_voltage


router = APIRouter(
    prefix="/api/robots",
    tags=["FIRE SCOUT Robot Live"]
)

BASE_DIR = Path(__file__).resolve().parents[2]
DEFAULT_DB_PATH = BASE_DIR / "data" / "robot_live.sqlite3"
load_dotenv(BASE_DIR / "backend" / ".env")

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
MAX_GOAL_DISTANCE_M = float(
    os.getenv("MAX_GOAL_DISTANCE_M", "15.0")
)
MAX_FUTURE_SKEW = 5.0


class EstopInput(BaseModel):
    action: Literal["STOP", "CLEAR"] = "STOP"
    reason: str = Field(
        default="Operator dashboard E-STOP",
        min_length=1,
        max_length=200,
    )


class GoalInput(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    command_type: Literal[
        "NAVIGATE_TO_POSE",
        "NAVIGATE_AND_INSPECT",
    ] = "NAVIGATE_AND_INSPECT"
    edge_id: str | None = Field(default=None, max_length=64)
    ttl_seconds: int = Field(default=120, ge=15, le=600)


class InspectInput(BaseModel):
    edge_id: str | None = Field(default=None, max_length=64)


class ModeInput(BaseModel):
    mode: Literal["AUTO_NODE_NAV", "MANUAL_WASD", "AUTO_ALERT_RESPONSE"]
    standoff_m: float | None = Field(default=None, ge=0.0, le=3.0)
    cooldown_seconds: int | None = Field(default=None, ge=5, le=300)


class TeleopInput(BaseModel):
    keys: list[str] = Field(default_factory=list, max_length=4)
    speed_scale: float = Field(default=0.75, ge=0.1, le=1.0)
    ttl_ms: int = Field(default=450, ge=150, le=800)
    stop: bool = False
    seq: int | None = Field(default=None, ge=0)
    session_id: str | None = Field(default=None, max_length=64)


class NavigateToNodeInput(BaseModel):
    node_id: str = Field(min_length=1, max_length=64)
    standoff_m: float = Field(default=0.1, ge=0.0, le=3.00)
    command_type: Literal[
        "NAVIGATE_WAYPOINTS",
        "NAVIGATE_TO_POSE",
        "NAVIGATE_AND_INSPECT",
    ] = "NAVIGATE_WAYPOINTS"
    ttl_seconds: int = Field(default=120, ge=15, le=600)


class InitialPoseInput(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    cov_xy: float = Field(default=0.25, ge=0.01, le=5.0)
    cov_yaw: float = Field(default=0.07, ge=0.01, le=3.15)


class WaypointPose(BaseModel):
    x: float
    y: float
    yaw: float = 0.0


class WaypointsInput(BaseModel):
    waypoints: list[WaypointPose] = Field(min_length=1, max_length=20)
    loops: int = Field(default=0, ge=0, le=10)
    edge_id: str | None = Field(default=None, max_length=64)


_MQTT_LOCK = threading.Lock()
_MQTT_CLIENT = None
_TELEOP_STOP_LOCK = threading.Lock()
_TELEOP_CLIENT_STATE: dict[str, dict] = {}
_AUTO_DISPATCH_LOCK = threading.Lock()
AUTO_ALERT_TRIGGER_STATES = ("POSSIBLE_FIRE", "POSSIBLE_GAS_LEAK")


def require_localhost(request: Request) -> None:
    require_operator(request)


def _get_persistent_mqtt_client():
    global _MQTT_CLIENT
    import paho.mqtt.client as mqtt

    with _MQTT_LOCK:
        if _MQTT_CLIENT is not None and _MQTT_CLIENT.is_connected():
            return _MQTT_CLIENT

        mqtt_host = os.getenv("MQTT_HOST", "127.0.0.1")
        mqtt_port = int(os.getenv("MQTT_PORT", "1883"))
        mqtt_user = os.getenv("MQTT_USER")
        mqtt_password = os.getenv("MQTT_PASSWORD")

        if _MQTT_CLIENT is not None:
            try:
                _MQTT_CLIENT.loop_stop()
                _MQTT_CLIENT.disconnect()
            except Exception:
                pass

        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"firescout-api-ctrl-{os.getpid()}",
            protocol=mqtt.MQTTv311,
        )
        if mqtt_user:
            client.username_pw_set(mqtt_user, mqtt_password)
        client.reconnect_delay_set(1, 10)
        client.connect(mqtt_host, mqtt_port, keepalive=30)
        client.loop_start()
        _MQTT_CLIENT = client
        return client


def publish_robot_mqtt(topic: str, payload: dict, qos: int = 1) -> None:
    encoded = json.dumps(payload, separators=(",", ":"))
    try:
        client = _get_persistent_mqtt_client()
        info = client.publish(topic, payload=encoded, qos=qos)
        if qos > 0:
            info.wait_for_publish(timeout=2.0)
    except Exception as exc:
        raise HTTPException(
            status_code=503,
            detail=f"Failed to publish MQTT command: {exc}"
        )


def ensure_control_table(db: sqlite3.Connection) -> None:
    db.execute("""
        CREATE TABLE IF NOT EXISTS robot_control_state (
            robot_id TEXT PRIMARY KEY,
            control_mode TEXT NOT NULL DEFAULT 'AUTO_NODE_NAV',
            estop_active INTEGER NOT NULL DEFAULT 0,
            estop_reason TEXT,
            estop_updated_at TEXT,
            last_command_id TEXT,
            last_command_type TEXT,
            last_command_status TEXT,
            last_command_detail TEXT,
            last_clearance_m REAL,
            last_edge_state TEXT,
            last_edge_id TEXT,
            last_waypoint_index INTEGER,
            last_waypoint_total INTEGER,
            last_missed_waypoints_json TEXT,
            last_command_at TEXT,
            auto_standoff_m REAL NOT NULL DEFAULT 0.1,
            auto_cooldown_s INTEGER NOT NULL DEFAULT 30,
            last_auto_node_id TEXT,
            last_auto_state TEXT,
            last_auto_dispatched_at TEXT
        )
    """)
    cols = {
        row[1]
        for row in db.execute("PRAGMA table_info(robot_control_state)")
    }
    additions = {
        "control_mode": "TEXT NOT NULL DEFAULT 'AUTO_NODE_NAV'",
        "last_waypoint_index": "INTEGER",
        "last_waypoint_total": "INTEGER",
        "last_missed_waypoints_json": "TEXT",
        "auto_standoff_m": "REAL NOT NULL DEFAULT 0.1",
        "auto_cooldown_s": "INTEGER NOT NULL DEFAULT 30",
        "last_auto_node_id": "TEXT",
        "last_auto_state": "TEXT",
        "last_auto_dispatched_at": "TEXT",
    }
    for col, col_def in additions.items():
        if col not in cols:
            db.execute(
                f"ALTER TABLE robot_control_state ADD COLUMN {col} {col_def}"
            )


def record_control_state(
    robot_id: str,
    *,
    control_mode: str | None = None,
    estop_active: bool | None = None,
    estop_reason: str | None = None,
    command_id: str,
    command_type: str,
    command_status: str,
    command_detail: str,
    edge_id: str | None = None,
    auto_standoff_m: float | None = None,
    auto_cooldown_s: int | None = None,
    last_auto_node_id: str | None = None,
    last_auto_state: str | None = None,
    last_auto_dispatched_at: str | None = None,
) -> None:
    now_iso = datetime.now(timezone.utc).isoformat()
    db_path = get_db_path()
    db_path.parent.mkdir(parents=True, exist_ok=True)

    with closing(sqlite3.connect(db_path, timeout=5)) as db:
        ensure_control_table(db)
        existing = db.execute(
            "SELECT control_mode, estop_active, estop_reason, estop_updated_at, "
            "auto_standoff_m, auto_cooldown_s, last_auto_node_id, "
            "last_auto_state, last_auto_dispatched_at "
            "FROM robot_control_state WHERE robot_id = ?",
            (robot_id,),
        ).fetchone()

        cur_mode = existing[0] if existing and existing[0] else "AUTO_NODE_NAV"
        cur_estop = existing[1] if existing else 0
        cur_reason = existing[2] if existing else None
        cur_estop_at = existing[3] if existing else None
        cur_standoff = float(existing[4]) if existing and existing[4] is not None else 0.1
        cur_cooldown = int(existing[5]) if existing and existing[5] is not None else 30
        cur_auto_node = existing[6] if existing else None
        cur_auto_state = existing[7] if existing else None
        cur_auto_at = existing[8] if existing else None

        if control_mode is not None:
            cur_mode = control_mode

        if estop_active is not None:
            cur_estop = 1 if estop_active else 0
            cur_reason = estop_reason
            cur_estop_at = now_iso

        if auto_standoff_m is not None:
            cur_standoff = round(float(auto_standoff_m), 2)
        if auto_cooldown_s is not None:
            cur_cooldown = int(auto_cooldown_s)
        if last_auto_node_id is not None:
            cur_auto_node = last_auto_node_id
        if last_auto_state is not None:
            cur_auto_state = last_auto_state
        if last_auto_dispatched_at is not None:
            cur_auto_at = last_auto_dispatched_at

        db.execute("""
            INSERT INTO robot_control_state (
                robot_id,
                control_mode,
                estop_active,
                estop_reason,
                estop_updated_at,
                last_command_id,
                last_command_type,
                last_command_status,
                last_command_detail,
                last_edge_id,
                last_command_at,
                auto_standoff_m,
                auto_cooldown_s,
                last_auto_node_id,
                last_auto_state,
                last_auto_dispatched_at
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(robot_id) DO UPDATE SET
                control_mode = excluded.control_mode,
                estop_active = excluded.estop_active,
                estop_reason = excluded.estop_reason,
                estop_updated_at = excluded.estop_updated_at,
                last_command_id = excluded.last_command_id,
                last_command_type = excluded.last_command_type,
                last_command_status = excluded.last_command_status,
                last_command_detail = excluded.last_command_detail,
                last_edge_id = excluded.last_edge_id,
                last_command_at = excluded.last_command_at,
                auto_standoff_m = excluded.auto_standoff_m,
                auto_cooldown_s = excluded.auto_cooldown_s,
                last_auto_node_id = excluded.last_auto_node_id,
                last_auto_state = excluded.last_auto_state,
                last_auto_dispatched_at = excluded.last_auto_dispatched_at
        """, (
            robot_id,
            cur_mode,
            cur_estop,
            cur_reason,
            cur_estop_at,
            command_id,
            command_type,
            command_status,
            command_detail,
            edge_id,
            now_iso,
            cur_standoff,
            cur_cooldown,
            cur_auto_node,
            cur_auto_state,
            cur_auto_at,
        ))
        db.commit()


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


def compute_control_state(ctrl_row: dict | None) -> dict:
    if ctrl_row is None:
        return {
            "control_mode": "AUTO_NODE_NAV",
            "estop_active": False,
            "estop_reason": None,
            "estop_updated_at": None,
            "last_command": None,
            "auto_alert": {
                "enabled": False,
                "standoff_m": 0.1,
                "cooldown_seconds": 30,
                "trigger_states": list(AUTO_ALERT_TRIGGER_STATES),
                "last_node_id": None,
                "last_state": None,
                "last_dispatched_at": None,
            },
        }

    missed_waypoints = None
    raw_missed = ctrl_row.get("last_missed_waypoints_json")
    if raw_missed:
        try:
            parsed = json.loads(raw_missed)
            if isinstance(parsed, list):
                missed_waypoints = parsed
        except (ValueError, TypeError):
            missed_waypoints = None

    last_cmd = (
        {
            "command_id": ctrl_row.get("last_command_id"),
            "command_type": ctrl_row.get("last_command_type"),
            "status": ctrl_row.get("last_command_status"),
            "detail": ctrl_row.get("last_command_detail"),
            "clearance_m": ctrl_row.get("last_clearance_m"),
            "edge_state": ctrl_row.get("last_edge_state"),
            "edge_id": ctrl_row.get("last_edge_id"),
            "waypoint_index": ctrl_row.get("last_waypoint_index"),
            "waypoint_total": ctrl_row.get("last_waypoint_total"),
            "missed_waypoints": missed_waypoints,
            "updated_at": ctrl_row.get("last_command_at"),
        }
        if ctrl_row.get("last_command_id")
        else None
    )

    mode = ctrl_row.get("control_mode") or "AUTO_NODE_NAV"
    if mode not in ("AUTO_NODE_NAV", "MANUAL_WASD", "AUTO_ALERT_RESPONSE"):
        mode = "AUTO_NODE_NAV"

    raw_standoff = ctrl_row.get("auto_standoff_m")
    raw_cooldown = ctrl_row.get("auto_cooldown_s")

    return {
        "control_mode": mode,
        "estop_active": bool(ctrl_row.get("estop_active")),
        "estop_reason": ctrl_row.get("estop_reason"),
        "estop_updated_at": ctrl_row.get("estop_updated_at"),
        "last_command": last_cmd,
        "auto_alert": {
            "enabled": mode == "AUTO_ALERT_RESPONSE",
            "standoff_m": float(raw_standoff) if raw_standoff is not None else 0.1,
            "cooldown_seconds": int(raw_cooldown) if raw_cooldown is not None else 30,
            "trigger_states": list(AUTO_ALERT_TRIGGER_STATES),
            "last_node_id": ctrl_row.get("last_auto_node_id"),
            "last_state": ctrl_row.get("last_auto_state"),
            "last_dispatched_at": ctrl_row.get("last_auto_dispatched_at"),
        },
    }


def compute_collision_state(
    coll_row: dict | None,
    connection_status: str,
) -> dict:
    if coll_row is None or connection_status != "ONLINE":
        return {
            "monitor_active": False,
            "blocked": False,
            "active": False,
            "action": "CLEAR",
            "action_type": 0,
            "polygon_name": "",
            "mode": "idle",
            "last_event_at": coll_row.get("last_event_at") if coll_row else None,
            "stale": coll_row is not None and connection_status != "ONLINE",
        }

    return {
        "monitor_active": bool(coll_row.get("collision_monitor_active")),
        "blocked": bool(coll_row.get("blocked")),
        "active": bool(coll_row.get("active")),
        "action": str(coll_row.get("action") or "CLEAR"),
        "action_type": int(coll_row.get("action_type") or 0),
        "polygon_name": str(coll_row.get("polygon_name") or ""),
        "mode": str(coll_row.get("mode") or "idle"),
        "last_event_at": coll_row.get("last_event_at"),
        "stale": False,
    }


def compute_robot_state(
    row: dict,
    obs_row: dict | None = None,
    ctrl_row: dict | None = None,
    coll_row: dict | None = None,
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
        "collision": compute_collision_state(coll_row, connection_status),
        "control": compute_control_state(ctrl_row),
        "timeouts": {
            "heartbeat_seconds": ROBOT_HEARTBEAT_TIMEOUT,
            "pose_seconds": ROBOT_POSE_TIMEOUT,
            "tf_max_age_seconds": ROBOT_TF_MAX_AGE,
        },
    }


def fetch_robot_rows(
    robot_id: str | None = None
) -> list[tuple[dict, dict | None, dict | None, dict | None]]:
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
            has_ctrl = "robot_control_state" in tables
            has_coll = "robot_collision_state" in tables

            if robot_id is None:
                rows = db.execute("""
                    SELECT *
                    FROM robot_live_state
                    ORDER BY robot_id
                """).fetchall()
                obs_by_id = {}
                ctrl_by_id = {}
                coll_by_id = {}
                if has_obs:
                    for o in db.execute("SELECT * FROM robot_live_obstacles").fetchall():
                        obs_by_id[o["robot_id"]] = dict(o)
                if has_ctrl:
                    for c in db.execute("SELECT * FROM robot_control_state").fetchall():
                        ctrl_by_id[c["robot_id"]] = dict(c)
                if has_coll:
                    for col in db.execute("SELECT * FROM robot_collision_state").fetchall():
                        coll_by_id[col["robot_id"]] = dict(col)
                return [
                    (
                        dict(r),
                        obs_by_id.get(r["robot_id"]),
                        ctrl_by_id.get(r["robot_id"]),
                        coll_by_id.get(r["robot_id"]),
                    )
                    for r in rows
                ]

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

            ctrl_row = None
            if has_ctrl:
                ctrl = db.execute("""
                    SELECT *
                    FROM robot_control_state
                    WHERE robot_id = ?
                """, (robot_id,)).fetchone()
                ctrl_row = dict(ctrl) if ctrl is not None else None

            coll_row = None
            if has_coll:
                coll = db.execute("""
                    SELECT *
                    FROM robot_collision_state
                    WHERE robot_id = ?
                """, (robot_id,)).fetchone()
                coll_row = dict(coll) if coll is not None else None

            return [(dict(row), obs_row, ctrl_row, coll_row)]

    except sqlite3.Error as exc:
        raise HTTPException(
            status_code=503,
            detail=f"Robot live database unavailable: {exc}"
        )


@router.get("")
def list_robots():
    rows = fetch_robot_rows()
    items = [
        compute_robot_state(row, obs_row, ctrl_row, coll_row)
        for row, obs_row, ctrl_row, coll_row in rows
    ]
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

    row, obs_row, ctrl_row, coll_row = rows[0]
    return compute_robot_state(row, obs_row, ctrl_row, coll_row)


@router.post("/{robot_id}/estop")
def trigger_estop(robot_id: str, body: EstopInput, request: Request):
    require_localhost(request)
    if not ROBOT_ID_PATTERN.fullmatch(robot_id):
        raise HTTPException(status_code=404, detail="Robot not found")

    command_id = f"estop_{uuid.uuid4().hex[:10]}"
    now_iso = datetime.now(timezone.utc).isoformat()
    is_stop = body.action == "STOP"

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "action": body.action,
        "reason": body.reason,
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/estop", payload, qos=1)

    record_control_state(
        robot_id,
        estop_active=is_stop,
        estop_reason=body.reason,
        command_id=command_id,
        command_type=f"ESTOP_{body.action}",
        command_status="ESTOPPED" if is_stop else "CLEARED",
        command_detail=body.reason,
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "action": body.action,
        "estop_active": is_stop,
        "timestamp": now_iso,
    }


@router.post("/{robot_id}/mode")
def set_robot_mode(robot_id: str, body: ModeInput, request: Request):
    require_localhost(request)
    if not ROBOT_ID_PATTERN.fullmatch(robot_id):
        raise HTTPException(status_code=404, detail="Robot not found")

    now_iso = datetime.now(timezone.utc).isoformat()
    command_id = f"mode_{uuid.uuid4().hex[:10]}"

    # Always stop teleop velocity when switching modes; cancel Nav2 when entering MANUAL_WASD.
    publish_robot_mqtt(
        f"firescout/robot/{robot_id}/teleop",
        {"robot_id": robot_id, "stop": True, "ttl_ms": 300},
        qos=0,
    )
    if body.mode == "MANUAL_WASD":
        publish_robot_mqtt(
            f"firescout/robot/{robot_id}/command",
            {
                "robot_id": robot_id,
                "command_id": command_id,
                "command_type": "CANCEL",
                "timestamp": now_iso,
            },
            qos=1,
        )

    record_control_state(
        robot_id,
        control_mode=body.mode,
        command_id=command_id,
        command_type=f"MODE_{body.mode}",
        command_status="MODE_CHANGED",
        command_detail=f"Switched robot control mode to {body.mode}",
        auto_standoff_m=body.standoff_m,
        auto_cooldown_s=body.cooldown_seconds,
    )

    auto_result = None
    if body.mode == "AUTO_ALERT_RESPONSE":
        auto_result = evaluate_auto_alert_dispatch(robot_id)

    return {
        "robot_id": robot_id,
        "control_mode": body.mode,
        "status": "MODE_CHANGED",
        "auto_dispatch": auto_result,
        "timestamp": now_iso,
    }


@router.post("/{robot_id}/teleop")
def send_robot_teleop(robot_id: str, body: TeleopInput, request: Request):
    require_localhost(request)
    if not ROBOT_ID_PATTERN.fullmatch(robot_id):
        raise HTTPException(status_code=404, detail="Robot not found")

    cleaned_keys = [
        k.strip().upper()
        for k in body.keys
        if k.strip().upper() in ("W", "A", "S", "D")
    ]
    is_stop = body.stop or len(cleaned_keys) == 0

    if is_stop:
        with _TELEOP_STOP_LOCK:
            tstate = _TELEOP_CLIENT_STATE.setdefault(
                robot_id,
                {"stop_seq": 0, "session_id": None, "last_seq": -1},
            )
            if body.session_id and body.seq is not None:
                if (
                    tstate["session_id"] == body.session_id
                    and body.seq < tstate["last_seq"]
                ):
                    return {
                        "robot_id": robot_id,
                        "keys": [],
                        "stopped": True,
                        "dropped_stale": True,
                    }
                tstate["session_id"] = body.session_id
                tstate["last_seq"] = body.seq
            tstate["stop_seq"] += 1
            publish_robot_mqtt(
                f"firescout/robot/{robot_id}/teleop",
                {"robot_id": robot_id, "stop": True},
                qos=1,
            )
        return {"robot_id": robot_id, "keys": [], "stopped": True}

    with _TELEOP_STOP_LOCK:
        tstate = _TELEOP_CLIENT_STATE.setdefault(
            robot_id,
            {"stop_seq": 0, "session_id": None, "last_seq": -1},
        )
        if (
            body.session_id
            and body.seq is not None
            and tstate["session_id"] == body.session_id
            and body.seq <= tstate["last_seq"]
        ):
            # A newer stop/move from the same client session already arrived
            # (e.g. out-of-order HTTP sockets through proxy); drop stale move.
            return {
                "robot_id": robot_id,
                "keys": [],
                "stopped": True,
                "dropped_stale": True,
            }
        stop_seq_before = tstate["stop_seq"]

    state = get_robot(robot_id)

    if state["control"]["estop_active"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: E-STOP is active. Clear E-STOP first."
        )

    if state["control"]["control_mode"] != "MANUAL_WASD":
        raise HTTPException(
            status_code=409,
            detail="Mode interlock: switch to MANUAL_WASD mode before using WASD teleop."
        )

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: robot is not ONLINE"
        )

    payload = {
        "robot_id": robot_id,
        "keys": cleaned_keys,
        "speed_scale": round(body.speed_scale, 2),
        "ttl_ms": body.ttl_ms,
    }
    with _TELEOP_STOP_LOCK:
        tstate = _TELEOP_CLIENT_STATE.setdefault(
            robot_id,
            {"stop_seq": 0, "session_id": None, "last_seq": -1},
        )
        stale_by_stop = tstate["stop_seq"] != stop_seq_before
        stale_by_seq = (
            body.session_id is not None
            and body.seq is not None
            and tstate["session_id"] == body.session_id
            and body.seq <= tstate["last_seq"]
        )
        if stale_by_stop or stale_by_seq:
            return {
                "robot_id": robot_id,
                "keys": [],
                "stopped": True,
                "dropped_stale": True,
            }
        if body.session_id and body.seq is not None:
            tstate["session_id"] = body.session_id
            tstate["last_seq"] = body.seq
        publish_robot_mqtt(f"firescout/robot/{robot_id}/teleop", payload, qos=0)

    return {
        "robot_id": robot_id,
        "keys": cleaned_keys,
        "speed_scale": payload["speed_scale"],
        "ttl_ms": body.ttl_ms,
        "stopped": False,
    }


def compute_node_standoff_goal(
    robot_x: float,
    robot_y: float,
    node_x: float,
    node_y: float,
    standoff_m: float,
) -> tuple[float, float, float, float]:
    """Compute a safe standoff pose facing the target ESP32 node."""
    dx = node_x - robot_x
    dy = node_y - robot_y
    dist = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) if dist > 1e-3 else 0.0

    if dist <= standoff_m:
        return robot_x, robot_y, yaw, 0.0

    travel = dist - standoff_m
    ratio = travel / dist
    gx = robot_x + dx * ratio
    gy = robot_y + dy * ratio
    return gx, gy, yaw, travel


def get_sensor_node_for_nav(node_id: str) -> dict | None:
    return fetch_one("""
        SELECT node_id, map_id, map_x, map_y, map_frame
        FROM sensor_nodes
        WHERE node_id = :node_id
    """, {"node_id": node_id})


@router.post("/{robot_id}/navigate-to-node")
def navigate_robot_to_node(
    robot_id: str,
    body: NavigateToNodeInput,
    request: Request
):
    require_localhost(request)
    state = get_robot(robot_id)

    if state["control"]["control_mode"] != "AUTO_NODE_NAV":
        raise HTTPException(
            status_code=409,
            detail="Mode interlock: switch to AUTO_NODE_NAV mode before autonomous navigation."
        )

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: robot is not ONLINE"
        )

    if not state["pose_fresh"] or state["pose"] is None:
        raise HTTPException(
            status_code=409,
            detail=f"Safety interlock: robot pose is not fresh ({state['pose_reason']})"
        )

    if state["control"]["estop_active"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: E-STOP is active. Clear E-STOP first."
        )

    node = get_sensor_node_for_nav(body.node_id)
    if node is None:
        raise HTTPException(status_code=404, detail="ESP32 sensor node not found")

    nx = node.get("map_x")
    ny = node.get("map_y")
    if (
        nx is None
        or ny is None
        or not (math.isfinite(float(nx)) and math.isfinite(float(ny)))
    ):
        raise HTTPException(
            status_code=422,
            detail=f"Node {body.node_id} has no map placement yet. Use 'Place ESP32 on Map' first."
        )

    gx, gy, gyaw, travel_dist = compute_node_standoff_goal(
        state["pose"]["x"],
        state["pose"]["y"],
        float(nx),
        float(ny),
        body.standoff_m,
    )

    if travel_dist > MAX_GOAL_DISTANCE_M:
        raise HTTPException(
            status_code=422,
            detail=f"Safety interlock: node distance {travel_dist:.2f}m exceeds {MAX_GOAL_DISTANCE_M:.1f}m limit"
        )

    command_id = f"node_{uuid.uuid4().hex[:10]}"
    now = datetime.now(timezone.utc)
    expires_at = (now + timedelta(seconds=body.ttl_seconds)).isoformat()
    target_pose = {
        "x": round(gx, 4),
        "y": round(gy, 4),
        "yaw": round(gyaw, 4),
    }

    if body.command_type == "NAVIGATE_WAYPOINTS":
        payload = {
            "robot_id": robot_id,
            "command_id": command_id,
            "command_type": "NAVIGATE_WAYPOINTS",
            "waypoints": [target_pose],
            "number_of_loops": 0,
            "edge_id": body.node_id,
            "timestamp": now.isoformat(),
        }
    else:
        payload = {
            "robot_id": robot_id,
            "command_id": command_id,
            "command_type": body.command_type,
            "frame_id": "map",
            "target_pose": target_pose,
            "edge_id": body.node_id,
            "expires_at": expires_at,
            "timestamp": now.isoformat(),
        }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type=body.command_type,
        command_status="DISPATCHED",
        command_detail=(
            f"Auto-navigating to {body.node_id} via waypoint "
            f"(standoff {body.standoff_m:.2f}m -> {gx:.2f}, {gy:.2f})"
        ),
        edge_id=body.node_id,
    )

    return {
        "robot_id": robot_id,
        "node_id": body.node_id,
        "command_id": command_id,
        "command_type": body.command_type,
        "node_pose": {"x": float(nx), "y": float(ny)},
        "target_pose": target_pose,
        "standoff_m": body.standoff_m,
        "travel_distance_m": round(travel_dist, 3),
        "expires_at": expires_at,
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/goal")
def send_robot_goal(robot_id: str, body: GoalInput, request: Request):
    require_localhost(request)
    state = get_robot(robot_id)

    if state["control"]["control_mode"] != "AUTO_NODE_NAV":
        raise HTTPException(
            status_code=409,
            detail="Mode interlock: switch to AUTO_NODE_NAV mode before sending Nav2 goals."
        )

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: robot is not ONLINE"
        )

    if not state["pose_fresh"] or state["pose"] is None:
        raise HTTPException(
            status_code=409,
            detail=f"Safety interlock: robot pose is not fresh ({state['pose_reason']})"
        )

    if state["control"]["estop_active"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: E-STOP is active. Clear E-STOP first."
        )

    if not all(math.isfinite(v) for v in (body.x, body.y, body.yaw)):
        raise HTTPException(status_code=422, detail="Goal coordinates must be finite")

    dist = math.hypot(
        body.x - state["pose"]["x"],
        body.y - state["pose"]["y"],
    )
    if dist > MAX_GOAL_DISTANCE_M:
        raise HTTPException(
            status_code=422,
            detail=f"Safety interlock: goal distance {dist:.2f}m exceeds {MAX_GOAL_DISTANCE_M:.1f}m limit"
        )

    command_id = f"cmd_{uuid.uuid4().hex[:12]}"
    now = datetime.now(timezone.utc)
    expires_at = (now + timedelta(seconds=body.ttl_seconds)).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": body.command_type,
        "frame_id": "map",
        "target_pose": {
            "x": round(body.x, 4),
            "y": round(body.y, 4),
            "yaw": round(body.yaw, 4),
        },
        "edge_id": body.edge_id,
        "expires_at": expires_at,
        "timestamp": now.isoformat(),
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type=body.command_type,
        command_status="DISPATCHED",
        command_detail=f"Goal ({body.x:.2f}, {body.y:.2f}, yaw={body.yaw:.2f}) sent to Nav2",
        edge_id=body.edge_id,
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": body.command_type,
        "target_pose": payload["target_pose"],
        "distance_m": round(dist, 3),
        "expires_at": expires_at,
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/inspect")
def inspect_robot_here(robot_id: str, body: InspectInput, request: Request):
    require_localhost(request)
    state = get_robot(robot_id)

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Robot is not ONLINE"
        )

    command_id = f"ins_{uuid.uuid4().hex[:12]}"
    now_iso = datetime.now(timezone.utc).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "INSPECT_HERE",
        "edge_id": body.edge_id,
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type="INSPECT_HERE",
        command_status="DISPATCHED",
        command_detail="Stationary LiDAR clearance inspection requested",
        edge_id=body.edge_id,
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "INSPECT_HERE",
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/cancel")
def cancel_robot_goal(robot_id: str, request: Request):
    require_localhost(request)
    if not ROBOT_ID_PATTERN.fullmatch(robot_id):
        raise HTTPException(status_code=404, detail="Robot not found")

    command_id = f"can_{uuid.uuid4().hex[:12]}"
    now_iso = datetime.now(timezone.utc).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "CANCEL",
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type="CANCEL",
        command_status="DISPATCHED",
        command_detail="Goal cancellation sent to robot",
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/initial-pose")
def set_robot_initial_pose(
    robot_id: str,
    body: InitialPoseInput,
    request: Request
):
    require_localhost(request)
    state = get_robot(robot_id)

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Robot is not ONLINE"
        )

    if not all(
        math.isfinite(v)
        for v in (body.x, body.y, body.yaw, body.cov_xy, body.cov_yaw)
    ):
        raise HTTPException(
            status_code=422,
            detail="Initial pose values must be finite"
        )

    command_id = f"init_{uuid.uuid4().hex[:10]}"
    now_iso = datetime.now(timezone.utc).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "SET_INITIAL_POSE",
        "pose": {
            "x": round(body.x, 4),
            "y": round(body.y, 4),
            "yaw": round(body.yaw, 4),
        },
        "cov_xy": round(body.cov_xy, 4),
        "cov_yaw": round(body.cov_yaw, 4),
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type="SET_INITIAL_POSE",
        command_status="DISPATCHED",
        command_detail=f"Initial pose ({body.x:.2f}, {body.y:.2f}, yaw={body.yaw:.2f}) sent to AMCL",
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "pose": payload["pose"],
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/global-localization")
def trigger_global_localization(robot_id: str, request: Request):
    require_localhost(request)
    state = get_robot(robot_id)

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Robot is not ONLINE"
        )

    command_id = f"gloc_{uuid.uuid4().hex[:10]}"
    now_iso = datetime.now(timezone.utc).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "GLOBAL_LOCALIZATION",
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type="GLOBAL_LOCALIZATION",
        command_status="DISPATCHED",
        command_detail="Requested AMCL global localization",
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "status": "DISPATCHED",
    }


@router.post("/{robot_id}/waypoints")
def send_robot_waypoints(
    robot_id: str,
    body: WaypointsInput,
    request: Request
):
    require_localhost(request)
    state = get_robot(robot_id)

    if state["control"]["control_mode"] != "AUTO_NODE_NAV":
        raise HTTPException(
            status_code=409,
            detail="Mode interlock: switch to AUTO_NODE_NAV mode before sending waypoints."
        )

    if not state["is_online"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: robot is not ONLINE"
        )

    if not state["pose_fresh"] or state["pose"] is None:
        raise HTTPException(
            status_code=409,
            detail=f"Safety interlock: robot pose is not fresh ({state['pose_reason']})"
        )

    if state["control"]["estop_active"]:
        raise HTTPException(
            status_code=409,
            detail="Safety interlock: E-STOP is active. Clear E-STOP first."
        )

    prev_x = state["pose"]["x"]
    prev_y = state["pose"]["y"]
    waypoints_payload = []

    for wp in body.waypoints:
        if not all(math.isfinite(v) for v in (wp.x, wp.y, wp.yaw)):
            raise HTTPException(
                status_code=422,
                detail="Waypoint coordinates must be finite"
            )
        seg_dist = math.hypot(wp.x - prev_x, wp.y - prev_y)
        if seg_dist > MAX_GOAL_DISTANCE_M:
            raise HTTPException(
                status_code=422,
                detail=(
                    f"Safety interlock: waypoint segment {seg_dist:.2f}m "
                    f"exceeds {MAX_GOAL_DISTANCE_M:.1f}m limit"
                )
            )
        waypoints_payload.append({
            "x": round(wp.x, 4),
            "y": round(wp.y, 4),
            "yaw": round(wp.yaw, 4),
        })
        prev_x, prev_y = wp.x, wp.y

    command_id = f"wps_{uuid.uuid4().hex[:10]}"
    now_iso = datetime.now(timezone.utc).isoformat()

    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "command_type": "NAVIGATE_WAYPOINTS",
        "waypoints": waypoints_payload,
        "number_of_loops": body.loops,
        "edge_id": body.edge_id,
        "timestamp": now_iso,
    }
    publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

    record_control_state(
        robot_id,
        command_id=command_id,
        command_type="NAVIGATE_WAYPOINTS",
        command_status="DISPATCHED",
        command_detail=(
            f"Sent {len(waypoints_payload)} waypoints to Nav2 "
            f"(loops={body.loops})"
        ),
        edge_id=body.edge_id,
    )

    return {
        "robot_id": robot_id,
        "command_id": command_id,
        "waypoint_total": len(waypoints_payload),
        "loops": body.loops,
        "status": "DISPATCHED",
    }


def _compute_node_states_for_auto(node: dict, now: datetime) -> dict:
    node_timeout = int(os.getenv("NODE_TIMEOUT_SECONDS", "15"))
    telem_timeout = int(os.getenv("TELEMETRY_TIMEOUT_SECONDS", "8"))
    hb_timeout = int(os.getenv("HEARTBEAT_TIMEOUT_SECONDS", "15"))

    telem_age = parse_age_seconds(node.get("last_seen"), now)
    hb_age = parse_age_seconds(node.get("last_heartbeat_at"), now)
    valid_ages = [a for a in (telem_age, hb_age) if a is not None and a >= -5]

    if node.get("status") == "offline":
        conn = "offline"
    elif not valid_ages:
        conn = "unknown"
    elif min(valid_ages) <= node_timeout:
        conn = "online"
    else:
        conn = "offline"

    if telem_age is None:
        telem = "no_data"
    elif -5 <= telem_age <= telem_timeout:
        telem = "fresh"
    else:
        telem = "stale"

    sht31_ok = node.get("sht31_ok")
    hb_fresh = hb_age is not None and -5 <= hb_age <= hb_timeout
    if conn != "online" or not hb_fresh or sht31_ok is None:
        health = "unknown"
    elif sht31_ok == 1:
        health = "ok"
    else:
        health = "fault"

    return {
        "connection_status": conn,
        "telemetry_status": telem,
        "sensor_health": health,
    }


def get_alerting_placed_nodes(now: datetime | None = None) -> list[dict]:
    """
    Return placed ESP32 nodes currently triggering POSSIBLE_FIRE or POSSIBLE_GAS_LEAK
    with fresh telemetry, ordered by severity priority (POSSIBLE_FIRE first).
    """
    current = now or datetime.now(timezone.utc)
    try:
        nodes = fetch_all("SELECT * FROM sensor_nodes ORDER BY node_id")
    except Exception:
        return []

    alerts: list[dict] = []
    for raw_node in nodes:
        node = dict(raw_node)
        nx = node.get("map_x")
        ny = node.get("map_y")
        if nx is None or ny is None:
            continue
        try:
            fx = float(nx)
            fy = float(ny)
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(fx) and math.isfinite(fy)):
            continue

        node.update(_compute_node_states_for_auto(node, current))
        recent = fetch_all(
            """
            SELECT *
            FROM sensor_readings
            WHERE node_id = :node_id
            ORDER BY id DESC
            LIMIT 20
            """,
            {"node_id": node["node_id"]},
        )
        chronological = list(reversed(recent))
        for item in chronological:
            item["mq2_voltage"] = reading_mq2_voltage(item)

        assessment = analyze_fire_condition(node, chronological)
        if (
            assessment.get("data_fresh")
            and assessment.get("state") in AUTO_ALERT_TRIGGER_STATES
        ):
            alerts.append(
                {
                    "node_id": node["node_id"],
                    "map_id": node.get("map_id"),
                    "map_x": fx,
                    "map_y": fy,
                    "state": assessment["state"],
                    "label": assessment["label"],
                    "confidence": float(assessment.get("confidence") or 0.0),
                }
            )

    priority = {"POSSIBLE_FIRE": 0, "POSSIBLE_GAS_LEAK": 1}
    alerts.sort(key=lambda a: (priority.get(a["state"], 9), -a["confidence"], a["node_id"]))
    return alerts


def evaluate_auto_alert_dispatch(
    robot_id: str = "robot01",
    now: datetime | None = None,
) -> dict:
    """
    Mode 3 (AUTO_ALERT_RESPONSE) autonomous safety dispatch loop.
    Checks all safety interlocks and automatically sends NAVIGATE_AND_INSPECT
    to the highest-priority placed ESP32 node reporting POSSIBLE_FIRE or POSSIBLE_GAS_LEAK.
    """
    current = now or datetime.now(timezone.utc)

    with _AUTO_DISPATCH_LOCK:
        rows = fetch_robot_rows(robot_id)
        if not rows:
            return {"dispatched": False, "reason": "robot_not_found"}

        row, obs_row, ctrl_row, coll_row = rows[0]
        state = compute_robot_state(row, obs_row, ctrl_row, coll_row, now=current)
        ctrl = state["control"]

        if ctrl["control_mode"] != "AUTO_ALERT_RESPONSE":
            return {"dispatched": False, "reason": "mode_not_armed"}

        if ctrl["estop_active"]:
            return {"dispatched": False, "reason": "estop_active"}

        if not state["is_online"]:
            return {"dispatched": False, "reason": "robot_offline"}

        if not state["pose_fresh"] or state["pose"] is None:
            return {"dispatched": False, "reason": f"pose_{state['pose_reason']}"}

        candidates = get_alerting_placed_nodes(now=current)
        if not candidates:
            return {"dispatched": False, "reason": "no_active_alert_node"}

        rx = state["pose"]["x"]
        ry = state["pose"]["y"]

        # Sort equal-priority alerts by nearest robot travel distance
        priority = {"POSSIBLE_FIRE": 0, "POSSIBLE_GAS_LEAK": 1}
        candidates.sort(
            key=lambda a: (
                priority.get(a["state"], 9),
                math.hypot(a["map_x"] - rx, a["map_y"] - ry),
            )
        )
        target = candidates[0]
        node_id = target["node_id"]
        alert_state = target["state"]
        alert_label = target["label"]

        auto_cfg = ctrl["auto_alert"]
        standoff_m = float(auto_cfg["standoff_m"])
        cooldown_s = int(auto_cfg["cooldown_seconds"])
        last_auto_node = auto_cfg.get("last_node_id")
        last_auto_state = auto_cfg.get("last_state")
        last_auto_at = auto_cfg.get("last_dispatched_at")

        upgrading_to_fire = (
            alert_state == "POSSIBLE_FIRE"
            and last_auto_state != "POSSIBLE_FIRE"
        )

        # Do not spam while Nav2 is already navigating to the same alerting node
        last_cmd = ctrl.get("last_command")
        if last_cmd and last_cmd.get("edge_id") == node_id and not upgrading_to_fire:
            cmd_status = str(last_cmd.get("status") or "").upper()
            cmd_age = parse_age_seconds(last_cmd.get("updated_at"), current)
            if (
                cmd_status in ("DISPATCHED", "ACCEPTED", "IN_PROGRESS")
                and cmd_age is not None
                and cmd_age < 120.0
            ):
                return {
                    "dispatched": False,
                    "reason": "already_navigating_to_node",
                    "node_id": node_id,
                }

        # Enforce cooldown on re-dispatching the same node
        if last_auto_node == node_id and last_auto_at and not upgrading_to_fire:
            auto_age = parse_age_seconds(last_auto_at, current)
            if auto_age is not None and auto_age < cooldown_s:
                return {
                    "dispatched": False,
                    "reason": "cooldown_active",
                    "node_id": node_id,
                    "cooldown_remaining_s": round(cooldown_s - auto_age, 1),
                }

        gx, gy, gyaw, travel_dist = compute_node_standoff_goal(
            rx,
            ry,
            target["map_x"],
            target["map_y"],
            standoff_m,
        )
        if travel_dist > MAX_GOAL_DISTANCE_M:
            return {
                "dispatched": False,
                "reason": "distance_exceeded",
                "node_id": node_id,
                "distance_m": round(travel_dist, 2),
            }

        command_id = f"auto_{uuid.uuid4().hex[:10]}"
        now_iso = current.isoformat()
        target_pose = {
            "x": round(gx, 4),
            "y": round(gy, 4),
            "yaw": round(gyaw, 4),
        }

        # Use the exact same NAVIGATE_WAYPOINTS (FollowWaypoints) path as manual
        # Waypoints so navigation to the alerting node behaves identically.
        payload = {
            "robot_id": robot_id,
            "command_id": command_id,
            "command_type": "NAVIGATE_WAYPOINTS",
            "waypoints": [target_pose],
            "number_of_loops": 0,
            "edge_id": node_id,
            "timestamp": now_iso,
        }
        publish_robot_mqtt(f"firescout/robot/{robot_id}/command", payload, qos=1)

        record_control_state(
            robot_id,
            command_id=command_id,
            command_type="NAVIGATE_WAYPOINTS",
            command_status="DISPATCHED",
            command_detail=(
                f"Mode 3 waypoint dispatch to {node_id} on {alert_label} "
                f"(standoff {standoff_m:.2f}m -> {gx:.2f}, {gy:.2f})"
            ),
            edge_id=node_id,
            last_auto_node_id=node_id,
            last_auto_state=alert_state,
            last_auto_dispatched_at=now_iso,
        )

        return {
            "dispatched": True,
            "robot_id": robot_id,
            "node_id": node_id,
            "alert_state": alert_state,
            "alert_label": alert_label,
            "command_id": command_id,
            "command_type": "NAVIGATE_WAYPOINTS",
            "target_pose": target_pose,
            "standoff_m": standoff_m,
            "travel_distance_m": round(travel_dist, 3),
        }
