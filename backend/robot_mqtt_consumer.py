
import base64
import binascii
import io
import json
import math
import os
import sqlite3

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt
from dotenv import load_dotenv
from PIL import Image, UnidentifiedImageError


BASE_DIR = Path(__file__).resolve().parent.parent
DB_PATH = BASE_DIR / "data" / "robot_live.sqlite3"
MAP_DIR = BASE_DIR / "data" / "maps"

load_dotenv(BASE_DIR / "backend" / ".env")

MQTT_HOST = os.getenv("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))

ROBOT_ID = "robot01"
TOPIC_BASE = f"firescout/robot/{ROBOT_ID}"

MAX_TELEMETRY_BYTES = 4096
MAX_OBSTACLE_PAYLOAD_BYTES = 65536
MAX_OBSTACLE_POINTS = 500
MAX_MAP_PAYLOAD_BYTES = 2 * 1024 * 1024
MAX_MAP_DIMENSION = 4096
LIVE_MAP_ID = f"live_{ROBOT_ID}"


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def validate_timestamp(value, max_age=10):
    dt = datetime.fromisoformat(
        str(value).replace("Z", "+00:00")
    )

    if dt.tzinfo is None:
        raise ValueError("Timestamp must include timezone")

    age = (
        datetime.now(timezone.utc)
        - dt.astimezone(timezone.utc)
    ).total_seconds()

    if not (-5 <= age <= max_age):
        raise ValueError(f"Stale/invalid timestamp: {age:.2f}s")

    return dt.astimezone(timezone.utc).isoformat()


def init_db(db_path=DB_PATH):
    db_path = Path(db_path)
    db_path.parent.mkdir(parents=True, exist_ok=True)

    with closing(sqlite3.connect(db_path)) as db:
        db.execute("PRAGMA journal_mode=WAL")

        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_live_state (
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

        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_live_obstacles (
                robot_id TEXT PRIMARY KEY,
                frame_id TEXT NOT NULL,
                source TEXT NOT NULL,
                point_count INTEGER NOT NULL,
                points_json TEXT NOT NULL,
                last_scan_at TEXT NOT NULL,
                received_at TEXT NOT NULL
            )
        """)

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
                last_command_at TEXT
            )
        """)
        _ensure_control_columns(db)

        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_collision_state (
                robot_id TEXT PRIMARY KEY,
                collision_monitor_active INTEGER NOT NULL DEFAULT 0,
                blocked INTEGER NOT NULL DEFAULT 0,
                active INTEGER NOT NULL DEFAULT 0,
                action TEXT NOT NULL DEFAULT 'CLEAR',
                action_type INTEGER NOT NULL DEFAULT 0,
                polygon_name TEXT NOT NULL DEFAULT '',
                mode TEXT NOT NULL DEFAULT 'idle',
                last_event_at TEXT,
                received_at TEXT NOT NULL
            )
        """)

        db.commit()


def save_live_map(data, map_dir=MAP_DIR, allow_retained=False):
    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    if (
        data.get("frame_id") != "map"
        or data.get("is_simulated") is not False
        or data.get("encoding") != "png_base64"
    ):
        raise ValueError("Invalid live map metadata")

    if allow_retained:
        dt = datetime.fromisoformat(str(data.get("timestamp")).replace("Z", "+00:00"))
        if dt.tzinfo is None:
            raise ValueError("Timestamp must include timezone")
        timestamp = dt.astimezone(timezone.utc).isoformat()
    else:
        timestamp = validate_timestamp(data.get("timestamp"), 15)

    width = data.get("width")
    height = data.get("height")
    if (
        type(width) is not int
        or type(height) is not int
        or not (1 <= width <= MAX_MAP_DIMENSION)
        or not (1 <= height <= MAX_MAP_DIMENSION)
    ):
        raise ValueError("Invalid map dimensions")

    resolution = float(data["resolution"])
    origin_raw = data.get("origin")
    if (
        not math.isfinite(resolution)
        or resolution <= 0
        or not isinstance(origin_raw, list)
        or len(origin_raw) != 3
    ):
        raise ValueError("Invalid map geometry")

    origin = [float(v) for v in origin_raw]
    if not all(math.isfinite(v) for v in origin):
        raise ValueError("Invalid map origin values")

    encoded = data.get("image_base64")
    if not isinstance(encoded, str) or not encoded:
        raise ValueError("Missing image_base64")

    try:
        raw_png = base64.b64decode(encoded, validate=True)
    except (ValueError, binascii.Error) as exc:
        raise ValueError("Invalid base64 map payload") from exc

    if len(raw_png) > MAX_MAP_PAYLOAD_BYTES:
        raise ValueError("Decoded map image too large")

    try:
        with Image.open(io.BytesIO(raw_png)) as img:
            if img.format != "PNG":
                raise ValueError("Map image must be PNG")
            if img.size != (width, height):
                raise ValueError(
                    f"PNG size {img.size} does not match "
                    f"metadata {(width, height)}"
                )
            rgb_image = img.convert("RGB")
    except UnidentifiedImageError as exc:
        raise ValueError("Corrupted PNG map image") from exc

    map_dir = Path(map_dir)
    map_dir.mkdir(parents=True, exist_ok=True)

    final_image = map_dir / f"{LIVE_MAP_ID}.png"
    temp_image = map_dir / f"{LIVE_MAP_ID}.tmp.png"
    temp_manifest = map_dir / "latest.json.tmp"
    final_manifest = map_dir / "latest.json"

    try:
        rgb_image.save(temp_image, format="PNG")
        os.replace(temp_image, final_image)

        manifest = {
            "map_id": LIVE_MAP_ID,
            "frame_id": "map",
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": origin,
            "updated_at": timestamp,
            "source": str(data.get("source") or "ros2_live_slam"),
        }

        temp_manifest.write_text(
            json.dumps(manifest, indent=2),
            encoding="utf-8"
        )
        os.replace(temp_manifest, final_manifest)
        return manifest
    finally:
        if temp_image.exists():
            temp_image.unlink()
        if temp_manifest.exists():
            temp_manifest.unlink()


def save_live_obstacles(data, db_path=DB_PATH):
    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    if (
        data.get("frame_id") != "map"
        or data.get("is_simulated") is not False
    ):
        raise ValueError("Invalid live obstacles metadata")

    timestamp = validate_timestamp(data.get("timestamp"), 5)

    raw_points = data.get("points")
    if not isinstance(raw_points, list) or len(raw_points) > MAX_OBSTACLE_POINTS:
        raise ValueError("Invalid obstacles point list")

    cleaned = []
    for item in raw_points:
        if not isinstance(item, list) or len(item) != 2:
            raise ValueError("Invalid obstacle point item")
        px = float(item[0])
        py = float(item[1])
        if (
            not math.isfinite(px)
            or not math.isfinite(py)
            or abs(px) > 500.0
            or abs(py) > 500.0
        ):
            raise ValueError("Obstacle coordinates out of range")
        cleaned.append([round(px, 3), round(py, 3)])

    received_at = utc_now()
    source = str(data.get("source") or "lidar_scan")

    with closing(sqlite3.connect(db_path, timeout=10)) as db:
        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_live_obstacles (
                robot_id TEXT PRIMARY KEY,
                frame_id TEXT NOT NULL,
                source TEXT NOT NULL,
                point_count INTEGER NOT NULL,
                points_json TEXT NOT NULL,
                last_scan_at TEXT NOT NULL,
                received_at TEXT NOT NULL
            )
        """)
        db.execute("""
            INSERT INTO robot_live_obstacles (
                robot_id,
                frame_id,
                source,
                point_count,
                points_json,
                last_scan_at,
                received_at
            )
            VALUES (?, 'map', ?, ?, ?, ?, ?)
            ON CONFLICT(robot_id) DO UPDATE SET
                frame_id = excluded.frame_id,
                source = excluded.source,
                point_count = excluded.point_count,
                points_json = excluded.points_json,
                last_scan_at = excluded.last_scan_at,
                received_at = excluded.received_at
        """, (
            ROBOT_ID,
            source,
            len(cleaned),
            json.dumps(cleaned, separators=(",", ":")),
            timestamp,
            received_at,
        ))
        db.commit()

    return {"point_count": len(cleaned), "timestamp": timestamp}


def _ensure_control_columns(db):
    cols = {
        row[1]
        for row in db.execute("PRAGMA table_info(robot_control_state)")
    }
    additions = {
        "control_mode": "TEXT NOT NULL DEFAULT 'AUTO_NODE_NAV'",
        "last_waypoint_index": "INTEGER",
        "last_waypoint_total": "INTEGER",
        "last_missed_waypoints_json": "TEXT",
    }
    for col, col_def in additions.items():
        if col not in cols:
            db.execute(
                f"ALTER TABLE robot_control_state ADD COLUMN {col} {col_def}"
            )


def save_command_ack(data, db_path=DB_PATH):
    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    command_id = str(data.get("command_id") or "").strip()
    status = str(data.get("status") or "").strip().upper()
    if not command_id or status not in (
        "ACCEPTED",
        "IN_PROGRESS",
        "REJECTED",
        "SUCCEEDED",
        "FAILED",
        "CANCELED",
        "ESTOPPED",
        "CLEARED",
    ):
        raise ValueError("Invalid command_ack fields")

    timestamp = validate_timestamp(data.get("timestamp"), 15)
    detail = str(data.get("detail") or "")[:300]
    estop_active = 1 if data.get("estop_active") is True else 0

    clearance_m = data.get("clearance_m")
    if clearance_m is not None:
        clearance_m = float(clearance_m)
        if not math.isfinite(clearance_m) or not (0.0 <= clearance_m <= 20.0):
            raise ValueError("Invalid clearance_m")

    edge_state = data.get("edge_state")
    if edge_state is not None and edge_state not in (
        "OPEN", "RESTRICTED", "BLOCKED", "UNKNOWN"
    ):
        raise ValueError("Invalid edge_state")

    edge_id = data.get("edge_id")
    if edge_id is not None:
        edge_id = str(edge_id)[:64]

    wp_index = data.get("waypoint_index")
    if wp_index is not None:
        wp_index = int(wp_index)

    wp_total = data.get("waypoint_total")
    if wp_total is not None:
        wp_total = int(wp_total)

    missed_raw = data.get("missed_waypoints")
    missed_json = None
    if missed_raw is not None:
        if not isinstance(missed_raw, list):
            raise ValueError("Invalid missed_waypoints")
        missed_json = json.dumps([int(i) for i in missed_raw])

    with closing(sqlite3.connect(db_path, timeout=10)) as db:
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
                last_command_at TEXT
            )
        """)
        _ensure_control_columns(db)
        db.execute("""
            INSERT INTO robot_control_state (
                robot_id,
                estop_active,
                estop_reason,
                estop_updated_at,
                last_command_id,
                last_command_status,
                last_command_detail,
                last_clearance_m,
                last_edge_state,
                last_edge_id,
                last_waypoint_index,
                last_waypoint_total,
                last_missed_waypoints_json,
                last_command_at
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(robot_id) DO UPDATE SET
                estop_active = excluded.estop_active,
                estop_reason = CASE
                    WHEN excluded.last_command_status IN ('ESTOPPED', 'CLEARED')
                    THEN excluded.estop_reason
                    ELSE robot_control_state.estop_reason
                END,
                estop_updated_at = CASE
                    WHEN excluded.last_command_status IN ('ESTOPPED', 'CLEARED')
                    THEN excluded.estop_updated_at
                    ELSE robot_control_state.estop_updated_at
                END,
                last_command_id = excluded.last_command_id,
                last_command_status = excluded.last_command_status,
                last_command_detail = excluded.last_command_detail,
                last_clearance_m = excluded.last_clearance_m,
                last_edge_state = excluded.last_edge_state,
                last_edge_id = excluded.last_edge_id,
                last_waypoint_index = excluded.last_waypoint_index,
                last_waypoint_total = excluded.last_waypoint_total,
                last_missed_waypoints_json = excluded.last_missed_waypoints_json,
                last_command_at = excluded.last_command_at
        """, (
            ROBOT_ID,
            estop_active,
            detail if status in ("ESTOPPED", "CLEARED") else None,
            timestamp if status in ("ESTOPPED", "CLEARED") else None,
            command_id,
            status,
            detail,
            clearance_m,
            edge_state,
            edge_id,
            wp_index,
            wp_total,
            missed_json,
            timestamp,
        ))
        db.commit()

    return {
        "command_id": command_id,
        "status": status,
        "estop_active": bool(estop_active),
        "clearance_m": clearance_m,
        "edge_state": edge_state,
        "waypoint_index": wp_index,
        "waypoint_total": wp_total,
    }


def _upsert_collision_state(
    db,
    *,
    monitor_active: bool,
    blocked: bool,
    active: bool,
    action: str,
    action_type: int,
    polygon_name: str,
    mode: str,
    event_at: str,
    received_at: str,
):
    db.execute("""
        CREATE TABLE IF NOT EXISTS robot_collision_state (
            robot_id TEXT PRIMARY KEY,
            collision_monitor_active INTEGER NOT NULL DEFAULT 0,
            blocked INTEGER NOT NULL DEFAULT 0,
            active INTEGER NOT NULL DEFAULT 0,
            action TEXT NOT NULL DEFAULT 'CLEAR',
            action_type INTEGER NOT NULL DEFAULT 0,
            polygon_name TEXT NOT NULL DEFAULT '',
            mode TEXT NOT NULL DEFAULT 'idle',
            last_event_at TEXT,
            received_at TEXT NOT NULL
        )
    """)
    db.execute("""
        INSERT INTO robot_collision_state (
            robot_id,
            collision_monitor_active,
            blocked,
            active,
            action,
            action_type,
            polygon_name,
            mode,
            last_event_at,
            received_at
        )
        VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        ON CONFLICT(robot_id) DO UPDATE SET
            collision_monitor_active = excluded.collision_monitor_active,
            blocked = excluded.blocked,
            active = excluded.active,
            action = excluded.action,
            action_type = excluded.action_type,
            polygon_name = excluded.polygon_name,
            mode = excluded.mode,
            last_event_at = excluded.last_event_at,
            received_at = excluded.received_at
    """, (
        ROBOT_ID,
        1 if monitor_active else 0,
        1 if blocked else 0,
        1 if active else 0,
        action[:32],
        int(action_type),
        polygon_name[:128],
        mode[:32],
        event_at,
        received_at,
    ))


def save_collision_event(data, db_path=DB_PATH):
    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    timestamp = validate_timestamp(data.get("timestamp"), 15)
    action_type = int(data.get("action_type", 0))
    action = str(data.get("action") or "CLEAR").strip().upper()
    if not action:
        raise ValueError("Invalid collision action")

    blocked = bool(data.get("blocked", action_type == 1 or action == "STOP"))
    active = bool(data.get("active", action_type != 0 and action != "CLEAR"))
    monitor_active = bool(data.get("collision_monitor_active", True))
    polygon_name = str(data.get("polygon_name") or "")
    mode = str(data.get("mode") or "idle")
    received_at = utc_now()

    with closing(sqlite3.connect(db_path, timeout=10)) as db:
        _upsert_collision_state(
            db,
            monitor_active=monitor_active,
            blocked=blocked,
            active=active,
            action=action,
            action_type=action_type,
            polygon_name=polygon_name,
            mode=mode,
            event_at=timestamp,
            received_at=received_at,
        )
        db.commit()

    return {
        "action": action,
        "blocked": blocked,
        "polygon_name": polygon_name,
        "mode": mode,
        "collision_monitor_active": monitor_active,
    }


def save_message(kind, data, db_path=DB_PATH, map_dir=MAP_DIR, is_retained=False):
    if kind == "map":
        return save_live_map(data, map_dir=map_dir, allow_retained=is_retained)
    if kind == "obstacles":
        return save_live_obstacles(data, db_path=db_path)
    if kind == "command_ack":
        return save_command_ack(data, db_path=db_path)
    if kind == "collision":
        return save_collision_event(data, db_path=db_path)

    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    received_at = utc_now()

    with closing(sqlite3.connect(db_path, timeout=10)) as db:
        db.execute("""
            INSERT OR IGNORE INTO robot_live_state
                (robot_id, connection_state)
            VALUES (?, 'UNKNOWN')
        """, (ROBOT_ID,))

        if kind == "status":
            state = data.get("state")

            if state not in ("ONLINE", "OFFLINE"):
                raise ValueError("Invalid robot state")

            db.execute("""
                UPDATE robot_live_state
                SET connection_state = ?,
                    last_status_at = ?
                WHERE robot_id = ?
            """, (state, received_at, ROBOT_ID))

        elif kind == "heartbeat":
            hb_ts = validate_timestamp(data.get("timestamp"), 15)

            tf_status = data.get("tf_status")

            if tf_status not in ("available", "unavailable"):
                raise ValueError("Invalid TF status")

            db.execute("""
                UPDATE robot_live_state
                SET last_heartbeat_at = ?,
                    tf_status = ?
                WHERE robot_id = ?
            """, (received_at, tf_status, ROBOT_ID))

            if "collision_monitor_active" in data or "collision_action" in data:
                c_action = str(data.get("collision_action") or "CLEAR").strip().upper()
                c_blocked = bool(data.get("collision_blocked", c_action == "STOP"))
                c_active = c_action != "CLEAR"
                c_action_type = (
                    1 if c_blocked else (2 if c_action == "SLOWDOWN" else (0 if not c_active else 3))
                )
                _upsert_collision_state(
                    db,
                    monitor_active=bool(data.get("collision_monitor_active", False)),
                    blocked=c_blocked,
                    active=c_active,
                    action=c_action,
                    action_type=c_action_type,
                    polygon_name=str(data.get("collision_polygon") or ""),
                    mode="heartbeat",
                    event_at=hb_ts,
                    received_at=received_at,
                )

        elif kind == "pose":
            if (
                data.get("frame_id") != "map"
                or data.get("pose_source") != "tf2"
                or data.get("is_simulated") is not False
            ):
                raise ValueError("Invalid live pose metadata")

            timestamp = validate_timestamp(
                data.get("timestamp"), 5
            )

            x = float(data["x"])
            y = float(data["y"])
            yaw = float(data["yaw"])
            tf_age = float(data["tf_age_seconds"])

            if not all(
                math.isfinite(v)
                for v in (x, y, yaw, tf_age)
            ):
                raise ValueError("Invalid pose values")

            if not 0 <= tf_age <= 2.0:
                raise ValueError("TF is too old")

            db.execute("""
                UPDATE robot_live_state
                SET frame_id = 'map',
                    x = ?,
                    y = ?,
                    yaw = ?,
                    last_pose_at = ?,
                    tf_age_seconds = ?,
                    pose_source = 'tf2'
                WHERE robot_id = ?
            """, (
                x, y, yaw, timestamp, tf_age, ROBOT_ID
            ))

        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_live_obstacles (
                robot_id TEXT PRIMARY KEY,
                frame_id TEXT NOT NULL,
                source TEXT NOT NULL,
                point_count INTEGER NOT NULL,
                points_json TEXT NOT NULL,
                last_scan_at TEXT NOT NULL,
                received_at TEXT NOT NULL
            )
        """)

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
                last_command_at TEXT
            )
        """)
        _ensure_control_columns(db)

        db.execute("""
            CREATE TABLE IF NOT EXISTS robot_collision_state (
                robot_id TEXT PRIMARY KEY,
                collision_monitor_active INTEGER NOT NULL DEFAULT 0,
                blocked INTEGER NOT NULL DEFAULT 0,
                active INTEGER NOT NULL DEFAULT 0,
                action TEXT NOT NULL DEFAULT 'CLEAR',
                action_type INTEGER NOT NULL DEFAULT 0,
                polygon_name TEXT NOT NULL DEFAULT '',
                mode TEXT NOT NULL DEFAULT 'idle',
                last_event_at TEXT,
                received_at TEXT NOT NULL
            )
        """)

        db.commit()


def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code.is_failure:
        print(f"[MQTT] Connection rejected: {reason_code}", flush=True)
        return

    print("[MQTT] Connected to Ubuntu broker", flush=True)

    client.subscribe(
        f"{TOPIC_BASE}/+",
        qos=1
    )

    print(
        "[MQTT] Subscribed robot01 topics "
        "(status, heartbeat, pose, map, obstacles, command_ack, collision)",
        flush=True,
    )


def on_message(client, userdata, message):
    kind = message.topic.rsplit("/", 1)[-1]

    if kind not in (
        "status",
        "heartbeat",
        "pose",
        "map",
        "obstacles",
        "command_ack",
        "collision",
    ):
        return

    if kind == "map":
        max_bytes = MAX_MAP_PAYLOAD_BYTES
    elif kind == "obstacles":
        max_bytes = MAX_OBSTACLE_PAYLOAD_BYTES
    else:
        max_bytes = MAX_TELEMETRY_BYTES

    try:
        if len(message.payload) > max_bytes:
            raise ValueError("Payload too large")

        data = json.loads(message.payload.decode("utf-8"))

        if not isinstance(data, dict):
            raise ValueError("Payload is not an object")

        result = save_message(kind, data, is_retained=bool(message.retain))

        if kind == "map":
            print(
                f"[RECV] map: {result['width']}x{result['height']} "
                f"res={result['resolution']} updated={result['updated_at']}",
                flush=True
            )
        elif kind == "obstacles":
            print(
                f"[RECV] obstacles: {result['point_count']} pts "
                f"at {result['timestamp']}",
                flush=True
            )
        else:
            print(f"[RECV] {kind}: {data}", flush=True)

    except (
        ValueError, TypeError, KeyError,
        UnicodeError, json.JSONDecodeError,
        OSError, sqlite3.Error
    ) as exc:
        print(
            f"[REJECT] {message.topic}: {exc}",
            flush=True
        )


def main():
    mqtt_user = os.environ["MQTT_USER"]
    mqtt_password = os.environ["MQTT_PASSWORD"]

    init_db()

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id="firescout-robot-db-consumer",
        protocol=mqtt.MQTTv311
    )

    client.username_pw_set(
        mqtt_user,
        mqtt_password
    )

    client.on_connect = on_connect
    client.on_message = on_message

    print("[START] FIRE SCOUT Robot MQTT Consumer", flush=True)

    client.connect(MQTT_HOST, MQTT_PORT, 30)
    client.loop_forever()


if __name__ == "__main__":
    main()
