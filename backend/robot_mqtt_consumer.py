
import json
import math
import os
import sqlite3

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt
from dotenv import load_dotenv


BASE_DIR = Path(__file__).resolve().parent.parent
DB_PATH = BASE_DIR / "data" / "robot_live.sqlite3"

load_dotenv(BASE_DIR / "backend" / ".env")

MQTT_HOST = os.getenv("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
MQTT_USER = os.environ["MQTT_USER"]
MQTT_PASSWORD = os.environ["MQTT_PASSWORD"]

ROBOT_ID = "robot01"
TOPIC_BASE = f"firescout/robot/{ROBOT_ID}"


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


def init_db():
    DB_PATH.parent.mkdir(parents=True, exist_ok=True)

    with closing(sqlite3.connect(DB_PATH)) as db:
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

        db.commit()


def save_message(kind, data):
    if data.get("robot_id") != ROBOT_ID:
        raise ValueError("Unexpected robot_id")

    received_at = utc_now()

    with closing(sqlite3.connect(DB_PATH, timeout=10)) as db:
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
            validate_timestamp(data.get("timestamp"), 15)

            tf_status = data.get("tf_status")

            if tf_status not in ("available", "unavailable"):
                raise ValueError("Invalid TF status")

            db.execute("""
                UPDATE robot_live_state
                SET last_heartbeat_at = ?,
                    tf_status = ?
                WHERE robot_id = ?
            """, (received_at, tf_status, ROBOT_ID))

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

    print("[MQTT] Subscribed robot01 topics", flush=True)


def on_message(client, userdata, message):
    kind = message.topic.rsplit("/", 1)[-1]

    if kind not in ("status", "heartbeat", "pose"):
        return

    try:
        if len(message.payload) > 4096:
            raise ValueError("Payload too large")

        data = json.loads(message.payload.decode("utf-8"))

        if not isinstance(data, dict):
            raise ValueError("Payload is not an object")

        save_message(kind, data)

        print(f"[RECV] {kind}: {data}", flush=True)

    except (
        ValueError, TypeError, KeyError,
        UnicodeError, sqlite3.Error
    ) as exc:
        print(
            f"[REJECT] {message.topic}: {exc}",
            flush=True
        )


def main():
    init_db()

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id="firescout-robot-db-consumer",
        protocol=mqtt.MQTTv311
    )

    client.username_pw_set(
        MQTT_USER,
        MQTT_PASSWORD
    )

    client.on_connect = on_connect
    client.on_message = on_message

    print("[START] FIRE SCOUT Robot MQTT Consumer", flush=True)

    client.connect(MQTT_HOST, MQTT_PORT, 30)
    client.loop_forever()


if __name__ == "__main__":
    main()
