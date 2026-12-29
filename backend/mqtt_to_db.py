
import os
import re
import json
import math
import time
import sqlite3

from pathlib import Path
from datetime import datetime, timedelta, timezone

import paho.mqtt.client as mqtt
from dotenv import load_dotenv

try:
    from .event_rules import (
        init_event_tables,
        evaluate_telemetry,
        add_event,
    )
except ImportError:
    from event_rules import (
        init_event_tables,
        evaluate_telemetry,
        add_event,
    )


BASE_DIR = Path(__file__).resolve().parent.parent
DB_PATH = BASE_DIR / "data" / "firescout.db"

load_dotenv(BASE_DIR / "backend" / ".env")

MQTT_HOST = os.getenv("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
MQTT_USER = os.environ["MQTT_USER"]
MQTT_PASSWORD = os.environ["MQTT_PASSWORD"]

TEMP_ALERT_C = float(os.getenv("TEMP_ALERT_C", os.getenv("TEMP_HIGH_C", "38.5")))
MQ2_ALERT_V = float(os.getenv("MQ2_ALERT_V", os.getenv("MQ2_ELEVATED_V", "1.45")))
MQ2_ALERT_RAW = int(
    os.getenv("MQ2_ALERT_RAW", str(int(round((MQ2_ALERT_V / 3.3) * 4095))))
)
SENSOR_RETENTION_DAYS = int(os.getenv("SENSOR_RETENTION_DAYS", "30"))
EVENTS_RETENTION_DAYS = int(os.getenv("EVENTS_RETENTION_DAYS", "90"))
DB_MAINTENANCE_INTERVAL_SECONDS = int(
    os.getenv("DB_MAINTENANCE_INTERVAL_SECONDS", "3600")
)

TOPICS = [
    "firescout/nodes/+/telemetry",
    "firescout/nodes/+/status",
    "firescout/nodes/+/heartbeat",
]


def now_utc():
    return datetime.now(timezone.utc).isoformat(
        timespec="seconds"
    )


def parse_mq2_fields(data):
    """Accept mq2_voltage (V, new firmware), mq2_raw (0-4095, legacy), or both."""
    has_voltage = "mq2_voltage" in data and data["mq2_voltage"] is not None
    has_raw = "mq2_raw" in data and data["mq2_raw"] is not None

    if not has_voltage and not has_raw:
        raise ValueError("Telemetry must include mq2_voltage or mq2_raw")

    if has_voltage:
        v_raw = data["mq2_voltage"]
        if isinstance(v_raw, bool):
            raise ValueError("Invalid MQ2 voltage type")
        mq2_voltage = float(v_raw)
        if not (math.isfinite(mq2_voltage) and 0.0 <= mq2_voltage <= 3.6):
            raise ValueError("Invalid MQ2 voltage range")
        mq2_voltage = round(mq2_voltage, 4)
    else:
        mq2_voltage = None

    if has_raw:
        raw = data["mq2_raw"]
        if type(raw) is not int or not (0 <= raw <= 4095):
            raise ValueError("Invalid MQ2 raw value")
    else:
        raw = max(0, min(4095, int(round((mq2_voltage / 3.3) * 4095))))

    if mq2_voltage is None:
        mq2_voltage = round((raw / 4095.0) * 3.3, 4)

    return raw, mq2_voltage


def run_db_maintenance(
    db: sqlite3.Connection,
    sensor_retention_days: int = SENSOR_RETENTION_DAYS,
    events_retention_days: int = EVENTS_RETENTION_DAYS,
) -> dict:
    """Prune expired telemetry/event rows and truncate SQLite WAL file."""
    now = datetime.now(timezone.utc)
    deleted_readings = 0
    deleted_events = 0

    with db:
        if sensor_retention_days > 0:
            cutoff_readings = (
                now - timedelta(days=sensor_retention_days)
            ).isoformat(timespec="seconds")
            cur = db.execute(
                "DELETE FROM sensor_readings WHERE received_at < ?",
                (cutoff_readings,),
            )
            deleted_readings = cur.rowcount if cur.rowcount > 0 else 0

        if events_retention_days > 0:
            cutoff_events = (
                now - timedelta(days=events_retention_days)
            ).isoformat(timespec="seconds")
            cur = db.execute(
                "DELETE FROM system_events WHERE created_at < ?",
                (cutoff_events,),
            )
            deleted_events = cur.rowcount if cur.rowcount > 0 else 0

    checkpoint_row = db.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()
    return {
        "deleted_readings": deleted_readings,
        "deleted_events": deleted_events,
        "checkpoint": list(checkpoint_row) if checkpoint_row else None,
    }


class DuplicateTelemetry(Exception):
    pass


def init_sensor_db(db: sqlite3.Connection) -> None:
    """Ensure sensor_readings, sensor_nodes, dedup index, and event tables exist."""
    db.executescript("""
        CREATE TABLE IF NOT EXISTS sensor_readings (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            received_at TEXT NOT NULL,
            node_id TEXT NOT NULL,
            temperature_c REAL NOT NULL,
            humidity_pct REAL NOT NULL,
            mq2_raw INTEGER NOT NULL,
            boot_id TEXT,
            seq INTEGER,
            mq2_voltage REAL
        );

        CREATE INDEX IF NOT EXISTS idx_sensor_node_time
        ON sensor_readings(node_id, received_at);

        CREATE TABLE IF NOT EXISTS sensor_nodes (
            node_id TEXT PRIMARY KEY,
            mqtt_node TEXT NOT NULL UNIQUE,
            status TEXT NOT NULL DEFAULT 'unknown',
            last_seen TEXT,
            last_status_at TEXT,
            map_id TEXT,
            map_x REAL,
            map_y REAL,
            map_frame TEXT NOT NULL DEFAULT 'map',
            last_heartbeat_at TEXT,
            wifi_rssi INTEGER,
            uptime_ms INTEGER,
            sht31_ok INTEGER
        );
    """)

    reading_upgrades = {
        "boot_id": "TEXT",
        "seq": "INTEGER",
        "mq2_voltage": "REAL",
    }
    existing_reading_cols = {
        row[1]
        for row in db.execute("PRAGMA table_info(sensor_readings)")
    }
    for col, col_def in reading_upgrades.items():
        if col not in existing_reading_cols:
            db.execute(f"ALTER TABLE sensor_readings ADD COLUMN {col} {col_def}")

    node_upgrades = {
        "last_heartbeat_at": "TEXT",
        "wifi_rssi": "INTEGER",
        "uptime_ms": "INTEGER",
        "sht31_ok": "INTEGER",
    }
    existing_node_cols = {
        row[1]
        for row in db.execute("PRAGMA table_info(sensor_nodes)")
    }
    for col, col_def in node_upgrades.items():
        if col not in existing_node_cols:
            db.execute(f"ALTER TABLE sensor_nodes ADD COLUMN {col} {col_def}")

    db.execute("""
        CREATE UNIQUE INDEX IF NOT EXISTS idx_readings_node_boot_seq
        ON sensor_readings(node_id, boot_id, seq)
        WHERE boot_id IS NOT NULL
          AND seq IS NOT NULL
    """)
    db.commit()
    init_event_tables(db)


def handle_mqtt_message(
    db: sqlite3.Connection,
    topic: str,
    payload: bytes,
    *,
    timestamp: str | None = None,
    received_epoch: int | None = None,
    temp_alert_c: float = TEMP_ALERT_C,
    mq2_alert_raw: int = MQ2_ALERT_RAW,
    mq2_alert_v: float = MQ2_ALERT_V,
) -> dict:
    """Parse, validate, and persist a single sensor-node MQTT message."""
    parts = topic.split("/")

    if (
        len(parts) != 4
        or parts[0] != "firescout"
        or parts[1] != "nodes"
        or not re.fullmatch(r"node[0-9]{2,}", parts[2])
        or parts[3] not in ("telemetry", "status", "heartbeat")
    ):
        raise ValueError("Invalid MQTT topic")

    mqtt_node = parts[2]
    message_type = parts[3]
    node_id = "firescout_node_" + mqtt_node[4:]
    ts = timestamp or now_utc()

    if message_type == "telemetry":
        data = json.loads(payload.decode("utf-8"))

        if not isinstance(data, dict):
            raise ValueError("Expected JSON object")

        if data.get("node_id") != node_id:
            raise ValueError("node_id does not match MQTT topic")

        has_boot_id = "boot_id" in data
        has_seq = "seq" in data

        if has_boot_id != has_seq:
            raise ValueError("Telemetry must contain both boot_id and seq")

        if has_boot_id:
            boot_id = data["boot_id"]
            seq = data["seq"]

            if (
                not isinstance(boot_id, str)
                or not re.fullmatch(r"[0-9a-fA-F]{8}", boot_id)
            ):
                raise ValueError("Invalid boot_id")

            if type(seq) is not int or seq < 1:
                raise ValueError("Invalid telemetry seq")
        else:
            boot_id = None
            seq = None

        temp_raw = data["temperature"]
        hum_raw = data["humidity"]
        if isinstance(temp_raw, bool) or isinstance(hum_raw, bool):
            raise ValueError("Invalid sensor values")

        temp = float(temp_raw)
        hum = float(hum_raw)
        raw, mq2_voltage = parse_mq2_fields(data)

        if not (
            math.isfinite(temp)
            and -40 <= temp <= 125
            and math.isfinite(hum)
            and 0 <= hum <= 100
        ):
            raise ValueError("Invalid sensor values")

        is_simulated = data.get("simulated") is True
        epoch = int(time.time()) if received_epoch is None else int(received_epoch)

        with db:
            previous = db.execute("""
                SELECT status
                FROM sensor_nodes
                WHERE node_id = ?
            """, (node_id,)).fetchone()

            db.execute("""
                INSERT INTO sensor_nodes (
                    node_id, mqtt_node,
                    status, last_seen
                )
                VALUES (?, ?, 'online', ?)
                ON CONFLICT(node_id)
                DO UPDATE SET
                    status = 'online',
                    last_seen = excluded.last_seen
            """, (node_id, mqtt_node, ts))

            cursor = db.execute("""
                INSERT INTO sensor_readings (
                    received_at,
                    node_id,
                    temperature_c,
                    humidity_pct,
                    mq2_raw,
                    mq2_voltage,
                    boot_id,
                    seq
                )
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(node_id, boot_id, seq)
                WHERE boot_id IS NOT NULL
                AND seq IS NOT NULL
                DO NOTHING
            """, (ts, node_id, temp, hum, raw, mq2_voltage, boot_id, seq))

            if cursor.rowcount == 0:
                raise DuplicateTelemetry(
                    f"{node_id} | boot_id={boot_id} | seq={seq}"
                )

            reading_id = cursor.lastrowid

            evaluate_telemetry(
                db,
                node_id,
                temp,
                raw,
                ts,
                epoch,
                reading_id,
                is_simulated,
                temp_alert_c,
                mq2_alert_raw,
                mq2_voltage=mq2_voltage,
                mq2_voltage_limit=mq2_alert_v,
            )

            if previous and previous[0] == "offline":
                add_event(
                    db, node_id,
                    "node_online",
                    "info",
                    "Node resumed sending telemetry",
                    ts,
                    source="telemetry",
                    is_simulated=is_simulated,
                    reading_id=reading_id,
                )

        print(
            f"[SAVED] {node_id} | "
            f"Temp: {temp:.2f} C | "
            f"Hum: {hum:.2f}% | "
            f"MQ2: {mq2_voltage:.3f} V (raw {raw})"
        )
        return {
            "type": "telemetry",
            "node_id": node_id,
            "reading_id": reading_id,
            "temperature_c": temp,
            "humidity_pct": hum,
            "mq2_raw": raw,
            "mq2_voltage": mq2_voltage,
        }

    if message_type == "status":
        status = payload.decode("utf-8").strip().lower()

        if status not in ("online", "offline"):
            raise ValueError("Invalid node status")

        with db:
            previous = db.execute("""
                SELECT status
                FROM sensor_nodes
                WHERE node_id = ?
            """, (node_id,)).fetchone()

            db.execute("""
                INSERT INTO sensor_nodes (
                    node_id, mqtt_node,
                    status, last_status_at
                )
                VALUES (?, ?, ?, ?)
                ON CONFLICT(node_id)
                DO UPDATE SET
                    status = excluded.status,
                    last_status_at = excluded.last_status_at
            """, (node_id, mqtt_node, status, ts))

            if previous is None or previous[0] != status:
                add_event(
                    db, node_id,
                    f"node_{status}",
                    "warning" if status == "offline" else "info",
                    f"Node status changed to {status}",
                    ts,
                    source="mqtt_status",
                )

        print(f"[STATUS] {node_id}: {status}")
        return {"type": "status", "node_id": node_id, "status": status}

    # heartbeat
    data = json.loads(payload.decode("utf-8"))

    if not isinstance(data, dict):
        raise ValueError("Invalid heartbeat JSON")

    if data.get("node_id") != node_id:
        raise ValueError("Heartbeat node_id mismatch")

    uptime = data.get("uptime_ms")
    rssi = data.get("wifi_rssi")
    sht31_ok = data.get("sht31_ok")

    if (
        type(uptime) is not int
        or uptime < 0
        or type(rssi) is not int
        or not -127 <= rssi <= 0
        or type(sht31_ok) is not bool
    ):
        raise ValueError("Invalid heartbeat fields")

    with db:
        previous = db.execute("""
            SELECT sht31_ok
            FROM sensor_nodes
            WHERE node_id = ?
        """, (node_id,)).fetchone()

        db.execute("""
            INSERT INTO sensor_nodes (
                node_id,
                mqtt_node,
                status,
                last_heartbeat_at,
                wifi_rssi,
                uptime_ms,
                sht31_ok
            )
            VALUES (?, ?, 'online', ?, ?, ?, ?)
            ON CONFLICT(node_id)
            DO UPDATE SET
                status = 'online',
                last_heartbeat_at = excluded.last_heartbeat_at,
                wifi_rssi = excluded.wifi_rssi,
                uptime_ms = excluded.uptime_ms,
                sht31_ok = excluded.sht31_ok
        """, (node_id, mqtt_node, ts, rssi, uptime, int(sht31_ok)))

        old_health = previous[0] if previous is not None else None

        if not sht31_ok and old_health != 0:
            add_event(
                db,
                node_id,
                "sensor_fault",
                "warning",
                "SHT31 sensor unavailable",
                ts,
                source="heartbeat",
            )
        elif sht31_ok and old_health == 0:
            add_event(
                db,
                node_id,
                "sensor_recovered",
                "info",
                "SHT31 sensor recovered",
                ts,
                source="heartbeat",
            )

    print(
        f"[HEARTBEAT] {node_id} | "
        f"RSSI: {rssi} dBm | "
        f"Uptime: {uptime} ms | "
        f"SHT31: {'OK' if sht31_ok else 'FAULT'}"
    )
    return {
        "type": "heartbeat",
        "node_id": node_id,
        "wifi_rssi": rssi,
        "uptime_ms": uptime,
        "sht31_ok": sht31_ok,
    }


def main():
    DB_PATH.parent.mkdir(parents=True, exist_ok=True)

    db = sqlite3.connect(DB_PATH, timeout=15)
    db.execute("PRAGMA journal_mode=WAL")
    db.execute("PRAGMA synchronous=NORMAL")
    db.execute("PRAGMA busy_timeout=15000")

    init_sensor_db(db)
    startup_maint = run_db_maintenance(db)
    last_maintenance = [time.monotonic()]
    print(
        f"FIRE SCOUT Database Ready | "
        f"Alerts synced: Temp>={TEMP_ALERT_C}C, MQ2>={MQ2_ALERT_V}V | "
        f"Startup cleanup: -{startup_maint['deleted_readings']} readings, "
        f"-{startup_maint['deleted_events']} events"
    )

    def on_connect(
        client, userdata, flags, reason_code, properties
    ):
        if reason_code.is_failure:
            print("MQTT connection failed:", reason_code)
            return

        print("MQTT Connected!")

        for topic in TOPICS:
            result, _ = client.subscribe(topic, qos=1)

            if result == mqtt.MQTT_ERR_SUCCESS:
                print("Subscribed:", topic)
            else:
                print("Subscription failed:", topic)

    def on_message(client, userdata, msg):
        now_mono = time.monotonic()
        if (now_mono - last_maintenance[0]) >= DB_MAINTENANCE_INTERVAL_SECONDS:
            try:
                maint = run_db_maintenance(db)
                last_maintenance[0] = now_mono
                print(
                    f"[MAINT] Pruned -{maint['deleted_readings']} readings, "
                    f"-{maint['deleted_events']} events, WAL checkpointed"
                )
            except sqlite3.Error as maint_err:
                print("[MAINT ERROR]", maint_err)
        try:
            handle_mqtt_message(db, msg.topic, msg.payload)
        except DuplicateTelemetry as exc:
            print(f"[DUPLICATE] Skipped: {exc}")
        except (
            ValueError, TypeError, KeyError,
            UnicodeError, json.JSONDecodeError
        ) as error:
            print("[INVALID]", error)

        except sqlite3.Error as error:
            print("[DATABASE ERROR]", error)

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id="firescout-db-subscriber"
    )

    client.username_pw_set(MQTT_USER, MQTT_PASSWORD)
    client.on_connect = on_connect
    client.on_message = on_message
    client.reconnect_delay_set(1, 30)

    try:
        print("Connecting to MQTT Broker...")
        client.connect(MQTT_HOST, MQTT_PORT, 60)
        client.loop_forever()

    except KeyboardInterrupt:
        print("\nStopping FIRE SCOUT Database...")

    finally:
        client.disconnect()
        db.close()


if __name__ == "__main__":
    main()

