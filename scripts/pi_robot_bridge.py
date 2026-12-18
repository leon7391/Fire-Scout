#!/usr/bin/env python3
"""
FIRE SCOUT — Unified Raspberry Pi ROS 2 -> MQTT Bridge

Single ROS 2 node publishing all robot telemetry over one MQTT connection:
  - firescout/robot/<ROBOT_ID>/status     (ONLINE / LWT OFFLINE, retained)
  - firescout/robot/<ROBOT_ID>/heartbeat  (periodic TF health + timestamp)
  - firescout/robot/<ROBOT_ID>/pose       (TF2 map -> base_link pose)
  - firescout/robot/<ROBOT_ID>/map        (live /map OccupancyGrid as PNG base64)
  - firescout/robot/<ROBOT_ID>/obstacles  (live /scan LiDAR hit points in map frame)

No Pillow/NumPy required on Raspberry Pi (uses Python stdlib zlib + struct).

Usage on Raspberry Pi:
    source /opt/ros/<ros_distro>/setup.bash
    export MQTT_HOST=10.81.124.4
    export MQTT_PORT=1883
    export MQTT_USER=<your_mqtt_user>
    export MQTT_PASSWORD=<your_mqtt_password>
    python3 pi_robot_bridge.py
"""

import base64
import json
import math
import os
import struct
import time
import zlib

from datetime import datetime, timezone
from pathlib import Path


# Lookup table mapping ROS OccupancyGrid int8 values (-1..100) to grayscale bytes.
# Matches nav2_map_server convention: -1 (unknown) -> 205, 0 (free) -> 254, 100 (occupied) -> 0.
OCCUPANCY_LUT = {-1: 205}
for _v in range(0, 101):
    OCCUPANCY_LUT[_v] = int(round(254 * (100 - _v) / 100.0))


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(chunk_type)
    crc = zlib.crc32(data, crc) & 0xFFFFFFFF
    return (
        struct.pack("!I", len(data))
        + chunk_type
        + data
        + struct.pack("!I", crc)
    )


def encode_occupancy_grid_png(width: int, height: int, data) -> bytes:
    """Encode ROS OccupancyGrid row-major data (bottom-left origin) as top-down PNG."""
    if width <= 0 or height <= 0:
        raise ValueError("Map dimensions must be positive")
    if len(data) != width * height:
        raise ValueError(
            f"Map data length {len(data)} != {width}*{height}"
        )

    lut_get = OCCUPANCY_LUT.get
    rows = []

    # Flip vertically so PNG row 0 = top (+Y in ROS map frame), matching nav2_map_server.
    for r in range(height - 1, -1, -1):
        start = r * width
        row_slice = data[start:start + width]
        row_bytes = bytes(lut_get(int(cell), 205) for cell in row_slice)
        rows.append(b"\x00" + row_bytes)

    raw = b"".join(rows)
    ihdr = struct.pack("!IIBBBBB", width, height, 8, 0, 0, 0, 0)
    idat = zlib.compress(raw, level=6)

    return (
        b"\x89PNG\r\n\x1a\n"
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", idat)
        + _png_chunk(b"IEND", b"")
    )


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z)
    )


def build_status_payload(
    robot_id: str,
    state: str,
    timestamp: str | None = None,
) -> dict:
    payload = {
        "robot_id": robot_id,
        "state": state,
        "source": "raspberry_pi",
    }
    if timestamp is not None:
        payload["timestamp"] = timestamp
    return payload


def build_heartbeat_payload(
    robot_id: str,
    tf_available: bool,
    timestamp: str | None = None,
) -> dict:
    return {
        "robot_id": robot_id,
        "state": "ONLINE",
        "tf_status": "available" if tf_available else "unavailable",
        "timestamp": timestamp or utc_now_iso(),
    }


def build_pose_payload(
    robot_id: str,
    frame_id: str,
    x: float,
    y: float,
    yaw: float,
    tf_age_seconds: float,
    timestamp: str | None = None,
) -> dict:
    return {
        "robot_id": robot_id,
        "frame_id": frame_id or "map",
        "x": round(float(x), 4),
        "y": round(float(y), 4),
        "yaw": round(float(yaw), 5),
        "tf_age_seconds": round(max(0.0, float(tf_age_seconds)), 3),
        "pose_source": "tf2",
        "is_simulated": False,
        "timestamp": timestamp or utc_now_iso(),
    }


def build_map_payload(
    robot_id: str,
    frame_id: str,
    width: int,
    height: int,
    resolution: float,
    origin: list[float],
    grid_data,
    timestamp: str | None = None,
) -> dict:
    png_bytes = encode_occupancy_grid_png(width, height, grid_data)
    return {
        "robot_id": robot_id,
        "frame_id": frame_id or "map",
        "width": int(width),
        "height": int(height),
        "resolution": float(resolution),
        "origin": [float(origin[0]), float(origin[1]), float(origin[2])],
        "timestamp": timestamp or utc_now_iso(),
        "is_simulated": False,
        "source": "ros2_live_slam",
        "encoding": "png_base64",
        "image_base64": base64.b64encode(png_bytes).decode("ascii"),
    }


def extract_scan_points_map_frame(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tf_x: float,
    tf_y: float,
    tf_yaw: float,
    max_points: int = 180,
) -> list[list[float]]:
    """Project valid LaserScan ranges from laser frame into map frame (x, y) meters."""
    min_r = max(0.05, float(range_min))
    max_r = min(12.0, float(range_max)) if range_max > 0 else 12.0

    valid = []
    for idx, r in enumerate(ranges):
        rv = float(r)
        if math.isfinite(rv) and min_r <= rv <= max_r:
            valid.append((idx, rv))

    if not valid:
        return []

    stride = max(1, len(valid) // max(1, max_points))
    sampled = valid[::stride][:max_points]

    c = math.cos(tf_yaw)
    s = math.sin(tf_yaw)

    points = []
    for idx, rv in sampled:
        angle = angle_min + idx * angle_increment
        lx = rv * math.cos(angle)
        ly = rv * math.sin(angle)
        mx = tf_x + c * lx - s * ly
        my = tf_y + s * lx + c * ly
        if math.isfinite(mx) and math.isfinite(my):
            points.append([round(mx, 3), round(my, 3)])

    return points


def build_obstacles_payload(
    robot_id: str,
    frame_id: str,
    points: list[list[float]],
    timestamp: str | None = None,
) -> dict:
    return {
        "robot_id": robot_id,
        "frame_id": frame_id or "map",
        "source": "lidar_scan",
        "is_simulated": False,
        "timestamp": timestamp or utc_now_iso(),
        "point_count": len(points),
        "points": points,
    }


def _try_load_dotenv():
    try:
        from dotenv import load_dotenv
    except ImportError:
        return
    env_file = Path(__file__).resolve().parent / ".env"
    if env_file.is_file():
        load_dotenv(env_file)


def _create_mqtt_client(client_id: str):
    import paho.mqtt.client as mqtt

    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
            protocol=mqtt.MQTTv311,
        )
    return mqtt.Client(client_id=client_id, protocol=mqtt.MQTTv311)


def main():
    _try_load_dotenv()

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    mqtt_host = os.getenv("MQTT_HOST", "10.81.124.4")
    mqtt_port = int(os.getenv("MQTT_PORT", "1883"))
    mqtt_user = os.environ["MQTT_USER"]
    mqtt_password = os.environ["MQTT_PASSWORD"]

    robot_id = os.getenv("ROBOT_ID", "robot01")
    map_frame = os.getenv("MAP_FRAME", "map")
    base_frame = os.getenv("BASE_FRAME", "base_link")
    ros_map_topic = os.getenv("ROS_MAP_TOPIC", "/map")
    ros_scan_topic = os.getenv("ROS_SCAN_TOPIC", "/scan")

    pose_interval = float(os.getenv("POSE_PUBLISH_INTERVAL", "1.0"))
    heartbeat_interval = float(os.getenv("HEARTBEAT_INTERVAL", "2.0"))
    map_interval = float(os.getenv("MAP_PUBLISH_INTERVAL", "3.0"))
    obstacle_interval = float(os.getenv("OBSTACLE_PUBLISH_INTERVAL", "1.0"))
    max_obstacle_points = int(os.getenv("MAX_OBSTACLE_POINTS", "180"))
    max_tf_age = float(os.getenv("MAX_TF_AGE_SECONDS", "2.0"))

    topic_base = f"firescout/robot/{robot_id}"
    topic_status = f"{topic_base}/status"
    topic_heartbeat = f"{topic_base}/heartbeat"
    topic_pose = f"{topic_base}/pose"
    topic_map = f"{topic_base}/map"
    topic_obstacles = f"{topic_base}/obstacles"

    class FireScoutRobotBridge(Node):
        def __init__(self):
            super().__init__("firescout_robot_bridge")

            self.mqtt_connected = False
            self.tf_available = False
            self.latest_map_msg = None
            self.has_unsent_map = False
            self.last_map_publish_mono = 0.0
            self.last_obstacle_publish_mono = 0.0

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            self.client = _create_mqtt_client(f"firescout-{robot_id}-bridge")
            self.client.username_pw_set(mqtt_user, mqtt_password)
            self.client.reconnect_delay_set(1, 15)

            lwt_payload = json.dumps(
                build_status_payload(robot_id, "OFFLINE"),
                separators=(",", ":"),
            )
            self.client.will_set(topic_status, lwt_payload, qos=1, retain=True)
            self.client.on_connect = self._on_mqtt_connect
            self.client.on_disconnect = self._on_mqtt_disconnect
            self.client.connect_async(mqtt_host, mqtt_port, keepalive=15)
            self.client.loop_start()

            map_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.map_sub = self.create_subscription(
                OccupancyGrid,
                ros_map_topic,
                self._on_map,
                map_qos,
            )

            scan_qos = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            self.scan_sub = self.create_subscription(
                LaserScan,
                ros_scan_topic,
                self._on_scan,
                scan_qos,
            )

            self.pose_timer = self.create_timer(
                pose_interval, self._publish_pose
            )
            self.heartbeat_timer = self.create_timer(
                heartbeat_interval, self._publish_heartbeat
            )
            self.map_timer = self.create_timer(
                1.0, self._flush_map_if_due
            )

            self.get_logger().info(
                f"Unified FIRE SCOUT bridge started for {robot_id} -> "
                f"mqtt://{mqtt_host}:{mqtt_port}/{topic_base}/+ "
                f"(TF {map_frame}->{base_frame}, map={ros_map_topic}, scan={ros_scan_topic})"
            )

        def _on_mqtt_connect(self, client, userdata, flags, rc, properties=None):
            failed = rc.is_failure if hasattr(rc, "is_failure") else (rc != 0)
            if failed:
                self.get_logger().error(f"MQTT connect rejected: {rc}")
                return

            self.mqtt_connected = True
            online_payload = json.dumps(
                build_status_payload(robot_id, "ONLINE", utc_now_iso()),
                separators=(",", ":"),
            )
            client.publish(topic_status, online_payload, qos=1, retain=True)
            if self.latest_map_msg is not None:
                self.has_unsent_map = True
            self.get_logger().info("MQTT connected & ONLINE status published")

        def _on_mqtt_disconnect(self, client, userdata, *args):
            self.mqtt_connected = False

        def _publish_pose(self):
            try:
                tf = self.tf_buffer.lookup_transform(
                    map_frame,
                    base_frame,
                    Time(),
                    timeout=Duration(seconds=0.1),
                )
            except TransformException:
                self.tf_available = False
                return

            stamp = tf.header.stamp
            if stamp.sec == 0 and stamp.nanosec == 0:
                tf_age = 0.0
            else:
                now_ns = self.get_clock().now().nanoseconds
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                tf_age = max(0.0, (now_ns - stamp_ns) / 1e9)

            if tf_age > max_tf_age:
                self.tf_available = False
                return

            self.tf_available = True

            t = tf.transform.translation
            r = tf.transform.rotation
            yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)

            payload = build_pose_payload(
                robot_id=robot_id,
                frame_id=map_frame,
                x=t.x,
                y=t.y,
                yaw=yaw,
                tf_age_seconds=tf_age,
            )
            self.client.publish(
                topic_pose,
                json.dumps(payload, separators=(",", ":")),
                qos=0,
            )

        def _publish_heartbeat(self):
            payload = build_heartbeat_payload(
                robot_id=robot_id,
                tf_available=self.tf_available,
            )
            self.client.publish(
                topic_heartbeat,
                json.dumps(payload, separators=(",", ":")),
                qos=1,
            )

        def _on_scan(self, msg: LaserScan):
            if not self.mqtt_connected:
                return

            now_mono = time.monotonic()
            if (
                self.last_obstacle_publish_mono > 0.0
                and (now_mono - self.last_obstacle_publish_mono)
                < obstacle_interval
            ):
                return

            scan_frame = msg.header.frame_id.lstrip("/") or base_frame
            try:
                tf = self.tf_buffer.lookup_transform(
                    map_frame,
                    scan_frame,
                    Time(),
                    timeout=Duration(seconds=0.05),
                )
            except TransformException:
                return

            t = tf.transform.translation
            r = tf.transform.rotation
            tf_yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)

            points = extract_scan_points_map_frame(
                ranges=msg.ranges,
                angle_min=float(msg.angle_min),
                angle_increment=float(msg.angle_increment),
                range_min=float(msg.range_min),
                range_max=float(msg.range_max),
                tf_x=float(t.x),
                tf_y=float(t.y),
                tf_yaw=tf_yaw,
                max_points=max_obstacle_points,
            )

            payload = build_obstacles_payload(
                robot_id=robot_id,
                frame_id=map_frame,
                points=points,
            )
            result = self.client.publish(
                topic_obstacles,
                json.dumps(payload, separators=(",", ":")),
                qos=0,
            )
            if result.rc == 0:
                self.last_obstacle_publish_mono = now_mono

        def _on_map(self, msg: OccupancyGrid):
            self.latest_map_msg = msg
            self.has_unsent_map = True
            self._flush_map_if_due()

        def _flush_map_if_due(self):
            if (
                not self.mqtt_connected
                or not self.has_unsent_map
                or self.latest_map_msg is None
            ):
                return

            now_mono = time.monotonic()
            if (
                self.last_map_publish_mono > 0.0
                and (now_mono - self.last_map_publish_mono) < map_interval
            ):
                return

            msg = self.latest_map_msg
            info = msg.info
            width = int(info.width)
            height = int(info.height)
            if width <= 0 or height <= 0:
                return

            frame_id = msg.header.frame_id.lstrip("/") or map_frame
            pos = info.origin.position
            ori = info.origin.orientation
            origin_yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)

            try:
                payload = build_map_payload(
                    robot_id=robot_id,
                    frame_id=frame_id,
                    width=width,
                    height=height,
                    resolution=float(info.resolution),
                    origin=[float(pos.x), float(pos.y), origin_yaw],
                    grid_data=msg.data,
                )
                encoded = json.dumps(payload, separators=(",", ":"))
                result = self.client.publish(topic_map, encoded, qos=1)
                if result.rc == 0:
                    self.last_map_publish_mono = now_mono
                    self.has_unsent_map = False
                    self.get_logger().info(
                        f"Published live map {width}x{height} "
                        f"({len(encoded) / 1024:.1f} KB, "
                        f"res={info.resolution:.3f})"
                    )
                else:
                    self.get_logger().warning(
                        f"MQTT map publish returned rc={result.rc}"
                    )
            except Exception as exc:
                self.get_logger().error(f"Map encode/publish error: {exc}")

        def shutdown_mqtt(self):
            try:
                offline_payload = json.dumps(
                    build_status_payload(robot_id, "OFFLINE", utc_now_iso()),
                    separators=(",", ":"),
                )
                info = self.client.publish(
                    topic_status, offline_payload, qos=1, retain=True
                )
                info.wait_for_publish(timeout=1.0)
            except Exception:
                pass
            finally:
                self.client.loop_stop()
                self.client.disconnect()

    rclpy.init()
    node = FireScoutRobotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_mqtt()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
