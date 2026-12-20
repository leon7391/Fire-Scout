#!/usr/bin/env python3
"""
FIRE SCOUT — Unified Raspberry Pi ROS 2 -> MQTT Bridge

Single ROS 2 node publishing all robot telemetry over one MQTT connection:
  - firescout/robot/<ROBOT_ID>/status     (ONLINE / LWT OFFLINE, retained)
  - firescout/robot/<ROBOT_ID>/heartbeat  (periodic TF health + timestamp)
  - firescout/robot/<ROBOT_ID>/pose       (TF2 map -> base_link pose)
  - firescout/robot/<ROBOT_ID>/map        (live /map OccupancyGrid as PNG base64)
  - firescout/robot/<ROBOT_ID>/obstacles  (live /scan LiDAR hit points in map frame)
  - firescout/robot/<ROBOT_ID>/command_ack (E-STOP / goal / LiDAR inspection feedback)

Subscribes to operator control topics:
  - firescout/robot/<ROBOT_ID>/estop      (immediate zero /cmd_vel + cancel Nav2 goal)
  - firescout/robot/<ROBOT_ID>/command    (NAVIGATE_AND_INSPECT / INSPECT_HERE / CANCEL)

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


def classify_clearance_m(clearance_m: float | None) -> str:
    """Classify corridor clearance using FIRE-SCOUT reference thresholds."""
    if clearance_m is None or not math.isfinite(clearance_m):
        return "UNKNOWN"
    if clearance_m < 0.60:
        return "BLOCKED"
    if clearance_m < 0.90:
        return "RESTRICTED"
    return "OPEN"


def estimate_corridor_clearance_m(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_forward_m: float = 0.35,
    max_forward_m: float = 2.50,
    corridor_half_width_m: float = 1.00,
    uncertainty_margin_m: float = 0.05,
) -> tuple[float | None, int]:
    """
    Estimate effective passable lateral clearance (meters) in front of the robot
    from a 2D LaserScan inside x in [min_forward_m, max_forward_m],
    y in [-corridor_half_width_m, +corridor_half_width_m].

    Returns (effective_clearance_m, valid_forward_ray_count).
    """
    min_r = max(0.05, float(range_min))
    max_r = min(12.0, float(range_max)) if range_max > 0 else 12.0

    valid_forward_rays = 0
    obstacle_ys = []

    for idx, r in enumerate(ranges):
        rv = float(r)
        angle = angle_min + idx * angle_increment
        # Only consider forward hemisphere (within +/- 75 deg of robot +X).
        if abs(angle) > math.radians(75.0):
            continue
        if not math.isfinite(rv) or rv < min_r or rv > max_r:
            continue

        valid_forward_rays += 1
        lx = rv * math.cos(angle)
        ly = rv * math.sin(angle)

        if min_forward_m <= lx <= max_forward_m and abs(ly) <= corridor_half_width_m:
            obstacle_ys.append(ly)

    if valid_forward_rays < 3:
        return None, valid_forward_rays

    # Sort boundary walls [-W, +W] plus any obstacles inside the forward box
    # and find the widest unobstructed lateral gap.
    coords = [-corridor_half_width_m, corridor_half_width_m] + obstacle_ys
    coords.sort()

    widest_gap = 0.0
    for i in range(len(coords) - 1):
        gap = coords[i + 1] - coords[i]
        if gap > widest_gap:
            widest_gap = gap

    effective = max(0.0, widest_gap - uncertainty_margin_m)
    return round(effective, 3), valid_forward_rays


def build_command_ack_payload(
    robot_id: str,
    command_id: str,
    status: str,
    detail: str,
    estop_active: bool,
    clearance_m: float | None = None,
    edge_state: str | None = None,
    edge_id: str | None = None,
    timestamp: str | None = None,
) -> dict:
    payload = {
        "robot_id": robot_id,
        "command_id": command_id,
        "status": status,
        "detail": detail,
        "estop_active": bool(estop_active),
        "timestamp": timestamp or utc_now_iso(),
    }
    if clearance_m is not None:
        payload["clearance_m"] = round(float(clearance_m), 3)
    if edge_state is not None:
        payload["edge_state"] = edge_state
    if edge_id is not None:
        payload["edge_id"] = edge_id
    return payload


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
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    try:
        from nav2_msgs.action import NavigateToPose
    except ImportError:
        NavigateToPose = None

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
    topic_estop = f"{topic_base}/estop"
    topic_command = f"{topic_base}/command"
    topic_command_ack = f"{topic_base}/command_ack"
    cmd_vel_topic = os.getenv("ROS_CMD_VEL_TOPIC", "/cmd_vel")

    class FireScoutRobotBridge(Node):
        def __init__(self):
            super().__init__("firescout_robot_bridge")

            self.mqtt_connected = False
            self.tf_available = False
            self.estop_active = False
            self.estop_burst_remaining = 0
            self.active_base_frame = None
            self.last_scan_mono = 0.0
            self.last_scan_frame = None
            self.last_scan_msg = None
            self.last_pose_warn_mono = 0.0
            self.logged_stationary_tf = False
            self.latest_map_msg = None
            self.has_unsent_map = False
            self.last_map_publish_mono = 0.0
            self.last_obstacle_publish_mono = 0.0
            self.active_goal_handle = None
            self.active_command_id = None
            self.active_command_edge_id = None
            self.pending_mqtt_events = []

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
            self.client.on_message = self._on_mqtt_message
            self.client.connect_async(mqtt_host, mqtt_port, keepalive=15)
            self.client.loop_start()

            self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
            self.nav_client = (
                ActionClient(self, NavigateToPose, "navigate_to_pose")
                if NavigateToPose is not None
                else None
            )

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
            self.control_timer = self.create_timer(
                0.1, self._process_control_events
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
            client.subscribe(topic_estop, qos=1)
            client.subscribe(topic_command, qos=1)
            online_payload = json.dumps(
                build_status_payload(robot_id, "ONLINE", utc_now_iso()),
                separators=(",", ":"),
            )
            client.publish(topic_status, online_payload, qos=1, retain=True)
            if self.latest_map_msg is not None:
                self.has_unsent_map = True
            self.get_logger().info(
                "MQTT connected, ONLINE status published, subscribed to estop & command"
            )

        def _on_mqtt_disconnect(self, client, userdata, *args):
            self.mqtt_connected = False

        def _on_mqtt_message(self, client, userdata, msg):
            kind = msg.topic.rsplit("/", 1)[-1]
            if kind not in ("estop", "command"):
                return
            try:
                data = json.loads(msg.payload.decode("utf-8"))
                if isinstance(data, dict):
                    self.pending_mqtt_events.append((kind, data))
            except Exception as exc:
                self.get_logger().warning(f"Ignored invalid MQTT {kind}: {exc}")

        def _publish_ack(
            self,
            command_id: str,
            status: str,
            detail: str,
            clearance_m: float | None = None,
            edge_state: str | None = None,
            edge_id: str | None = None,
        ):
            payload = build_command_ack_payload(
                robot_id=robot_id,
                command_id=command_id,
                status=status,
                detail=detail,
                estop_active=self.estop_active,
                clearance_m=clearance_m,
                edge_state=edge_state,
                edge_id=edge_id,
            )
            self.client.publish(
                topic_command_ack,
                json.dumps(payload, separators=(",", ":")),
                qos=1,
            )

        def _publish_zero_twist(self):
            self.cmd_vel_pub.publish(Twist())

        def _cancel_active_goal(self):
            if self.active_goal_handle is not None:
                try:
                    self.active_goal_handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().warning(f"Cancel goal error: {exc}")
                self.active_goal_handle = None

        def _measure_current_clearance(self):
            scan = self.last_scan_msg
            scan_age = (
                time.monotonic() - self.last_scan_mono
                if self.last_scan_mono > 0.0
                else float("inf")
            )
            if scan is None or scan_age > 3.0:
                return None, "UNKNOWN", "No fresh /scan available"

            clearance_m, ray_count = estimate_corridor_clearance_m(
                ranges=scan.ranges,
                angle_min=float(scan.angle_min),
                angle_increment=float(scan.angle_increment),
                range_min=float(scan.range_min),
                range_max=float(scan.range_max),
            )
            state = classify_clearance_m(clearance_m)
            detail = (
                f"LiDAR clearance={clearance_m:.2f}m ({state}, {ray_count} forward rays)"
                if clearance_m is not None
                else f"Insufficient forward LiDAR rays ({ray_count})"
            )
            return clearance_m, state, detail

        def _handle_estop(self, data: dict):
            if data.get("robot_id") != robot_id:
                return
            action = str(data.get("action", "STOP")).upper()
            command_id = str(data.get("command_id") or "estop")
            reason = str(data.get("reason") or "Operator E-STOP")

            if action == "CLEAR":
                self.estop_active = False
                self.estop_burst_remaining = 0
                self.get_logger().info(f"E-STOP cleared: {reason}")
                self._publish_ack(command_id, "CLEARED", f"E-STOP cleared: {reason}")
                return

            self.estop_active = True
            self.estop_burst_remaining = 10
            self._publish_zero_twist()
            self._cancel_active_goal()
            self.active_command_id = None
            self.get_logger().warning(f"E-STOP ENGAGED: {reason}")
            self._publish_ack(command_id, "ESTOPPED", f"E-STOP active: {reason}")

        def _handle_command(self, data: dict):
            if data.get("robot_id") != robot_id:
                return
            command_id = str(data.get("command_id") or "cmd_unknown")
            cmd_type = str(data.get("command_type") or "").upper()
            edge_id = data.get("edge_id")

            if cmd_type == "CANCEL":
                self._cancel_active_goal()
                self._publish_zero_twist()
                self.active_command_id = None
                self._publish_ack(command_id, "CANCELED", "Active goal canceled by operator")
                return

            if cmd_type == "INSPECT_HERE":
                clearance_m, state, detail = self._measure_current_clearance()
                self._publish_ack(
                    command_id,
                    "SUCCEEDED",
                    detail,
                    clearance_m=clearance_m,
                    edge_state=state,
                    edge_id=edge_id,
                )
                return

            if self.estop_active:
                self._publish_ack(
                    command_id,
                    "REJECTED",
                    "E-STOP is active; clear E-STOP before sending goals",
                    edge_id=edge_id,
                )
                return

            if cmd_type not in ("NAVIGATE_TO_POSE", "NAVIGATE_AND_INSPECT"):
                self._publish_ack(
                    command_id,
                    "REJECTED",
                    f"Unsupported command_type: {cmd_type}",
                    edge_id=edge_id,
                )
                return

            if self.nav_client is None or not self.nav_client.wait_for_server(timeout_sec=1.0):
                self._publish_ack(
                    command_id,
                    "FAILED",
                    "Nav2 navigate_to_pose action server is unavailable",
                    edge_id=edge_id,
                )
                return

            target = data.get("target_pose") or {}
            try:
                tx = float(target["x"])
                ty = float(target["y"])
                tyaw = float(target.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError):
                self._publish_ack(command_id, "REJECTED", "Invalid target_pose")
                return

            goal_msg = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = map_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = tx
            pose.pose.position.y = ty
            pose.pose.orientation.z = math.sin(tyaw / 2.0)
            pose.pose.orientation.w = math.cos(tyaw / 2.0)
            goal_msg.pose = pose

            self._cancel_active_goal()
            self.active_command_id = command_id
            self.active_command_edge_id = edge_id

            self.get_logger().info(
                f"Sending Nav2 goal {command_id}: ({tx:.2f}, {ty:.2f}, yaw={tyaw:.2f})"
            )
            send_future = self.nav_client.send_goal_async(goal_msg)
            send_future.add_done_callback(
                lambda fut, cid=command_id, ct=cmd_type, eid=edge_id: self._on_goal_response(
                    fut, cid, ct, eid
                )
            )

        def _on_goal_response(self, future, command_id: str, cmd_type: str, edge_id: str | None):
            try:
                goal_handle = future.result()
            except Exception as exc:
                self._publish_ack(command_id, "FAILED", f"Goal send error: {exc}", edge_id=edge_id)
                return

            if not goal_handle.accepted:
                self._publish_ack(command_id, "REJECTED", "Nav2 rejected goal", edge_id=edge_id)
                return

            self.active_goal_handle = goal_handle
            self._publish_ack(command_id, "ACCEPTED", "Nav2 goal accepted", edge_id=edge_id)
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, cid=command_id, ct=cmd_type, eid=edge_id: self._on_goal_result(
                    fut, cid, ct, eid
                )
            )

        def _on_goal_result(self, future, command_id: str, cmd_type: str, edge_id: str | None):
            self.active_goal_handle = None
            if self.estop_active:
                self._publish_ack(command_id, "ESTOPPED", "Goal interrupted by E-STOP", edge_id=edge_id)
                return
            try:
                res = future.result()
                # action_msgs/GoalStatus: 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
                status_code = int(res.status)
            except Exception as exc:
                self._publish_ack(command_id, "FAILED", f"Goal result error: {exc}", edge_id=edge_id)
                return

            if status_code == 4:
                if cmd_type == "NAVIGATE_AND_INSPECT":
                    clearance_m, state, detail = self._measure_current_clearance()
                    self._publish_ack(
                        command_id,
                        "SUCCEEDED",
                        f"Arrived at goal; {detail}",
                        clearance_m=clearance_m,
                        edge_state=state,
                        edge_id=edge_id,
                    )
                else:
                    self._publish_ack(command_id, "SUCCEEDED", "Arrived at Nav2 goal", edge_id=edge_id)
            elif status_code == 5:
                self._publish_ack(command_id, "CANCELED", "Nav2 goal canceled", edge_id=edge_id)
            else:
                self._publish_ack(
                    command_id,
                    "FAILED",
                    f"Nav2 goal ended with status code {status_code}",
                    edge_id=edge_id,
                )

        def _process_control_events(self):
            if self.estop_burst_remaining > 0:
                self._publish_zero_twist()
                self.estop_burst_remaining -= 1

            while self.pending_mqtt_events:
                kind, data = self.pending_mqtt_events.pop(0)
                if kind == "estop":
                    self._handle_estop(data)
                elif kind == "command":
                    self._handle_command(data)

        def _lookup_robot_tf(self):
            candidates = []
            for frame in (
                base_frame,
                "base_link",
                "base_footprint",
                "base",
                self.last_scan_frame,
            ):
                if frame and frame not in candidates:
                    candidates.append(frame)

            last_exc = None
            for frame in candidates:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        map_frame,
                        frame,
                        Time(),
                        timeout=Duration(seconds=0.1),
                    )
                    if self.active_base_frame != frame:
                        self.active_base_frame = frame
                        self.get_logger().info(
                            f"Using TF chain {map_frame} -> {frame} for robot pose"
                        )
                    return tf, None
                except TransformException as exc:
                    last_exc = exc

            return None, last_exc

        def _warn_pose_throttled(self, message: str):
            now_mono = time.monotonic()
            if (now_mono - self.last_pose_warn_mono) >= 5.0:
                self.last_pose_warn_mono = now_mono
                self.get_logger().warning(message)

        def _publish_pose(self):
            tf, err = self._lookup_robot_tf()
            if tf is None:
                self.tf_available = False
                self._warn_pose_throttled(
                    f"Pose TF unavailable ({map_frame} -> {base_frame}): {err}"
                )
                return

            stamp = tf.header.stamp
            if stamp.sec == 0 and stamp.nanosec == 0:
                tf_age = 0.0
            else:
                now_ns = self.get_clock().now().nanoseconds
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                tf_age = max(0.0, (now_ns - stamp_ns) / 1e9)

            if tf_age > max_tf_age:
                scan_age = (
                    time.monotonic() - self.last_scan_mono
                    if self.last_scan_mono > 0.0
                    else float("inf")
                )
                # Under AMCL, map->odom stamp may pause while robot is stationary
                # even though LiDAR /scan is actively streaming.
                if scan_age <= max_tf_age:
                    if not self.logged_stationary_tf:
                        self.logged_stationary_tf = True
                        self.get_logger().info(
                            f"Stationary TF detected (raw_tf_age={tf_age:.2f}s, "
                            f"live /scan age={scan_age:.2f}s); continuing pose updates"
                        )
                    tf_age = max(0.0, scan_age)
                else:
                    self.tf_available = False
                    self._warn_pose_throttled(
                        f"Pose TF stale: tf_age={tf_age:.2f}s (> {max_tf_age}s) "
                        f"and no fresh /scan"
                    )
                    return
            else:
                self.logged_stationary_tf = False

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
            self.last_scan_mono = time.monotonic()
            self.last_scan_msg = msg
            scan_frame = msg.header.frame_id.lstrip("/") or base_frame
            self.last_scan_frame = scan_frame

            if not self.mqtt_connected:
                return

            now_mono = self.last_scan_mono
            if (
                self.last_obstacle_publish_mono > 0.0
                and (now_mono - self.last_obstacle_publish_mono)
                < obstacle_interval
            ):
                return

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
