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
  - firescout/robot/<ROBOT_ID>/command    (NAVIGATE_TO_POSE / NAVIGATE_AND_INSPECT / NAVIGATE_WAYPOINTS / SET_INITIAL_POSE / GLOBAL_LOCALIZATION / INSPECT_HERE / CANCEL)
  - firescout/robot/<ROBOT_ID>/teleop     (real-time WASD / velocity teleop -> TwistStamped /cmd_vel_smoothed)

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
import threading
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


COLLISION_ACTION_NAMES = {
    0: "CLEAR",
    1: "STOP",
    2: "SLOWDOWN",
    3: "APPROACH",
    4: "LIMIT",
}


def build_collision_payload(
    robot_id: str,
    action_type: int,
    polygon_name: str,
    mode: str,
    collision_monitor_active: bool,
    timestamp: str | None = None,
) -> dict:
    code = int(action_type)
    action = COLLISION_ACTION_NAMES.get(code, f"UNKNOWN_{code}")
    return {
        "robot_id": robot_id,
        "blocked": code == 1,
        "active": code != 0,
        "action": action,
        "action_type": code,
        "polygon_name": str(polygon_name or ""),
        "mode": mode,
        "collision_monitor_active": bool(collision_monitor_active),
        "timestamp": timestamp or utc_now_iso(),
    }


def build_heartbeat_payload(
    robot_id: str,
    tf_available: bool,
    collision_blocked: bool = False,
    collision_action: str = "CLEAR",
    collision_polygon: str = "",
    collision_monitor_active: bool = False,
    timestamp: str | None = None,
) -> dict:
    return {
        "robot_id": robot_id,
        "state": "ONLINE",
        "tf_status": "available" if tf_available else "unavailable",
        "collision_blocked": bool(collision_blocked),
        "collision_action": str(collision_action or "CLEAR"),
        "collision_polygon": str(collision_polygon or ""),
        "collision_monitor_active": bool(collision_monitor_active),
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
    waypoint_index: int | None = None,
    waypoint_total: int | None = None,
    missed_waypoints: list[int] | None = None,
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
    if waypoint_index is not None:
        payload["waypoint_index"] = int(waypoint_index)
    if waypoint_total is not None:
        payload["waypoint_total"] = int(waypoint_total)
    if missed_waypoints is not None:
        payload["missed_waypoints"] = [int(i) for i in missed_waypoints]
    return payload


TELEOP_KEY_DIRECTIONS = {
    "W": (1.0, 0.0),
    "FORWARD": (1.0, 0.0),
    "FWD": (1.0, 0.0),
    "UP": (1.0, 0.0),
    "S": (-1.0, 0.0),
    "BACKWARD": (-1.0, 0.0),
    "BACK": (-1.0, 0.0),
    "REVERSE": (-1.0, 0.0),
    "REV": (-1.0, 0.0),
    "DOWN": (-1.0, 0.0),
    "A": (0.0, 1.0),
    "LEFT": (0.0, 1.0),
    "TURN_LEFT": (0.0, 1.0),
    "D": (0.0, -1.0),
    "RIGHT": (0.0, -1.0),
    "TURN_RIGHT": (0.0, -1.0),
    "WA": (1.0, 1.0),
    "AW": (1.0, 1.0),
    "WD": (1.0, -1.0),
    "DW": (1.0, -1.0),
    "SA": (-1.0, 1.0),
    "AS": (-1.0, 1.0),
    "SD": (-1.0, -1.0),
    "DS": (-1.0, -1.0),
    "STOP": (0.0, 0.0),
    "SPACE": (0.0, 0.0),
    "IDLE": (0.0, 0.0),
    "NONE": (0.0, 0.0),
    "": (0.0, 0.0),
}


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def parse_teleop_payload(
    data: dict,
    expected_robot_id: str,
    default_linear: float = 0.20,
    default_angular: float = 1.25,
    max_linear: float = 0.25,
    max_angular: float = 1.50,
    default_timeout_s: float = 0.45,
) -> tuple[float, float, float] | None:
    """
    Parse an MQTT teleop command into (linear_x, angular_z, ttl_seconds).

    Returns None when the message is for another robot_id or cannot be parsed.
    Supports both direct velocities ({"linear": 0.2, "angular": 0.0}) and
    WASD key/action commands ({"action": "W"}, {"key": "a"}, {"keys": ["w", "d"]}).
    """
    if not isinstance(data, dict):
        return None

    msg_robot_id = data.get("robot_id")
    if msg_robot_id is not None and str(msg_robot_id) != expected_robot_id:
        return None

    ttl_s = default_timeout_s
    raw_ttl_ms = data.get("ttl_ms", data.get("timeout_ms"))
    if raw_ttl_ms is not None:
        try:
            ttl_ms = float(raw_ttl_ms)
            if math.isfinite(ttl_ms):
                ttl_s = _clamp(ttl_ms / 1000.0, 0.15, 0.80)
        except (TypeError, ValueError):
            pass

    if data.get("stop") is True:
        return 0.0, 0.0, ttl_s

    has_numeric = any(
        k in data for k in ("linear", "linear_x", "vx", "angular", "angular_z", "wz")
    )
    if has_numeric:
        raw_lin = data.get(
            "linear", data.get("linear_x", data.get("vx", 0.0))
        )
        raw_ang = data.get(
            "angular", data.get("angular_z", data.get("wz", 0.0))
        )
        try:
            lin = float(raw_lin)
            ang = float(raw_ang)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(lin) and math.isfinite(ang)):
            return 0.0, 0.0, ttl_s
        return (
            _clamp(lin, -max_linear, max_linear),
            _clamp(ang, -max_angular, max_angular),
            ttl_s,
        )

    speed_scale = 1.0
    raw_scale = data.get("speed_scale", data.get("speed"))
    if raw_scale is not None:
        try:
            parsed_scale = float(raw_scale)
            if math.isfinite(parsed_scale):
                speed_scale = _clamp(parsed_scale, 0.0, 1.0)
        except (TypeError, ValueError):
            pass

    tokens: list[str] = []
    if "keys" in data and isinstance(data["keys"], list):
        tokens = [str(item).strip().upper() for item in data["keys"]]
    else:
        raw_action = data.get(
            "action", data.get("key", data.get("direction"))
        )
        if raw_action is None:
            return None
        action_str = str(raw_action).strip().upper()
        if action_str in TELEOP_KEY_DIRECTIONS:
            tokens = [action_str]
        else:
            normalized = action_str.replace("+", " ").replace(",", " ")
            tokens = [tok for tok in normalized.split() if tok]

    if not tokens:
        return 0.0, 0.0, ttl_s

    lin_dir = 0.0
    ang_dir = 0.0
    seen_tokens: set[str] = set()
    for tok in tokens:
        if tok in seen_tokens:
            continue
        seen_tokens.add(tok)
        vec = TELEOP_KEY_DIRECTIONS.get(tok)
        if vec is None:
            return None
        lin_dir += vec[0]
        ang_dir += vec[1]

    lin_dir = _clamp(lin_dir, -1.0, 1.0)
    ang_dir = _clamp(ang_dir, -1.0, 1.0)
    lin = _clamp(lin_dir * default_linear * speed_scale, -max_linear, max_linear)
    ang = _clamp(ang_dir * default_angular * speed_scale, -max_angular, max_angular)
    return lin, ang, ttl_s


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
    from geometry_msgs.msg import (
        PoseStamped,
        PoseWithCovarianceStamped,
        Twist,
        TwistStamped,
    )
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformException, TransformListener

    try:
        from nav2_msgs.action import NavigateToPose
    except ImportError:
        NavigateToPose = None
    try:
        from nav2_msgs.action import FollowWaypoints
    except ImportError:
        FollowWaypoints = None
    try:
        from nav2_msgs.msg import CollisionMonitorState
    except ImportError:
        CollisionMonitorState = None

    mqtt_host = os.getenv("MQTT_HOST", "10.81.124.4")
    mqtt_port = int(os.getenv("MQTT_PORT", "1883"))
    mqtt_user = os.environ["MQTT_USER"]
    mqtt_password = os.environ["MQTT_PASSWORD"]

    robot_id = os.getenv("ROBOT_ID", "robot01")
    map_frame = os.getenv("MAP_FRAME", "map")
    base_frame = os.getenv("BASE_FRAME", "base_link")
    ros_map_topic = os.getenv("ROS_MAP_TOPIC", "/map")
    ros_scan_topic = os.getenv("ROS_SCAN_TOPIC", "/scan")

    pose_interval = float(os.getenv("POSE_PUBLISH_INTERVAL", "0.2"))
    heartbeat_interval = float(os.getenv("HEARTBEAT_INTERVAL", "2.0"))
    map_interval = float(os.getenv("MAP_PUBLISH_INTERVAL", "3.0"))
    obstacle_interval = float(os.getenv("OBSTACLE_PUBLISH_INTERVAL", "0.3"))
    max_obstacle_points = int(os.getenv("MAX_OBSTACLE_POINTS", "180"))
    max_tf_age = float(os.getenv("MAX_TF_AGE_SECONDS", "2.0"))
    teleop_linear_speed = float(os.getenv("TELEOP_LINEAR_SPEED", "0.20"))
    teleop_angular_speed = float(os.getenv("TELEOP_ANGULAR_SPEED", "1.25"))
    teleop_max_linear = float(os.getenv("TELEOP_MAX_LINEAR", "0.25"))
    teleop_max_angular = float(os.getenv("TELEOP_MAX_ANGULAR", "1.50"))
    teleop_timeout_s = float(os.getenv("TELEOP_TIMEOUT_SECONDS", "0.45"))
    teleop_use_collision_monitor = os.getenv(
        "TELEOP_USE_COLLISION_MONITOR", "false"
    ).strip().lower() in ("1", "true", "yes", "on")

    topic_base = f"firescout/robot/{robot_id}"
    topic_status = f"{topic_base}/status"
    topic_heartbeat = f"{topic_base}/heartbeat"
    topic_pose = f"{topic_base}/pose"
    topic_map = f"{topic_base}/map"
    topic_obstacles = f"{topic_base}/obstacles"
    topic_estop = f"{topic_base}/estop"
    topic_command = f"{topic_base}/command"
    topic_teleop = f"{topic_base}/teleop"
    topic_command_ack = f"{topic_base}/command_ack"
    topic_collision = f"{topic_base}/collision"
    cmd_vel_topic = os.getenv("ROS_CMD_VEL_TOPIC", "/cmd_vel")
    teleop_cmd_vel_topic = os.getenv("ROS_TELEOP_CMD_VEL_TOPIC", "/cmd_vel")
    teleop_safe_cmd_vel_topic = os.getenv(
        "ROS_TELEOP_SAFE_CMD_VEL_TOPIC", "/cmd_vel_smoothed"
    )
    collision_state_topic = os.getenv(
        "ROS_COLLISION_STATE_TOPIC", "/collision_monitor_state"
    )
    estop_ros_topic = os.getenv("ROS_ESTOP_TOPIC", "/firescout/estop")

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
            self.active_waypoint_last_idx = None
            self.teleop_active = False
            self.teleop_linear = 0.0
            self.teleop_angular = 0.0
            self.teleop_deadline_mono = 0.0
            self.teleop_stop_burst_remaining = 0
            self.collision_action_type = 0
            self.collision_polygon_name = ""
            self.last_collision_msg_mono = 0.0
            self.last_collision_pub_mono = 0.0
            self.logged_teleop_route = None
            self.mqtt_event_lock = threading.Lock()
            self.pending_mqtt_events = []
            self.pending_teleop_event = None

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
            self.teleop_cmd_vel_pub = self.create_publisher(
                TwistStamped, teleop_cmd_vel_topic, 10
            )
            self.teleop_safe_cmd_vel_pub = self.create_publisher(
                TwistStamped, teleop_safe_cmd_vel_topic, 10
            )
            self.collision_state_sub = (
                self.create_subscription(
                    CollisionMonitorState,
                    collision_state_topic,
                    self._on_collision_state,
                    10,
                )
                if CollisionMonitorState is not None
                else None
            )
            estop_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.estop_pub = self.create_publisher(Bool, estop_ros_topic, estop_qos)
            self.estop_pub.publish(Bool(data=False))
            self.nav_client = (
                ActionClient(self, NavigateToPose, "navigate_to_pose")
                if NavigateToPose is not None
                else None
            )
            self.waypoint_client = (
                ActionClient(self, FollowWaypoints, "follow_waypoints")
                if FollowWaypoints is not None
                else None
            )
            self.initial_pose_pub = self.create_publisher(
                PoseWithCovarianceStamped, "/initialpose", 10
            )
            self.global_loc_client = self.create_client(
                Empty, "/reinitialize_global_localization"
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
                0.05, self._process_control_events
            )

            self.get_logger().info(
                f"Unified FIRE SCOUT bridge started for {robot_id} -> "
                f"mqtt://{mqtt_host}:{mqtt_port}/{topic_base}/+ "
                f"(TF {map_frame}->{base_frame}, map={ros_map_topic}, "
                f"scan={ros_scan_topic}, teleop_direct={teleop_cmd_vel_topic}, "
                f"teleop_use_cm={teleop_use_collision_monitor}, "
                f"teleop_safe={teleop_safe_cmd_vel_topic}, "
                f"collision={collision_state_topic}, "
                f"pose_dt={pose_interval}s, obs_dt={obstacle_interval}s)"
            )

        def _on_mqtt_connect(self, client, userdata, flags, rc, properties=None):
            failed = rc.is_failure if hasattr(rc, "is_failure") else (rc != 0)
            if failed:
                self.get_logger().error(f"MQTT connect rejected: {rc}")
                return

            self.mqtt_connected = True
            client.subscribe(topic_estop, qos=1)
            client.subscribe(topic_command, qos=1)
            client.subscribe(topic_teleop, qos=0)
            online_payload = json.dumps(
                build_status_payload(robot_id, "ONLINE", utc_now_iso()),
                separators=(",", ":"),
            )
            client.publish(topic_status, online_payload, qos=1, retain=True)
            if self.latest_map_msg is not None:
                self.has_unsent_map = True
            self.get_logger().info(
                "MQTT connected, ONLINE status published, subscribed to estop, command & teleop"
            )

        def _on_mqtt_disconnect(self, client, userdata, *args):
            self.mqtt_connected = False

        def _on_mqtt_message(self, client, userdata, msg):
            kind = msg.topic.rsplit("/", 1)[-1]
            if kind not in ("estop", "command", "teleop"):
                return
            try:
                raw_text = msg.payload.decode("utf-8").strip()
                if kind == "teleop":
                    try:
                        data = json.loads(raw_text)
                    except ValueError:
                        data = {"action": raw_text}
                    if isinstance(data, str):
                        data = {"action": data}
                    if isinstance(data, dict):
                        with self.mqtt_event_lock:
                            self.pending_teleop_event = (time.monotonic(), data)
                    return

                data = json.loads(raw_text)
                if isinstance(data, dict):
                    with self.mqtt_event_lock:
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
            waypoint_index: int | None = None,
            waypoint_total: int | None = None,
            missed_waypoints: list[int] | None = None,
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
                waypoint_index=waypoint_index,
                waypoint_total=waypoint_total,
                missed_waypoints=missed_waypoints,
            )
            self.client.publish(
                topic_command_ack,
                json.dumps(payload, separators=(",", ":")),
                qos=1,
            )

        def _is_collision_monitor_active(self) -> bool:
            return self.teleop_safe_cmd_vel_pub.get_subscription_count() > 0

        def _current_motion_mode(self) -> str:
            if self.estop_active:
                return "estop"
            if self.teleop_active:
                return "teleop"
            if self.active_goal_handle is not None:
                return "nav2"
            return "idle"

        def _publish_collision_event(self, action_type: int, polygon_name: str):
            if not self.mqtt_connected:
                return
            payload = build_collision_payload(
                robot_id=robot_id,
                action_type=action_type,
                polygon_name=polygon_name,
                mode=self._current_motion_mode(),
                collision_monitor_active=self._is_collision_monitor_active(),
            )
            self.client.publish(
                topic_collision,
                json.dumps(payload, separators=(",", ":")),
                qos=1,
            )
            self.last_collision_pub_mono = time.monotonic()

        def _on_collision_state(self, msg):
            now_mono = time.monotonic()
            self.last_collision_msg_mono = now_mono
            action_type = int(msg.action_type)
            polygon_name = str(msg.polygon_name or "")
            changed = (
                action_type != self.collision_action_type
                or polygon_name != self.collision_polygon_name
            )
            self.collision_action_type = action_type
            self.collision_polygon_name = polygon_name

            if changed:
                action_name = COLLISION_ACTION_NAMES.get(
                    action_type, f"UNKNOWN_{action_type}"
                )
                if action_type == 1:
                    self.get_logger().warning(
                        f"CollisionMonitor STOP triggered by '{polygon_name}' "
                        f"(mode={self._current_motion_mode()})"
                    )
                elif action_type == 0:
                    self.get_logger().info("CollisionMonitor cleared (CLEAR)")
                else:
                    self.get_logger().info(
                        f"CollisionMonitor {action_name} by '{polygon_name}' "
                        f"(mode={self._current_motion_mode()})"
                    )
                self._publish_collision_event(action_type, polygon_name)
            elif (
                action_type != 0
                and (now_mono - self.last_collision_pub_mono) >= 0.5
            ):
                self._publish_collision_event(action_type, polygon_name)

        def _publish_teleop_twist(self, linear_x: float, angular_z: float):
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.active_base_frame or base_frame
            msg.twist.linear.x = float(linear_x)
            msg.twist.angular.z = float(angular_z)
            if teleop_use_collision_monitor and self._is_collision_monitor_active():
                if self.logged_teleop_route != "safe":
                    self.logged_teleop_route = "safe"
                    self.get_logger().info(
                        f"Teleop routing via CollisionMonitor ({teleop_safe_cmd_vel_topic})"
                    )
                self.teleop_safe_cmd_vel_pub.publish(msg)
            else:
                if self.logged_teleop_route != "direct":
                    self.logged_teleop_route = "direct"
                    reason = (
                        "TELEOP_USE_COLLISION_MONITOR=false"
                        if not teleop_use_collision_monitor
                        else "CollisionMonitor inactive"
                    )
                    self.get_logger().info(
                        f"{reason}; teleop direct ({teleop_cmd_vel_topic})"
                    )
                self.teleop_cmd_vel_pub.publish(msg)

        def _stop_teleop(self, send_burst: bool = True):
            was_active = self.teleop_active
            self.teleop_active = False
            self.teleop_linear = 0.0
            self.teleop_angular = 0.0
            self.teleop_deadline_mono = 0.0
            if send_burst:
                self._publish_zero_twist()
                self.teleop_stop_burst_remaining = 3 if was_active else max(
                    self.teleop_stop_burst_remaining, 2
                )
            else:
                self.teleop_stop_burst_remaining = 0

        def _publish_zero_twist(self):
            self.cmd_vel_pub.publish(Twist())
            zero_stamped = TwistStamped()
            zero_stamped.header.stamp = self.get_clock().now().to_msg()
            zero_stamped.header.frame_id = self.active_base_frame or base_frame
            if teleop_use_collision_monitor:
                self.teleop_safe_cmd_vel_pub.publish(zero_stamped)
            self.teleop_cmd_vel_pub.publish(zero_stamped)

        def _handle_teleop(self, received_mono: float, data: dict):
            parsed = parse_teleop_payload(
                data=data,
                expected_robot_id=robot_id,
                default_linear=teleop_linear_speed,
                default_angular=teleop_angular_speed,
                max_linear=teleop_max_linear,
                max_angular=teleop_max_angular,
                default_timeout_s=teleop_timeout_s,
            )
            if parsed is None:
                return

            lin, ang, ttl_s = parsed
            if self.estop_active:
                self._stop_teleop(send_burst=False)
                self._publish_zero_twist()
                return

            if abs(lin) < 1e-4 and abs(ang) < 1e-4:
                self._stop_teleop(send_burst=True)
                return

            if self.active_goal_handle is not None:
                self.get_logger().info(
                    "Manual teleop received; canceling active Nav2 goal"
                )
                self._cancel_active_goal()

            self.teleop_active = True
            self.teleop_linear = lin
            self.teleop_angular = ang
            self.teleop_deadline_mono = received_mono + ttl_s
            self.teleop_stop_burst_remaining = 0
            self._publish_teleop_twist(lin, ang)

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
                self.estop_pub.publish(Bool(data=False))
                self.get_logger().info(f"E-STOP cleared: {reason}")
                self._publish_ack(command_id, "CLEARED", f"E-STOP cleared: {reason}")
                return

            self.estop_active = True
            self.estop_burst_remaining = 10
            self._stop_teleop(send_burst=False)
            self.estop_pub.publish(Bool(data=True))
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
                self._stop_teleop(send_burst=True)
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

            if cmd_type == "SET_INITIAL_POSE":
                raw_pose = data.get("pose") or data.get("target_pose") or data
                try:
                    ix = float(raw_pose["x"])
                    iy = float(raw_pose["y"])
                    iyaw = float(raw_pose.get("yaw", 0.0))
                    cov_xy = float(data.get("cov_xy", 0.25))
                    cov_yaw = float(data.get("cov_yaw", 0.068538919))
                    if not all(
                        math.isfinite(v) for v in (ix, iy, iyaw, cov_xy, cov_yaw)
                    ):
                        raise ValueError("Non-finite initial pose value")
                except (KeyError, TypeError, ValueError):
                    self._publish_ack(
                        command_id,
                        "REJECTED",
                        "Invalid initial pose (expected pose: {x, y, yaw})",
                    )
                    return

                init_msg = PoseWithCovarianceStamped()
                init_msg.header.frame_id = map_frame
                init_msg.header.stamp = self.get_clock().now().to_msg()
                init_msg.pose.pose.position.x = ix
                init_msg.pose.pose.position.y = iy
                init_msg.pose.pose.orientation.z = math.sin(iyaw / 2.0)
                init_msg.pose.pose.orientation.w = math.cos(iyaw / 2.0)
                cov = [0.0] * 36
                cov[0] = max(0.01, cov_xy)
                cov[7] = max(0.01, cov_xy)
                cov[35] = max(0.01, cov_yaw)
                init_msg.pose.covariance = cov
                self.initial_pose_pub.publish(init_msg)
                self.get_logger().info(
                    f"Published /initialpose from Dashboard ({command_id}): "
                    f"x={ix:.2f}, y={iy:.2f}, yaw={iyaw:.2f}"
                )
                self._publish_ack(
                    command_id,
                    "SUCCEEDED",
                    f"Initial pose set to ({ix:.2f}, {iy:.2f}, yaw={iyaw:.2f})",
                )
                return

            if cmd_type == "GLOBAL_LOCALIZATION":
                if not self.global_loc_client.wait_for_service(timeout_sec=1.0):
                    self._publish_ack(
                        command_id,
                        "FAILED",
                        "AMCL /reinitialize_global_localization service unavailable",
                    )
                    return
                fut = self.global_loc_client.call_async(Empty.Request())
                fut.add_done_callback(
                    lambda f, cid=command_id: self._on_global_loc_result(f, cid)
                )
                self._publish_ack(
                    command_id,
                    "ACCEPTED",
                    "Triggered AMCL global localization",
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

            if cmd_type in ("NAVIGATE_WAYPOINTS", "FOLLOW_WAYPOINTS"):
                if (
                    self.waypoint_client is None
                    or not self.waypoint_client.wait_for_server(timeout_sec=1.0)
                ):
                    self._publish_ack(
                        command_id,
                        "FAILED",
                        "Nav2 follow_waypoints action server is unavailable",
                        edge_id=edge_id,
                    )
                    return

                raw_wps = data.get("waypoints")
                if raw_wps is None:
                    raw_wps = data.get("poses")
                if not isinstance(raw_wps, list) or len(raw_wps) == 0:
                    self._publish_ack(
                        command_id,
                        "REJECTED",
                        "Invalid waypoints (expected non-empty list of {x, y, yaw})",
                        edge_id=edge_id,
                    )
                    return

                try:
                    loops = int(data.get("number_of_loops", data.get("loops", 0)))
                    if loops < 0:
                        raise ValueError("number_of_loops must be >= 0")
                    stamp = self.get_clock().now().to_msg()
                    poses = []
                    for wp in raw_wps:
                        wx = float(wp["x"])
                        wy = float(wp["y"])
                        wyaw = float(wp.get("yaw", 0.0))
                        if not all(math.isfinite(v) for v in (wx, wy, wyaw)):
                            raise ValueError("Non-finite waypoint coordinate")
                        p = PoseStamped()
                        p.header.frame_id = map_frame
                        p.header.stamp = stamp
                        p.pose.position.x = wx
                        p.pose.position.y = wy
                        p.pose.orientation.z = math.sin(wyaw / 2.0)
                        p.pose.orientation.w = math.cos(wyaw / 2.0)
                        poses.append(p)
                except (KeyError, TypeError, ValueError) as exc:
                    self._publish_ack(
                        command_id,
                        "REJECTED",
                        f"Invalid waypoints payload: {exc}",
                        edge_id=edge_id,
                    )
                    return

                goal_msg = FollowWaypoints.Goal()
                goal_msg.poses = poses
                if hasattr(goal_msg, "number_of_loops"):
                    goal_msg.number_of_loops = loops

                self._stop_teleop(send_burst=False)
                self._cancel_active_goal()
                self.active_command_id = command_id
                self.active_command_edge_id = edge_id
                self.active_waypoint_last_idx = None

                total_wps = len(poses)
                self.get_logger().info(
                    f"Sending Nav2 FollowWaypoints {command_id}: "
                    f"{total_wps} waypoints (loops={loops})"
                )
                send_future = self.waypoint_client.send_goal_async(
                    goal_msg,
                    feedback_callback=lambda fb, cid=command_id, tot=total_wps, eid=edge_id: self._on_waypoint_feedback(
                        fb, cid, tot, eid
                    ),
                )
                send_future.add_done_callback(
                    lambda fut, cid=command_id, tot=total_wps, eid=edge_id: self._on_waypoint_goal_response(
                        fut, cid, tot, eid
                    )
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

            self._stop_teleop(send_burst=False)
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
                err_msg = getattr(getattr(res, "result", None), "error_msg", "") or ""
                detail = (
                    f"Nav2 goal failed (status={status_code}): {err_msg}"
                    if err_msg
                    else f"Nav2 goal ended with status code {status_code}"
                )
                self.get_logger().warning(f"{command_id}: {detail}")
                self._publish_ack(
                    command_id,
                    "FAILED",
                    detail,
                    edge_id=edge_id,
                )

        def _on_global_loc_result(self, future, command_id: str):
            try:
                future.result()
                self.get_logger().info(
                    f"AMCL global localization completed ({command_id})"
                )
                self._publish_ack(
                    command_id,
                    "SUCCEEDED",
                    "AMCL particles dispersed across map; drive slightly to converge",
                )
            except Exception as exc:
                self._publish_ack(
                    command_id,
                    "FAILED",
                    f"AMCL global localization error: {exc}",
                )

        def _on_waypoint_feedback(
            self, feedback_msg, command_id: str, total_wps: int, edge_id: str | None
        ):
            if self.active_command_id != command_id:
                return
            idx = int(feedback_msg.feedback.current_waypoint)
            if idx != self.active_waypoint_last_idx:
                self.active_waypoint_last_idx = idx
                self._publish_ack(
                    command_id,
                    "IN_PROGRESS",
                    f"Navigating to waypoint {idx + 1}/{total_wps}",
                    edge_id=edge_id,
                    waypoint_index=idx,
                    waypoint_total=total_wps,
                )

        def _on_waypoint_goal_response(
            self, future, command_id: str, total_wps: int, edge_id: str | None
        ):
            try:
                goal_handle = future.result()
            except Exception as exc:
                self._publish_ack(
                    command_id,
                    "FAILED",
                    f"Waypoint goal send error: {exc}",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                )
                return

            if not goal_handle.accepted:
                self._publish_ack(
                    command_id,
                    "REJECTED",
                    "Nav2 rejected FollowWaypoints goal",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                )
                return

            self.active_goal_handle = goal_handle
            self._publish_ack(
                command_id,
                "ACCEPTED",
                f"Nav2 FollowWaypoints accepted ({total_wps} waypoints)",
                edge_id=edge_id,
                waypoint_index=0,
                waypoint_total=total_wps,
            )
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, cid=command_id, tot=total_wps, eid=edge_id: self._on_waypoint_goal_result(
                    fut, cid, tot, eid
                )
            )

        def _on_waypoint_goal_result(
            self, future, command_id: str, total_wps: int, edge_id: str | None
        ):
            self.active_goal_handle = None
            self.active_waypoint_last_idx = None
            if self.estop_active:
                self._publish_ack(
                    command_id,
                    "ESTOPPED",
                    "Waypoints interrupted by E-STOP",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                )
                return
            try:
                res = future.result()
                status_code = int(res.status)
                raw_missed = getattr(res.result, "missed_waypoints", []) or []
                missed_indices = [
                    int(w.waypoint_index) if hasattr(w, "waypoint_index") else int(w)
                    for w in raw_missed
                ]
            except Exception as exc:
                self._publish_ack(
                    command_id,
                    "FAILED",
                    f"Waypoint result error: {exc}",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                )
                return

            if status_code == 4:
                detail = (
                    f"Completed all {total_wps} waypoints"
                    if not missed_indices
                    else f"Finished {total_wps} waypoints (missed indices: {missed_indices})"
                )
                self._publish_ack(
                    command_id,
                    "SUCCEEDED",
                    detail,
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                    missed_waypoints=missed_indices,
                )
            elif status_code == 5:
                self._publish_ack(
                    command_id,
                    "CANCELED",
                    "Nav2 FollowWaypoints canceled",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                    missed_waypoints=missed_indices,
                )
            else:
                self._publish_ack(
                    command_id,
                    "FAILED",
                    f"Nav2 FollowWaypoints ended with status code {status_code}",
                    edge_id=edge_id,
                    waypoint_total=total_wps,
                    missed_waypoints=missed_indices,
                )

        def _process_control_events(self):
            with self.mqtt_event_lock:
                events = self.pending_mqtt_events
                self.pending_mqtt_events = []
                teleop_event = self.pending_teleop_event
                self.pending_teleop_event = None

            for kind, data in events:
                if kind == "estop":
                    self._handle_estop(data)
                elif kind == "command":
                    self._handle_command(data)

            if self.estop_burst_remaining > 0:
                self._publish_zero_twist()
                self.estop_burst_remaining -= 1

            handled_teleop_now = False
            if teleop_event is not None:
                self._handle_teleop(teleop_event[0], teleop_event[1])
                handled_teleop_now = True

            if self.estop_active:
                self.teleop_active = False
                self.teleop_stop_burst_remaining = 0
                return

            now = time.monotonic()
            if self.teleop_active:
                if not self.mqtt_connected or now >= self.teleop_deadline_mono:
                    self._stop_teleop(send_burst=True)
                elif not handled_teleop_now:
                    self._publish_teleop_twist(
                        self.teleop_linear, self.teleop_angular
                    )
            elif not handled_teleop_now and self.teleop_stop_burst_remaining > 0:
                self._publish_teleop_twist(0.0, 0.0)
                self.teleop_stop_burst_remaining -= 1

        def _lookup_robot_tf(self):
            candidates = []
            for frame in (
                self.active_base_frame,
                base_frame,
                "base_link",
                "base_footprint",
                "base",
                "laser",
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
                        timeout=Duration(seconds=0.0),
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
            if self.mqtt_connected:
                self.client.publish(
                    topic_pose,
                    json.dumps(payload, separators=(",", ":")),
                    qos=0,
                )

        def _publish_heartbeat(self):
            cm_active = self._is_collision_monitor_active()
            if not cm_active and self.collision_action_type != 0:
                self.collision_action_type = 0
                self.collision_polygon_name = ""
            action_name = COLLISION_ACTION_NAMES.get(
                self.collision_action_type,
                f"UNKNOWN_{self.collision_action_type}",
            )
            payload = build_heartbeat_payload(
                robot_id=robot_id,
                tf_available=self.tf_available,
                collision_blocked=(self.collision_action_type == 1),
                collision_action=action_name,
                collision_polygon=self.collision_polygon_name,
                collision_monitor_active=cm_active,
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
                    timeout=Duration(seconds=0.0),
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
                result = self.client.publish(topic_map, encoded, qos=1, retain=True)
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
                self._stop_teleop(send_burst=False)
                self._publish_zero_twist()
            except Exception:
                pass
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
