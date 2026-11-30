
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
OpenArmX V10 - MoveIt + Closed-loop MoveIt Servo CSV Player

PURPOSE
-------
1. Load original 1_robot.csv.
2. Read TCP pose from world -> openarmx_left_hand_tcp.
3. Wait for TF callbacks before lookup.
4. Plan each CSV waypoint using MoveIt Cartesian planning.
5. Execute MoveIt trajectory sequentially when --execute is enabled.
6. Correct TCP pose using MoveIt Servo after MoveIt execution.
7. Verify every waypoint.

TARGET TOLERANCE
----------------
Position: <= 5 mm
Orientation: <= 3 degrees

DEFAULT
-------
DRY RUN. No physical motion.
"""

import os
import csv
import math
import time
import argparse
import traceback
import signal
import json

from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.action import ActionClient

import tf2_ros

from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from moveit_msgs.msg import ServoStatus, Constraints, JointConstraint, RobotState
from std_srvs.srv import Trigger, SetBool
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from moveit_msgs.srv import ServoCommandType


# V10 config coordinates -> generated URDF coordinates: q_urdf = reflect*q_config + offset.
JOINT_LIMIT_COORDINATE_TRANSFORMS = {
    "openarmx_left_joint1": (1.0, -2.094396),
    "openarmx_left_joint2": (-1.0, -math.pi / 2.0),
}
SERVO_STATUS_LABELS = {
    -1: "INVALID", 0: "NO_WARNING",
    1: "DECELERATE_FOR_APPROACHING_SINGULARITY",
    2: "HALT_FOR_SINGULARITY",
    3: "DECELERATE_FOR_LEAVING_SINGULARITY",
    4: "DECELERATE_FOR_COLLISION",
    5: "HALT_FOR_COLLISION", 6: "JOINT_BOUND",
}
SERVO_HALT_STATUS_CODES = {-1, 2, 5, 6}

DEFAULT_PLAYER_CONFIG = {
    "joint_limit_margin": 0.1,
    "limit_replan_attempts": 25,
    "cartesian_position_tolerance_m": 0.005,
    "cartesian_orientation_tolerance_rad": 0.05235987755982989,
    "cartesian_max_step": 0.0025,
    "cartesian_min_fraction": 0.999,
    "ik_candidate_joints": ["openarmx_left_joint2", "openarmx_left_joint4"],
    "ik_candidate_offsets_rad": [-0.6, -0.3, 0.0, 0.3, 0.6],
    "ik_constraint_tolerance_rad": 0.35,
    "servo_rate": 100,
    "servo_linear_gain": 0.8,
    "servo_angular_gain": 0.8,
    "max_linear_speed": 0.015,
    "max_angular_speed": 0.08,
    "joint_limits": {
        "openarmx_left_joint1": [
            -1.25,
            3
        ],
        "openarmx_left_joint2": [
            -1.7,
            1.7
        ],
        "openarmx_left_joint3": [
            -1.57,
            1.57
        ],
        "openarmx_left_joint4": [
            0,
            1.8
        ],
        "openarmx_left_joint5": [
            -1.5,
            1.5
        ],
        "openarmx_left_joint6": [
            -0.75,
            0.75
        ],
        "openarmx_left_joint7": [
            -1.4,
            1.4
        ]
    }
}

class JointLimitMarginError(RuntimeError):
    """Raised when a planned trajectory violates the configured joint safety margin."""


class StopRequested(RuntimeError):
    """Raised after a controlled stop request from the GUI or keyboard."""


# ============================================================
# Math utilities
# ============================================================

def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def quaternion_normalize(q):
    norm = math.sqrt(sum(v * v for v in q))

    if norm < 1e-12:
        raise ValueError("Invalid quaternion")

    return tuple(v / norm for v in q)


def quaternion_conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b

    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz
    )


def quaternion_error(target, actual):
    target = quaternion_normalize(target)
    actual = quaternion_normalize(actual)

    error = quaternion_multiply(
        target,
        quaternion_conjugate(actual)
    )

    if error[3] < 0.0:
        error = tuple(-v for v in error)

    return error


def quaternion_to_rotation_vector(q):
    q = quaternion_normalize(q)

    x, y, z, w = q
    w = clamp(w, -1.0, 1.0)

    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))

    if s < 1e-8:
        return (2.0 * x, 2.0 * y, 2.0 * z)

    return (
        angle * x / s,
        angle * y / s,
        angle * z / s
    )


def rotate_vector_inverse(q, vector):
    """Rotate a world-frame vector into the command frame."""
    q = quaternion_normalize(q)

    vector_q = (
        vector[0],
        vector[1],
        vector[2],
        0.0
    )

    result = quaternion_multiply(
        quaternion_multiply(
            quaternion_conjugate(q),
            vector_q
        ),
        q
    )

    return result[:3]


def pose_errors(target, actual):
    dx = target[0] - actual[0]
    dy = target[1] - actual[1]
    dz = target[2] - actual[2]

    position_error = math.sqrt(
        dx * dx + dy * dy + dz * dz
    )

    q_error = quaternion_error(
        target[3:7],
        actual[3:7]
    )

    rotation_vector = quaternion_to_rotation_vector(
        q_error
    )

    orientation_error = math.sqrt(
        sum(v * v for v in rotation_vector)
    )

    return (
        position_error,
        orientation_error,
        (dx, dy, dz),
        rotation_vector
    )


# ============================================================
# Main ROS node
# ============================================================

class OpenArmXCSVCircle(Node):

    def __init__(self, execute=False):

        super().__init__("openarmx_csv_servo_player")

        # Robot configuration
        self.base_frame = "world"
        self.tcp_link = "openarmx_left_hand_tcp"
        # Match servo_left.launch.py robot_link_command_frame.
        self.command_frame = "openarmx_left_link0"
        self.group_name = "left_arm"

        self.joint_names = [
            f"openarmx_left_joint{i}"
            for i in range(1, 8)
        ]

        self.csv_path = os.path.expanduser(
            os.environ.get(
                "OPENARMX_CSV",
                "~/Work/openarmx_painting_ros2/src/openarmx_circle/"
                "final.csv"
            )
        )

        self.execute_enabled = execute
        self.stop_requested = False

        # Structured telemetry for the control-station status page.
        self.telemetry_topic = "/openarmx/csv_servo_player/telemetry"
        self.telemetry_stage = "INITIALIZING"
        self.telemetry_group_id = None
        self.telemetry_waypoint_index = 0
        self.telemetry_csv_index = 0
        self.telemetry_csv_line = 0
        self.telemetry_total = 0
        self.telemetry_completed = 0
        self.telemetry_target_pose = None
        self.telemetry_actual_pose = None
        self.telemetry_joint_target = {}
        self.telemetry_linear_correction = (0.0, 0.0, 0.0)
        self.telemetry_angular_correction = (0.0, 0.0, 0.0)
        self.telemetry_publish_period = 0.10
        self.last_telemetry_publish = 0.0

        # TF
        self.tf_wait_timeout = 15.0
        self.tf_poll_period = 0.02

        self.tf_buffer = tf2_ros.Buffer(
            cache_time=Duration(seconds=10.0)
        )

        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )

        # Motion and safety settings are loaded from the adjacent JSON file.
        self.config_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "openarmx_csv_servo_player_config.json"
        )
        self.player_config = self._load_player_config()
        self._apply_player_config(self.player_config)

        # Cartesian planning and redundant-joint posture search are configured in JSON.
        self.max_csv_jump = 0.50

        # Servo timing and acceleration limits remain internal controller safeguards.
        self.max_correction_time = 15.0
        self.max_linear_acceleration = 0.12
        self.max_angular_acceleration = 0.8
        self.servo_log_period = 0.25
        self.command_tf_cache_period = 0.5

        # Feedback freshness
        self.max_feedback_age = 0.5

        # Cartesian route search geometry is intentionally not exposed as a GUI setting.
        self.limit_detour_distances = (0.04, 0.08, 0.12)
        self.last_trajectory_joint_range = {}
        # DRY RUN must advance a virtual robot state between CSV waypoints.
        self.virtual_joint_positions = None
        self.virtual_tcp_pose = None

        # ROS state
        self.joint_state = None
        self.joint_state_received_at = None

        self.servo_status = None
        self.servo_status_message = ""
        self.servo_status_received_at = None

        # RViz trajectory visualization (world frame)
        self.target_path = []
        self.actual_path = []
        self.last_actual_publish = 0.0
        self.last_servo_log = 0.0
        self.command_frame_orientation = None
        self.command_frame_orientation_time = 0.0
        self.last_servo_linear = (0.0, 0.0, 0.0)
        self.last_servo_angular = (0.0, 0.0, 0.0)
        self.last_servo_command_time = None
        self.visualization_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Subscribers
        self.joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            20
        )

        self.servo_status_sub = self.create_subscription(
            ServoStatus,
            "/servo_node/status",
            self.servo_status_callback,
            20
        )

        self.telemetry_pub = self.create_publisher(
            String,
            self.telemetry_topic,
            10
        )

        # Servo publisher
        self.servo_pub = self.create_publisher(
            TwistStamped,
            "/servo_node/delta_twist_cmds",
            10
        )

        # RViz: green target path and red measured TCP path
        self.target_path_pub = self.create_publisher(
            MarkerArray,
            "/openarmx/target_path_markers",
            self.visualization_qos
        )
        self.actual_path_pub = self.create_publisher(
            MarkerArray,
            "/openarmx/actual_path_markers",
            self.visualization_qos
        )

        # Services
        self.cartesian_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path"
        )

        self.ik_client = self.create_client(
            GetPositionIK,
            "/compute_ik"
        )

        self.pause_servo_client = self.create_client(
            SetBool,
            "/servo_node/pause_servo"
        )

        # MoveIt Servo starts with CommandType::UNSET in ROS 2 Jazzy.
        # This player publishes TwistStamped, so select TWIST before playback.
        self.servo_command_type_client = self.create_client(
            ServoCommandType,
            "/servo_node/switch_command_type"
        )

        self.config_reload_service = self.create_service(
            Trigger,
            "/openarmx/csv_servo_player/reload_config",
            self.reload_player_config_callback
        )

        # Action
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory"
        )

        self.get_logger().info(
            "OpenArmX CSV Servo Player initialized"
        )

        self.get_logger().info(
            f"Execution enabled: {self.execute_enabled}"
        )
        self.publish_telemetry(stage="CONFIG_LOADED", force=True)

    @staticmethod
    def _validate_player_config(config):
        required = set(DEFAULT_PLAYER_CONFIG)
        if not isinstance(config, dict) or set(config) != required:
            present = set(config) if isinstance(config, dict) else set()
            raise ValueError(
                f"Invalid config keys. Missing={sorted(required - present)}, "
                f"extra={sorted(present - required)}"
            )
        normalized = dict(config)
        for key in (
            "cartesian_position_tolerance_m", "cartesian_orientation_tolerance_rad", "servo_rate",
            "max_linear_speed", "max_angular_speed"
        ):
            value = float(config[key])
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{key} must be a finite number > 0")
            normalized[key] = value
        for key in (
            "joint_limit_margin", "servo_linear_gain", "servo_angular_gain"
        ):
            value = float(config[key])
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{key} must be a finite number >= 0")
            normalized[key] = value
        attempts = int(config["limit_replan_attempts"])
        if attempts < 1 or attempts > 500:
            raise ValueError("limit_replan_attempts must be between 1 and 500")
        normalized["limit_replan_attempts"] = attempts

        normalized["cartesian_max_step"] = float(config["cartesian_max_step"])
        if not math.isfinite(normalized["cartesian_max_step"]) or normalized["cartesian_max_step"] <= 0.0:
            raise ValueError("cartesian_max_step must be finite and > 0")
        normalized["cartesian_min_fraction"] = float(config["cartesian_min_fraction"])
        if not 0.0 < normalized["cartesian_min_fraction"] <= 1.0:
            raise ValueError("cartesian_min_fraction must be in (0, 1]")
        candidate_joints = config["ik_candidate_joints"]
        expected_joint_names = set(DEFAULT_PLAYER_CONFIG["joint_limits"])
        if (not isinstance(candidate_joints, list) or not candidate_joints
                or len(candidate_joints) != len(set(candidate_joints))
                or any(name not in expected_joint_names for name in candidate_joints)):
            raise ValueError("ik_candidate_joints must be a non-empty unique list of left-arm joints")
        normalized["ik_candidate_joints"] = list(candidate_joints)
        offsets = [float(value) for value in config["ik_candidate_offsets_rad"]]
        if not offsets or any(not math.isfinite(value) for value in offsets):
            raise ValueError("ik_candidate_offsets_rad must contain finite values")
        normalized["ik_candidate_offsets_rad"] = offsets
        constraint_tolerance = float(config["ik_constraint_tolerance_rad"])
        if not math.isfinite(constraint_tolerance) or constraint_tolerance <= 0.0:
            raise ValueError("ik_constraint_tolerance_rad must be finite and > 0")
        normalized["ik_constraint_tolerance_rad"] = constraint_tolerance

        limits = config["joint_limits"]
        expected_names = set(DEFAULT_PLAYER_CONFIG["joint_limits"])
        if not isinstance(limits, dict) or set(limits) != expected_names:
            raise ValueError("joint_limits must contain exactly left arm joints 1 through 7")
        margin = normalized["joint_limit_margin"]
        normalized_limits = {}
        for name in DEFAULT_PLAYER_CONFIG["joint_limits"]:
            bounds = limits[name]
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
                raise ValueError(f"{name} must have [lower, upper] bounds")
            low, high = float(bounds[0]), float(bounds[1])
            if not math.isfinite(low) or not math.isfinite(high) or low >= high:
                raise ValueError(f"{name} has invalid bounds [{low}, {high}]")
            if 2.0 * margin >= high - low:
                raise ValueError(f"joint_limit_margin is too large for {name}")
            normalized_limits[name] = [low, high]
        normalized["joint_limits"] = normalized_limits
        return normalized

    def _load_player_config(self):
        if not os.path.isfile(self.config_path):
            raise FileNotFoundError(
                f"Required player configuration file not found: {self.config_path}"
            )
        with open(self.config_path, "r", encoding="utf-8") as stream:
            return self._validate_player_config(json.load(stream))

    def _apply_player_config(self, config):
        validated = self._validate_player_config(config)
        self.player_config = validated
        self.joint_limit_margin = validated["joint_limit_margin"]
        self.limit_replan_attempts = validated["limit_replan_attempts"]
        self.position_tolerance = validated["cartesian_position_tolerance_m"]
        self.orientation_tolerance = validated["cartesian_orientation_tolerance_rad"]
        self.cartesian_max_step = validated["cartesian_max_step"]
        self.cartesian_min_fraction = validated["cartesian_min_fraction"]
        self.ik_candidate_joints = validated["ik_candidate_joints"]
        self.ik_candidate_offsets_rad = validated["ik_candidate_offsets_rad"]
        self.ik_constraint_tolerance_rad = validated["ik_constraint_tolerance_rad"]
        self.servo_rate = validated["servo_rate"]
        self.servo_linear_gain = validated["servo_linear_gain"]
        self.servo_angular_gain = validated["servo_angular_gain"]
        self.max_linear_speed = validated["max_linear_speed"]
        self.max_angular_speed = validated["max_angular_speed"]
        self.joint_limits = {
            name: tuple(bounds) for name, bounds in validated["joint_limits"].items()
        }

    def reload_player_config_callback(self, request, response):
        active_stages = {
            "PLANNING", "MOVEIT_EXECUTION", "SERVO_CORRECTION",
            "TARGET_REACHED", "WAYPOINT_COMPLETE",
            "DRY_RUN_WAYPOINT_PLANNED", "PLAYBACK_PROGRESS"
        }
        if self.telemetry_stage in active_stages:
            response.success = False
            response.message = "Stop playback before reloading motion or joint-limit settings."
            return response
        try:
            candidate = self._load_player_config()
            self._apply_player_config(candidate)
            self.publish_telemetry(stage="CONFIG_RELOADED", force=True)
            response.success = True
            response.message = f"Configuration loaded: {self.config_path}"
            self.get_logger().info(response.message)
        except Exception as exc:
            response.success = False
            response.message = f"Configuration reload failed: {exc}"
            self.get_logger().error(response.message)
        return response

    @staticmethod
    def joint_position_to_config(joint_name, urdf_position):
        """Convert MoveIt/URDF joint coordinates back to V10 config coordinates."""
        reflect, offset = JOINT_LIMIT_COORDINATE_TRANSFORMS.get(
            joint_name, (1.0, 0.0)
        )
        return (float(urdf_position) - offset) / reflect

    def effective_joint_bounds(self, joint_name):
        low, high = self.joint_limits[joint_name]
        margin = self.joint_limit_margin
        # The margin applies to both physical endpoints, including a zero lower limit.
        safe_low = low + margin
        safe_high = high - margin
        return low, high, safe_low, safe_high

    # ========================================================
    # ROS callbacks
    # ========================================================

    def request_stop(self):
        """Request a controlled stop; active MoveIt goals are canceled by the main loop."""
        self.stop_requested = True

    def joint_state_callback(self, msg):
        self.joint_state = msg
        self.joint_state_received_at = time.monotonic()
        self.publish_telemetry()

    def servo_status_callback(self, msg):
        self.servo_status = int(msg.code)
        self.servo_status_message = str(msg.message)
        self.servo_status_received_at = time.monotonic()

    def check_servo_status(self, max_age=0.5):
        if self.servo_status is None or self.servo_status_received_at is None:
            raise RuntimeError("No MoveIt Servo status received")
        age = time.monotonic() - self.servo_status_received_at
        if age > max_age:
            raise RuntimeError(f"Stale MoveIt Servo status: {age:.3f}s")
        code = int(self.servo_status)
        label = SERVO_STATUS_LABELS.get(code, f"UNKNOWN({code})")
        if code not in SERVO_STATUS_LABELS:
            raise RuntimeError(
                f"Unknown MoveIt Servo status code {code}; refusing to continue"
            )
        if code in SERVO_HALT_STATUS_CODES:
            raise RuntimeError(
                f"MoveIt Servo entered halt/error state {label}: "
                f"{self.servo_status_message}"
            )
        return code

    def publish_telemetry(
        self, stage=None, actual_pose=None,
        linear_correction=None, angular_correction=None, force=False
    ):
        """Publish a compact JSON snapshot without blocking robot control."""
        now = time.monotonic()
        if not force and now - self.last_telemetry_publish < self.telemetry_publish_period:
            return
        if stage is not None:
            self.telemetry_stage = str(stage)
        if actual_pose is not None:
            self.telemetry_actual_pose = tuple(float(v) for v in actual_pose)
        if linear_correction is not None:
            self.telemetry_linear_correction = tuple(float(v) for v in linear_correction)
        if angular_correction is not None:
            self.telemetry_angular_correction = tuple(float(v) for v in angular_correction)

        joint_actual, joint_target, joint_error = {}, {}, {}
        if self.joint_state is not None:
            positions = dict(zip(self.joint_state.name, self.joint_state.position))
            for name in self.joint_names:
                if name in positions and math.isfinite(positions[name]):
                    actual = float(positions[name])
                    joint_actual[name] = actual
                    if name in self.telemetry_joint_target:
                        target = float(self.telemetry_joint_target[name])
                        joint_target[name] = target
                        joint_error[name] = target - actual

        position_error = orientation_error = None
        position_error_xyz = quaternion_component_error = None
        if self.telemetry_target_pose is not None and self.telemetry_actual_pose is not None:
            try:
                pe, oe, pvec, _ = pose_errors(
                    self.telemetry_target_pose, self.telemetry_actual_pose
                )
                position_error = float(pe)
                orientation_error = float(oe)
                position_error_xyz = [float(v) for v in pvec]
                target_q = tuple(self.telemetry_target_pose[3:7])
                actual_q = tuple(self.telemetry_actual_pose[3:7])
                if sum(a * b for a, b in zip(target_q, actual_q)) < 0.0:
                    actual_q = tuple(-v for v in actual_q)
                quaternion_component_error = [
                    float(target_q[i] - actual_q[i]) for i in range(4)
                ]
            except Exception:
                pass

        total = int(self.telemetry_total)
        completed = int(self.telemetry_completed)
        joint_limit_state = {}
        for name in self.joint_names:
            low, high, safe_low, safe_high = self.effective_joint_bounds(name)
            actual_urdf = joint_actual.get(name)
            target_urdf = joint_target.get(name)
            actual_config = (
                None if actual_urdf is None
                else self.joint_position_to_config(name, actual_urdf)
            )
            target_config = (
                None if target_urdf is None
                else self.joint_position_to_config(name, target_urdf)
            )
            planned_range = self.last_trajectory_joint_range.get(name, {})
            joint_limit_state[name] = {
                "coordinate_system": "v10_config",
                "config_lower_rad": low,
                "config_upper_rad": high,
                "safe_config_lower_rad": safe_low,
                "safe_config_upper_rad": safe_high,
                "actual_urdf_rad": actual_urdf,
                "actual_config_rad": actual_config,
                "target_urdf_rad": target_urdf,
                "target_config_rad": target_config,
                # Backward-compatible keys; these values are V10 config radians.
                "physical_lower_rad": low,
                "physical_upper_rad": high,
                "safe_lower_rad": safe_low,
                "safe_upper_rad": safe_high,
                "actual_rad": actual_config,
                "target_rad": target_config,
                "error_rad": (
                    None if actual_config is None or target_config is None
                    else target_config - actual_config
                ),
                "trajectory_min_rad": planned_range.get("min"),
                "trajectory_max_rad": planned_range.get("max"),
                "actual_within_safe_range": (
                    None if actual_config is None
                    else safe_low - 1e-9 <= actual_config <= safe_high + 1e-9
                ),
                "trajectory_min_config_rad": planned_range.get("min"),
                "trajectory_max_config_rad": planned_range.get("max")
            }

        payload = {
            "timestamp": time.time(),
            "config_path": self.config_path,
            "config": self.player_config,
            "joint_limit_state": joint_limit_state,
            "stage": self.telemetry_stage,
            "execute_enabled": bool(self.execute_enabled),
            "csv_path": self.csv_path,
            "group_id": self.telemetry_group_id,
            "waypoint_index": int(self.telemetry_waypoint_index),
            "csv_index": int(self.telemetry_csv_index),
            "csv_line": int(self.telemetry_csv_line),
            "completed": completed,
            "total": total,
            "progress": 100.0 * completed / total if total else 0.0,
            "target_pose": list(self.telemetry_target_pose) if self.telemetry_target_pose is not None else None,
            "actual_pose": list(self.telemetry_actual_pose) if self.telemetry_actual_pose is not None else None,
            "position_error_m": position_error,
            "position_error_xyz_m": position_error_xyz,
            "orientation_error_rad": orientation_error,
            "quaternion_component_error": quaternion_component_error,
            "joint_actual_rad": joint_actual,
            "joint_target_rad": joint_target,
            "joint_error_rad": joint_error,
            "linear_correction_mps": list(self.telemetry_linear_correction),
            "angular_correction_rps": list(self.telemetry_angular_correction),
            "servo_status": self.servo_status,
            "servo_status_message": self.servo_status_message,
            "servo_status_label": (
                SERVO_STATUS_LABELS.get(self.servo_status, "UNKNOWN")
                if self.servo_status is not None else None
            )
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"), allow_nan=False)
        self.telemetry_pub.publish(msg)
        self.last_telemetry_publish = now

    # ========================================================
    # ROS spinning
    # ========================================================

    def spin_wait(self, duration):
        end_time = time.monotonic() + duration

        while rclpy.ok() and time.monotonic() < end_time:
            rclpy.spin_once(
                self,
                timeout_sec=min(
                    0.02,
                    max(0.0, end_time - time.monotonic())
                )
            )
            self._sample_actual_pose_nonblocking()

    def wait_future(self, future, timeout, description, check_stop=True):
        start = time.monotonic()

        while rclpy.ok() and not future.done():
            if check_stop and self.stop_requested:
                raise StopRequested("Controlled stop requested")
            if time.monotonic() - start > timeout:
                raise RuntimeError(
                    f"Timeout waiting for {description}"
                )

            rclpy.spin_once(self, timeout_sec=0.02)
            self._sample_actual_pose_nonblocking()

        if not future.done():
            raise RuntimeError(
                f"ROS shutdown while waiting for {description}"
            )

        return future.result()

    # ========================================================
    # TF
    # ========================================================

    def wait_for_tf(self, timeout=None):
        if timeout is None:
            timeout = self.tf_wait_timeout

        self.get_logger().info(
            f"Waiting for TF: {self.base_frame} -> {self.tcp_link}"
        )

        start = time.monotonic()

        while rclpy.ok():
            try:
                if self.tf_buffer.can_transform(
                    self.base_frame,
                    self.tcp_link,
                    Time()
                ):
                    self.get_logger().info("TCP TF is available")
                    return True

            except Exception as exc:
                self.get_logger().debug(str(exc))

            if time.monotonic() - start > timeout:
                raise RuntimeError(
                    f"Timed out waiting for TF: "
                    f"{self.base_frame} -> {self.tcp_link}"
                )

            self.spin_wait(self.tf_poll_period)

        raise RuntimeError("ROS shutdown while waiting for TF")

    def get_tcp_pose(self, timeout=None):
        if timeout is None:
            timeout = self.tf_wait_timeout

        start = time.monotonic()

        while rclpy.ok():
            try:
                if self.tf_buffer.can_transform(
                    self.base_frame,
                    self.tcp_link,
                    Time()
                ):
                    transform = self.tf_buffer.lookup_transform(
                        self.base_frame,
                        self.tcp_link,
                        Time()
                    )

                    p = transform.transform.translation
                    q = transform.transform.rotation

                    pose = (
                        p.x, p.y, p.z,
                        q.x, q.y, q.z, q.w
                    )

                    if not all(math.isfinite(v) for v in pose):
                        raise RuntimeError("Invalid TCP transform")

                    return pose

            except Exception as exc:
                self.get_logger().debug(
                    f"Waiting for TCP TF: {exc}"
                )

            if time.monotonic() - start > timeout:
                raise RuntimeError(
                    f"TCP TF lookup timeout: "
                    f"{self.base_frame} -> {self.tcp_link}"
                )

            self.spin_wait(self.tf_poll_period)

        raise RuntimeError("ROS shutdown during TCP TF lookup")

    def get_command_frame_orientation(self):
        now = time.monotonic()
        if (
            self.command_frame_orientation is not None
            and now - self.command_frame_orientation_time
                < self.command_tf_cache_period
        ):
            return self.command_frame_orientation

        start = time.monotonic()

        while rclpy.ok():
            now = time.monotonic()
            try:
                if self.tf_buffer.can_transform(
                    self.base_frame,
                    self.command_frame,
                    Time()
                ):
                    transform = self.tf_buffer.lookup_transform(
                        self.base_frame,
                        self.command_frame,
                        Time()
                    )

                    q = transform.transform.rotation

                    self.command_frame_orientation = quaternion_normalize(
                        (q.x, q.y, q.z, q.w)
                    )
                    self.command_frame_orientation_time = time.monotonic()
                    return self.command_frame_orientation

            except Exception as exc:
                self.get_logger().debug(str(exc))

            if time.monotonic() - start > self.tf_wait_timeout:
                raise RuntimeError(
                    f"Command frame TF unavailable: "
                    f"{self.command_frame}"
                )

            self.spin_wait(self.tf_poll_period)

        raise RuntimeError(
            "ROS shutdown while waiting for command frame"
        )

    # ========================================================
    # Joint feedback
    # ========================================================

    def wait_for_joint_state(self, timeout=10.0):
        start = time.monotonic()

        while rclpy.ok():
            if self.joint_state is not None:
                if self.joint_state_received_at is not None:
                    age = (
                        time.monotonic()
                        - self.joint_state_received_at
                    )

                    if age <= self.max_feedback_age:
                        return self.check_joint_state()

            if time.monotonic() - start > timeout:
                raise RuntimeError(
                    "Timed out waiting for fresh joint states"
                )

            self.spin_wait(0.02)

        raise RuntimeError(
            "ROS shutdown while waiting for joint states"
        )

    def check_joint_state(self):
        if self.joint_state is None:
            raise RuntimeError("No joint states received")

        age = (
            time.monotonic()
            - self.joint_state_received_at
        )

        if age > self.max_feedback_age:
            raise RuntimeError(
                f"Stale joint states: {age:.3f}s"
            )

        positions = dict(
            zip(
                self.joint_state.name,
                self.joint_state.position
            )
        )

        missing = [
            name for name in self.joint_names
            if name not in positions
        ]

        if missing:
            raise RuntimeError(
                f"Missing joints: {missing}"
            )

        for name in self.joint_names:
            if not math.isfinite(positions[name]):
                raise RuntimeError(
                    f"Invalid joint position: {name}"
                )

        return positions

    # ========================================================
    # Trajectory diagnostics
    # ========================================================

    def validate_trajectory(self, robot_trajectory, start_positions=None):
        trajectory = robot_trajectory.joint_trajectory
        names = list(trajectory.joint_names)
        if len(names) != len(set(names)) or set(names) != set(self.joint_names):
            raise RuntimeError(
                "Unexpected trajectory joint names.\n"
                f"Expected joints: {self.joint_names}\n"
                f"Received joints: {names}"
            )
        if not trajectory.points:
            raise RuntimeError("Empty trajectory")

        name_to_index = {name: index for index, name in enumerate(names)}
        previous_time = -1.0
        joint_min = {name: float("inf") for name in self.joint_names}
        joint_max = {name: float("-inf") for name in self.joint_names}
        violations = []

        # MoveIt Cartesian trajectories commonly include the measured start state
        # as point 0. It is not a Cartesian path sample and may legitimately be
        # outside the configured safety margin while still inside physical limits.
        measured_start = (
            self.check_joint_state()
            if start_positions is None else dict(start_positions)
        )
        first_is_measured_start = all(
            abs(
                float(trajectory.points[0].positions[name_to_index[name]])
                - float(measured_start[name])
            ) <= 1e-4
            for name in self.joint_names
        )
        start_config = {
            name: self.joint_position_to_config(name, measured_start[name])
            for name in self.joint_names
        }
        escaped_to_safe_band = {}
        previous_config = dict(start_config)
        for name in self.joint_names:
            _, _, safe_low, safe_high = self.effective_joint_bounds(name)
            escaped_to_safe_band[name] = (
                safe_low - 1e-6 <= start_config[name] <= safe_high + 1e-6
            )

        for point_index, point in enumerate(trajectory.points):
            if len(point.positions) != len(names):
                raise RuntimeError(f"Invalid joint count at point {point_index}")
            seconds = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
            if seconds <= previous_time:
                raise RuntimeError("Trajectory time is not strictly increasing")
            previous_time = seconds
            for name in self.joint_names:
                urdf_position = float(point.positions[name_to_index[name]])
                if not math.isfinite(urdf_position):
                    raise RuntimeError(f"Invalid position: {name}, point={point_index}")
                config_position = self.joint_position_to_config(name, urdf_position)
                low, high, safe_low, safe_high = self.effective_joint_bounds(name)

                # Physical limits are never waived, including at the start state.
                if config_position < low - 1e-6 or config_position > high + 1e-6:
                    violations.append(
                        f"{name}: physical limit violation at point {point_index}: "
                        f"{config_position:.5f} not in [{low:.5f}, {high:.5f}]"
                    )
                    continue

                # Exempt point 0 only when it is the measured start state.
                # If the robot starts outside the margin but inside physical
                # limits, allow a monotonic escape toward the safe band. Once
                # inside, every subsequent Cartesian sample must stay inside.
                is_measured_start_point = point_index == 0 and first_is_measured_start
                if not is_measured_start_point:
                    if not escaped_to_safe_band[name]:
                        start_value = start_config[name]
                        previous_value = previous_config[name]
                        if start_value < safe_low:
                            if config_position < previous_value - 1e-6:
                                violations.append(
                                    f"{name}: Cartesian sample {point_index} moves "
                                    f"farther toward lower limit ({config_position:.5f})"
                                )
                            elif config_position >= safe_low - 1e-6:
                                escaped_to_safe_band[name] = True
                        elif start_value > safe_high:
                            if config_position > previous_value + 1e-6:
                                violations.append(
                                    f"{name}: Cartesian sample {point_index} moves "
                                    f"farther toward upper limit ({config_position:.5f})"
                                )
                            elif config_position <= safe_high + 1e-6:
                                escaped_to_safe_band[name] = True
                        else:
                            escaped_to_safe_band[name] = True

                    if escaped_to_safe_band[name] and (
                        config_position < safe_low - 1e-6
                        or config_position > safe_high + 1e-6
                    ):
                        violations.append(
                            f"{name}: Cartesian path sample {point_index}={config_position:.5f} "
                            f"outside safe range [{safe_low:.5f}, {safe_high:.5f}]"
                        )

                    previous_config[name] = config_position
                    joint_min[name] = min(joint_min[name], config_position)
                    joint_max[name] = max(joint_max[name], config_position)

        # A segment that starts outside the margin must actually enter the safe
        # band before it is accepted; merely moving monotonically is not enough.
        for name in self.joint_names:
            if not escaped_to_safe_band[name]:
                _, _, safe_low, safe_high = self.effective_joint_bounds(name)
                violations.append(
                    f"{name}: Cartesian segment never entered safe range "
                    f"[{safe_low:.5f}, {safe_high:.5f}]"
                )

        self.get_logger().info("========== TRAJECTORY JOINT DIAGNOSTICS ==========")
        for name in self.joint_names:
            low, high, safe_low, safe_high = self.effective_joint_bounds(name)
            minimum, maximum = joint_min[name], joint_max[name]
            violation = any(item.startswith(f"{name}:") for item in violations)
            status = "REJECTED" if violation else "PASS"
            if not math.isfinite(minimum) or not math.isfinite(maximum):
                range_text = "no Cartesian samples"
            else:
                range_text = f"min={minimum:.5f}, max={maximum:.5f}"
            self.get_logger().info(
                f"{name}: V10-config {range_text}, "
                f"limits=[{low:.5f}, {high:.5f}], safe=[{safe_low:.5f}, "
                f"{safe_high:.5f}], status={status}"
            )
        if violations:
            raise JointLimitMarginError(
                "Trajectory rejected by V10-config joint_limit_margin: "
                + " | ".join(violations)
            )
        self.get_logger().info(f"Trajectory points: {len(trajectory.points)}")
        self.get_logger().info(f"Trajectory duration: {previous_time:.3f} sec")
        self.last_trajectory_joint_range = {
            name: {"min": float(joint_min[name]), "max": float(joint_max[name])}
            for name in self.joint_names
        }
        self.get_logger().info("==================================================")

        # Diagnostic only. This method does NOT approve a trajectory for physical execution.

    # ========================================================
    # CSV
    # ========================================================

    def load_csv(self):
        if not os.path.isfile(self.csv_path):
            raise FileNotFoundError(
                f"CSV file not found: {self.csv_path}"
            )

        groups = OrderedDict()

        required = [
            "t", "x", "y", "z",
            "qx", "qy", "qz", "qw",
            "group_id"
        ]

        with open(
            self.csv_path,
            "r",
            newline=""
        ) as file:
            reader = csv.DictReader(file)

            if reader.fieldnames is None:
                raise RuntimeError("CSV header missing")

            missing = [
                key for key in required
                if key not in reader.fieldnames
            ]

            if missing:
                raise RuntimeError(
                    f"CSV missing columns: {missing}"
                )

            previous_position = None

            for line_number, row in enumerate(reader, start=2):
                try:
                    x = float(row["x"])
                    y = float(row["y"])
                    z = float(row["z"])

                    q = quaternion_normalize((
                        float(row["qx"]),
                        float(row["qy"]),
                        float(row["qz"]),
                        float(row["qw"])
                    ))

                    timestamp = float(row["t"])
                    group_id = str(row["group_id"]).strip()

                except Exception as exc:
                    raise RuntimeError(
                        f"CSV line {line_number}: {exc}"
                    )

                pose = (
                    x, y, z,
                    q[0], q[1], q[2], q[3]
                )

                if not math.isfinite(timestamp):
                    raise RuntimeError(
                        f"Invalid timestamp at line {line_number}"
                    )

                if not group_id:
                    raise RuntimeError(
                        f"Empty group_id at line {line_number}"
                    )

                if not all(math.isfinite(v) for v in pose):
                    raise RuntimeError(
                        f"Invalid pose at line {line_number}"
                    )

                if previous_position is not None:
                    distance = math.sqrt(
                        sum(
                            (pose[i] - previous_position[i]) ** 2
                            for i in range(3)
                        )
                    )

                    if distance > self.max_csv_jump:
                        raise RuntimeError(
                            f"CSV jump at line {line_number}: "
                            f"{distance:.3f}m"
                        )

                groups.setdefault(group_id, []).append({
                    "t": timestamp,
                    "pose": pose,
                    "line": line_number
                })

                previous_position = pose[:3]

        if not groups:
            raise RuntimeError("No CSV waypoints found")

        total = sum(len(points) for points in groups.values())

        self.get_logger().info(
            f"CSV loaded: {total} waypoints, "
            f"{len(groups)} groups"
        )

        return groups

    # ========================================================
    # Pose conversion
    # ========================================================

    def pose_to_msg(self, pose):
        msg = PoseStamped()

        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.pose.position.x = pose[0]
        msg.pose.position.y = pose[1]
        msg.pose.position.z = pose[2]

        msg.pose.orientation.x = pose[3]
        msg.pose.orientation.y = pose[4]
        msg.pose.orientation.z = pose[5]
        msg.pose.orientation.w = pose[6]

        return msg

    # ========================================================
    # RViz trajectory visualization
    # ========================================================

    def _make_path_marker(self, points, namespace, marker_id, color, width):
        marker = Marker()
        marker.header.frame_id = self.base_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0
        marker.points = points
        return marker

    def publish_target_path(self, groups):
        from geometry_msgs.msg import Point

        self.target_path = [
            waypoint["pose"]
            for waypoints in groups.values()
            for waypoint in waypoints
        ]
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        # Keep group boundaries separate: do not draw false connections
        # across intentional CSV group breaks.
        for marker_index, (group_id, waypoints) in enumerate(groups.items()):
            group_points = []
            for waypoint in waypoints:
                point = Point()
                point.x, point.y, point.z = waypoint["pose"][:3]
                group_points.append(point)
            if len(group_points) >= 2:
                markers.markers.append(
                    self._make_path_marker(
                        group_points, f"target_group_{group_id}", marker_index,
                        (0.05, 0.95, 0.15, 1.0), 0.003
                    )
                )

        points = []
        for pose in self.target_path:
            point = Point()
            point.x, point.y, point.z = pose[:3]
            points.append(point)

        # Small spheres make individual CSV targets visible in RViz.
        target_points = Marker()
        target_points.header.frame_id = self.base_frame
        target_points.header.stamp = self.get_clock().now().to_msg()
        target_points.ns = "target_waypoints"
        target_points.id = 1
        target_points.type = Marker.SPHERE_LIST
        target_points.action = Marker.ADD
        target_points.pose.orientation.w = 1.0
        target_points.scale.x = 0.006
        target_points.scale.y = 0.006
        target_points.scale.z = 0.006
        target_points.color.r = 0.1
        target_points.color.g = 1.0
        target_points.color.b = 0.2
        target_points.color.a = 0.8
        target_points.points = points
        markers.markers.append(target_points)
        self.target_path_pub.publish(markers)

        self.get_logger().info(
            f"RViz target path published: {len(self.target_path)} points "
            "(/openarmx/target_path_markers, green)"
        )

    def record_actual_pose(self, pose, force=False):
        now = time.monotonic()
        if self.actual_path:
            previous = self.actual_path[-1]
            distance = math.sqrt(sum((pose[i] - previous[i]) ** 2 for i in range(3)))
            if distance < 0.0005 and not force:
                return
        self.actual_path.append(tuple(pose))
        # Bound memory and RViz marker size on very long CSV recordings.
        if len(self.actual_path) > 30000:
            self.actual_path = self.actual_path[::2]
        if force or now - self.last_actual_publish >= 0.05:
            self.publish_actual_path()
            self.last_actual_publish = now

    def _sample_actual_pose_nonblocking(self):
        """Sample the latest TCP TF during blocking MoveIt/action waits."""
        if not hasattr(self, "actual_path_pub"):
            return
        now = time.monotonic()
        if now - self.last_actual_publish < 0.05:
            return
        try:
            if not self.tf_buffer.can_transform(
                self.base_frame, self.tcp_link, Time()
            ):
                return
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, self.tcp_link, Time()
            )
            p = transform.transform.translation
            q = transform.transform.rotation
            pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if all(math.isfinite(value) for value in pose):
                self.record_actual_pose(pose, force=False)
                self.publish_telemetry(actual_pose=pose)
        except Exception:
            # Visualization must never interrupt robot execution.
            return

    def publish_actual_path(self):
        from geometry_msgs.msg import Point

        markers = MarkerArray()
        points = []
        for pose in self.actual_path:
            point = Point()
            point.x, point.y, point.z = pose[:3]
            points.append(point)

        if len(points) >= 2:
            markers.markers.append(
                self._make_path_marker(
                    points, "actual_tcp_path", 0, (1.0, 0.08, 0.05, 1.0), 0.004
                )
            )
        if points:
            current = Marker()
            current.header.frame_id = self.base_frame
            current.header.stamp = self.get_clock().now().to_msg()
            current.ns = "actual_tcp_position"
            current.id = 1
            current.type = Marker.SPHERE
            current.action = Marker.ADD
            current.pose.position = points[-1]
            current.pose.orientation.w = 1.0
            current.scale.x = current.scale.y = current.scale.z = 0.012
            current.color.r = 1.0
            current.color.g = 0.05
            current.color.b = 0.02
            current.color.a = 1.0
            markers.markers.append(current)
        self.actual_path_pub.publish(markers)

    # ========================================================
    # Cartesian planning
    # ========================================================

    def _make_limit_detour_poses(self, start_pose, target_pose):
        """Generate deterministic Cartesian via-points around the direct segment."""
        # Midpoint orientation uses a normalized quaternion blend.
        q0 = tuple(start_pose[3:7])
        q1 = tuple(target_pose[3:7])
        if sum(a * b for a, b in zip(q0, q1)) < 0.0:
            q1 = tuple(-v for v in q1)
        q_mid = quaternion_normalize(
            tuple(0.5 * (a + b) for a, b in zip(q0, q1))
        )

        midpoint = tuple(
            0.5 * (start_pose[k] + target_pose[k])
            for k in range(3)
        )

        # Axial and face-diagonal offsets explore different Cartesian corridors.
        directions = [
            (1, 0, 0), (-1, 0, 0),
            (0, 1, 0), (0, -1, 0),
            (0, 0, 1), (0, 0, -1),
            (1, 1, 0), (1, -1, 0),
            (-1, 1, 0), (-1, -1, 0),
            (1, 0, 1), (1, 0, -1),
            (-1, 0, 1), (-1, 0, -1),
            (0, 1, 1), (0, 1, -1),
            (0, -1, 1), (0, -1, -1),
        ]

        candidates = []
        for distance in self.limit_detour_distances:
            for direction in directions:
                norm = math.sqrt(sum(v * v for v in direction))
                offset = tuple(distance * v / norm for v in direction)
                via = (
                    midpoint[0] + offset[0],
                    midpoint[1] + offset[1],
                    midpoint[2] + offset[2],
                    q_mid[0], q_mid[1], q_mid[2], q_mid[3]
                )
                candidates.append(via)

        return candidates

    def _make_ik_seed_candidates(self, start_positions):
        """Create combined redundant-joint seeds in V10-config coordinates.

        Vary all configured candidate joints together. Independent one-joint
        perturbations can miss a valid IK branch when multiple redundant joints
        must move simultaneously to satisfy their safe bands.
        """
        candidates = [("SEED-START", dict(start_positions))]
        candidate_values = {}

        for joint_name in self.ik_candidate_joints:
            current = self.joint_position_to_config(
                joint_name, start_positions[joint_name]
            )
            _, _, safe_low, safe_high = self.effective_joint_bounds(joint_name)
            values = []
            for delta in self.ik_candidate_offsets_rad:
                target = clamp(current + delta, safe_low, safe_high)
                if not any(abs(target - value) < 1e-4 for value in values):
                    values.append(target)
            if not values:
                raise RuntimeError(
                    f"No IK seed values generated for {joint_name}"
                )
            candidate_values[joint_name] = values

        # Deterministic Cartesian product without an additional dependency.
        combinations = [{}]
        for joint_name in self.ik_candidate_joints:
            expanded = []
            for partial in combinations:
                for value in candidate_values[joint_name]:
                    item = dict(partial)
                    item[joint_name] = value
                    expanded.append(item)
            combinations = expanded

        seen = set()
        for values in combinations:
            seed = dict(start_positions)
            labels = []
            for joint_name, target in values.items():
                reflect, offset = JOINT_LIMIT_COORDINATE_TRANSFORMS.get(
                    joint_name, (1.0, 0.0)
                )
                seed[joint_name] = reflect * target + offset
                labels.append(f"{joint_name}={target:.3f}")
            signature = tuple(
                round(float(seed[name]), 6) for name in self.joint_names
            )
            if signature in seen:
                continue
            seen.add(signature)
            candidates.append((
                "SEED-COMBINED-" + ",".join(labels), seed
            ))

        self.get_logger().info(
            "Generated combined IK seeds: "
            f"{len(candidates)} total "
            f"(including start; candidate joints={self.ik_candidate_joints})"
        )
        return candidates

    def _robot_state_from_joint_positions(self, positions):
        state = RobotState()
        state.is_diff = True
        state.joint_state.header.stamp = self.get_clock().now().to_msg()
        state.joint_state.name = list(self.joint_names)
        state.joint_state.position = [
            float(positions[name]) for name in self.joint_names
        ]
        return state

    def _joint_solution_is_safe(self, positions):
        for name in self.joint_names:
            if name not in positions or not math.isfinite(float(positions[name])):
                return False, f"{name}: missing/non-finite IK value"
            value = self.joint_position_to_config(name, positions[name])
            low, high, safe_low, safe_high = self.effective_joint_bounds(name)
            if value < low - 1e-6 or value > high + 1e-6:
                return False, f"{name}: physical limit violation ({value:.4f})"
            if value < safe_low - 1e-6 or value > safe_high + 1e-6:
                return False, f"{name}: outside safe band ({value:.4f})"
        return True, ""

    def _ik_solution_score(self, start_positions, solution):
        continuity = 0.0
        safety_penalty = 0.0
        for name in self.joint_names:
            start = self.joint_position_to_config(name, start_positions[name])
            value = self.joint_position_to_config(name, solution[name])
            _, _, low, high = self.effective_joint_bounds(name)
            span = max(1e-6, high - low)
            continuity += ((value - start) / span) ** 2
            margin = min(value - low, high - value) / span
            safety_penalty += 0.02 / max(0.01, margin)
        return continuity + safety_penalty

    def _compute_multiseed_ik_candidates(self, target_pose, start_positions):
        if not self.ik_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/compute_ik unavailable")

        seeds = self._make_ik_seed_candidates(start_positions)
        candidates = []
        errors = []
        for index, (label, seed_positions) in enumerate(seeds, start=1):
            if self.stop_requested:
                raise StopRequested("STOP requested during multi-seed IK")
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = self.group_name
            ik.ik_link_name = self.tcp_link
            ik.pose_stamped = self.pose_to_msg(target_pose)
            ik.robot_state = self._robot_state_from_joint_positions(seed_positions)
            ik.avoid_collisions = True
            ik.timeout.sec = 0
            ik.timeout.nanosec = 200000000
            try:
                response = self.wait_future(
                    self.ik_client.call_async(request),
                    5.0, f"GetPositionIK {label}"
                )
                if response is None or response.error_code.val != 1:
                    code = None if response is None else response.error_code.val
                    raise RuntimeError(f"MoveIt IK error code {code}")
                joint_state = response.solution.joint_state
                values = dict(zip(joint_state.name, joint_state.position))
                missing = [name for name in self.joint_names if name not in values]
                if missing:
                    raise RuntimeError(f"IK response missing joints: {missing}")
                solution = {name: float(values[name]) for name in self.joint_names}
                safe, reason = self._joint_solution_is_safe(solution)
                if not safe:
                    raise RuntimeError(reason)
                duplicate = any(
                    max(abs(
                        self.joint_position_to_config(name, solution[name])
                        - self.joint_position_to_config(name, item["positions"][name])
                    ) for name in self.joint_names) < 0.02
                    for item in candidates
                )
                if duplicate:
                    self.get_logger().debug(f"{label}: duplicate IK branch")
                    continue
                score = self._ik_solution_score(start_positions, solution)
                candidates.append({
                    "label": label, "positions": solution, "score": score
                })
                self.get_logger().info(
                    f"IK seed {index}/{len(seeds)} solved: {label}, score={score:.6f}"
                )
            except StopRequested:
                raise
            except Exception as exc:
                errors.append(f"{label}: {exc}")
                self.get_logger().warning(f"IK seed rejected: {label}: {exc}")

        candidates.sort(key=lambda item: item["score"])
        if not candidates:
            raise RuntimeError(
                f"NO SAFE MULTI-SEED IK SOLUTION ({len(seeds)} seeds). "
                + " | ".join(errors[-5:])
            )
        self.get_logger().info(
            f"Multi-seed IK found {len(candidates)} distinct safe solutions "
            f"from {len(seeds)} seeds"
        )
        return candidates

    def _constraints_for_ik_solution(self, start_positions, solution):
        """Bias Cartesian interpolation toward a selected IK endpoint branch."""
        constraints = Constraints()
        allowance = self.ik_constraint_tolerance_rad
        for name in self.joint_names:
            start = float(start_positions[name])
            target = float(solution[name])
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = target
            constraint.tolerance_below = max(allowance, target - start + allowance)
            constraint.tolerance_above = max(allowance, start - target + allowance)
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        return constraints

    def _trajectory_endpoint_matches_ik(self, trajectory, solution):
        jt = trajectory.joint_trajectory
        if not jt.points:
            return False, float("inf")
        indices = {name: i for i, name in enumerate(jt.joint_names)}
        endpoint = jt.points[-1].positions
        error = max(
            abs(float(endpoint[indices[name]]) - float(solution[name]))
            for name in self.joint_names
        )
        return error <= self.ik_constraint_tolerance_rad, error

    def _trajectory_candidate_score(self, robot_trajectory):
        """Lower is better: prioritize safety margin, then joint continuity."""
        trajectory = robot_trajectory.joint_trajectory
        indices = {name: i for i, name in enumerate(trajectory.joint_names)}
        ranges = {}
        for name in self.joint_names:
            values = [
                self.joint_position_to_config(name, point.positions[indices[name]])
                for point in trajectory.points
            ]
            _, _, safe_low, safe_high = self.effective_joint_bounds(name)
            span = max(1e-6, safe_high - safe_low)
            path_values = values[1:] if len(values) > 1 else values
            margin = min(
                min(value - safe_low, safe_high - value) / span
                for value in path_values
            )
            ranges[name] = (values, margin, span)
        continuity = sum(
            sum(((values[i] - values[i - 1]) / span) ** 2
                for i in range(1, len(values)))
            for values, _, span in ranges.values()
        )
        worst_margin = min(item[1] for item in ranges.values())
        return continuity + 4.0 * max(0.0, 0.20 - worst_margin)

    def plan_cartesian_segment(self, target_pose):
        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/compute_cartesian_path unavailable")
        if (
            not self.execute_enabled
            and self.virtual_joint_positions is not None
            and self.virtual_tcp_pose is not None
        ):
            start_pose = tuple(self.virtual_tcp_pose)
            start_positions = dict(self.virtual_joint_positions)
        else:
            start_pose = self.get_tcp_pose()
            start_positions = self.check_joint_state()

        ik_candidates = self._compute_multiseed_ik_candidates(
            target_pose, start_positions
        )

        detours = self._make_limit_detour_poses(start_pose, target_pose)
        routes = [("DIRECT", None)] + [
            (f"DETOUR-{i}", pose) for i, pose in enumerate(detours[:4])
        ]
        # All direct branches are attempted before any geometric detour.
        attempts = [
            (route_name, via_pose, candidate)
            for route_name, via_pose in routes
            for candidate in ik_candidates
        ][:self.limit_replan_attempts]

        best_trajectory = None
        best_score = float("inf")
        best_label = None
        errors = []
        for attempt, (route_name, via_pose, candidate) in enumerate(attempts, 1):
            label = f"{route_name}/{candidate['label']}"
            try:
                request = GetCartesianPath.Request()
                request.header.frame_id = self.base_frame
                request.header.stamp = self.get_clock().now().to_msg()
                request.start_state = self._robot_state_from_joint_positions(
                    start_positions
                )
                request.group_name = self.group_name
                request.link_name = self.tcp_link
                request.max_step = self.cartesian_max_step
                request.jump_threshold = 0.0
                request.avoid_collisions = True
                request.path_constraints = self._constraints_for_ik_solution(
                    start_positions, candidate["positions"]
                )
                poses = [target_pose] if via_pose is None else [via_pose, target_pose]
                request.waypoints = [
                    self.pose_to_msg(pose).pose for pose in poses
                ]

                self.get_logger().info(
                    f"Cartesian IK branch {attempt}/{len(attempts)}: {label}"
                )
                response = self.wait_future(
                    self.cartesian_client.call_async(request),
                    30.0, f"Cartesian branch {label}"
                )
                if response is None or response.error_code.val != 1:
                    code = None if response is None else response.error_code.val
                    raise RuntimeError(f"MoveIt Cartesian error code {code}")
                fraction = float(response.fraction)
                if fraction < self.cartesian_min_fraction:
                    raise RuntimeError(
                        f"Cartesian fraction {fraction:.4f} < "
                        f"{self.cartesian_min_fraction:.4f}"
                    )
                trajectory = response.solution
                matches, endpoint_error = self._trajectory_endpoint_matches_ik(
                    trajectory, candidate["positions"]
                )
                if not matches:
                    raise RuntimeError(
                        "Cartesian endpoint differs from selected IK branch: "
                        f"{endpoint_error:.4f} rad"
                    )
                self.validate_trajectory(trajectory, start_positions=start_positions)
                score = (
                    self._trajectory_candidate_score(trajectory)
                    + 0.1 * candidate["score"]
                )
                self.get_logger().info(
                    f"Candidate accepted: {label}, score={score:.6f}, "
                    f"endpoint_delta={endpoint_error:.4f} rad"
                )
                if score < best_score:
                    best_score = score
                    best_trajectory = trajectory
                    best_label = label
            except (JointLimitMarginError, RuntimeError) as exc:
                errors.append(f"{label}: {exc}")
                self.get_logger().warning(
                    f"Cartesian IK branch rejected: {label}: {exc}"
                )

        if best_trajectory is None:
            raise RuntimeError(
                "NO SAFE MULTI-SEED CARTESIAN IK PATH FOUND. "
                f"Tried {len(attempts)} branch candidates; no motion was started. "
                + " | ".join(errors[-5:])
            )

        self.validate_trajectory(best_trajectory, start_positions=start_positions)
        self.get_logger().info(
            f"SELECTED MULTI-SEED IK BRANCH: {best_label}, score={best_score:.6f}"
        )
        return best_trajectory

    # MoveIt execution
    # ========================================================

    def execute_moveit_trajectory(self, trajectory):
        if not self.execute_enabled:
            self.get_logger().warning("DRY RUN: MoveIt execution skipped")
            return

        # Pause Servo while MoveIt owns the trajectory controller.
        self.set_servo_paused(True)
        try:
            if not self.execute_client.wait_for_server(timeout_sec=10.0):
                raise RuntimeError("/execute_trajectory unavailable")
            if self.stop_requested:
                raise StopRequested("Stop requested before MoveIt trajectory submission")
    
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = trajectory
            future = self.execute_client.send_goal_async(goal)
            start = time.monotonic()
            goal_response_timed_out = False
            while rclpy.ok() and not future.done():
                if time.monotonic() - start > 10.0 and not goal_response_timed_out:
                    goal_response_timed_out = True
                    self.get_logger().error(
                        "Timed out waiting for ExecuteTrajectory goal response; "
                        "continuing to wait so an accepted goal can be canceled safely"
                    )
                rclpy.spin_once(self, timeout_sec=0.02)
                self._sample_actual_pose_nonblocking()
            if not future.done():
                raise RuntimeError("ROS shutdown while waiting for ExecuteTrajectory goal response")
    
            goal_handle = future.result()
            if goal_handle is None or not goal_handle.accepted:
                if self.stop_requested:
                    raise StopRequested("Stop requested before MoveIt accepted the trajectory")
                raise RuntimeError("MoveIt rejected trajectory")
    
            self.active_execute_goal = goal_handle
            result_future = goal_handle.get_result_async()
            result_start = time.monotonic()
            cancel_requested = False
            execution_timed_out = False
            try:
                while rclpy.ok() and not result_future.done():
                    should_cancel = (
                        self.stop_requested
                        or goal_response_timed_out
                        or (
                            not cancel_requested
                            and time.monotonic() - result_start > 120.0
                        )
                    )
                    if should_cancel and not cancel_requested:
                        execution_timed_out = (
                            goal_response_timed_out
                            or (
                                not self.stop_requested
                                and time.monotonic() - result_start > 120.0
                            )
                        )
                        if self.stop_requested:
                            reason = "STOP & HOLD"
                        elif goal_response_timed_out:
                            reason = "goal response timeout"
                        else:
                            reason = "execution timeout"
                        self.get_logger().error(
                            f"{reason}: requesting cancellation of active MoveIt trajectory"
                        )
                        cancel_future = goal_handle.cancel_goal_async()
                        cancel_start = time.monotonic()
                        while rclpy.ok() and not cancel_future.done():
                            if time.monotonic() - cancel_start > 5.0:
                                break
                            rclpy.spin_once(self, timeout_sec=0.02)
                            self._sample_actual_pose_nonblocking()
                        if cancel_future.done():
                            cancel_response = cancel_future.result()
                            if cancel_response and cancel_response.goals_canceling:
                                cancel_requested = True
                                self.get_logger().warning(
                                    "MoveIt acknowledged cancellation; waiting for terminal action result"
                                )
                            else:
                                self.get_logger().error("MoveIt did not acknowledge cancellation; retrying")
                        else:
                            self.get_logger().error("Cancellation response timed out; retrying")
                        if not cancel_requested:
                            self.spin_wait(0.2)
                            continue
    
                    # After cancellation acknowledgement, wait for terminal action result.
                    # Never advance or return while the controller may still be executing.
                    rclpy.spin_once(self, timeout_sec=0.02)
                    self._sample_actual_pose_nonblocking()
    
                if not result_future.done():
                    raise RuntimeError("ROS shutdown while waiting for MoveIt execution result")
                wrapped_result = result_future.result()
            finally:
                self.active_execute_goal = None
    
            if self.stop_requested:
                try:
                    stopped_pose = self.get_tcp_pose(timeout=2.0)
                    self.get_logger().warning(
                        "STOP & HOLD final TCP pose: "
                        f"x={stopped_pose[0]:.6f}, y={stopped_pose[1]:.6f}, "
                        f"z={stopped_pose[2]:.6f}"
                    )
                except Exception as exc:
                    self.get_logger().error(f"Could not read TCP pose after stop: {exc}")
                raise StopRequested(
                    "MoveIt cancellation reached a terminal action result; playback stopped"
                )
            if execution_timed_out:
                raise RuntimeError(
                    "MoveIt execution exceeded 120 seconds; cancellation reached a "
                    "terminal action result and playback was aborted"
                )
            if wrapped_result is None:
                raise RuntimeError("MoveIt returned no result")
            error_code = wrapped_result.result.error_code.val
            if error_code != 1:
                raise RuntimeError(f"MoveIt execution error: {error_code}")
            self.get_logger().info("MoveIt trajectory execution completed")
    
        finally:
            self.set_servo_paused(False)

    # ========================================================
    # Servo command frame conversion
    # ========================================================

    def publish_servo_velocity(
        self,
        linear_world,
        angular_world
    ):
        command_q = self.get_command_frame_orientation()

        linear_command = rotate_vector_inverse(
            command_q,
            linear_world
        )

        angular_command = rotate_vector_inverse(
            command_q,
            angular_world
        )

        msg = TwistStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame

        msg.twist.linear.x = linear_command[0]
        msg.twist.linear.y = linear_command[1]
        msg.twist.linear.z = linear_command[2]

        msg.twist.angular.x = angular_command[0]
        msg.twist.angular.y = angular_command[1]
        msg.twist.angular.z = angular_command[2]

        self.servo_pub.publish(msg)

    def publish_zero_velocity(self):
        for _ in range(5):
            self.publish_servo_velocity(
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 0.0)
            )

            self.spin_wait(0.02)

    # ========================================================
    # Trigger services
    # ========================================================

    def set_servo_command_type_twist(self):
        """Select TWIST mode before this node publishes any TwistStamped command."""
        service_name = "/servo_node/switch_command_type"
        self.get_logger().info(
            f"Waiting for MoveIt Servo command-type service: {service_name}"
        )
        if not self.servo_command_type_client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(
                f"MoveIt Servo command-type service unavailable: {service_name}. "
                "Start servo_left.launch.py before running the CSV player."
            )

        request = ServoCommandType.Request()
        request.command_type = ServoCommandType.Request.TWIST
        future = self.servo_command_type_client.call_async(request)
        response = self.wait_future(
            future, 5.0, f"{service_name} (TWIST)", check_stop=False
        )
        if response is None or not response.success:
            raise RuntimeError(
                "MoveIt Servo rejected TWIST command mode; "
                "CSV playback is aborted to prevent invalid commands."
            )

        self.get_logger().info(
            "MoveIt Servo command type successfully set to TWIST."
        )

    def set_servo_paused(self, paused, allow_stop=False):
        """Jazzy MoveIt Servo: SetBool true pauses; false resumes."""
        service_name = "/servo_node/pause_servo"
        if not self.pause_servo_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"Service unavailable: {service_name}")
        request = SetBool.Request()
        request.data = bool(paused)
        future = self.pause_servo_client.call_async(request)
        response = self.wait_future(
            future, 5.0, service_name, check_stop=not allow_stop
        )
        if response is None or not response.success:
            message = "no response" if response is None else response.message
            raise RuntimeError(f"{service_name} failed: {message}")
        state = "PAUSED" if paused else "RESUMED"
        self.get_logger().info(f"MoveIt Servo {state}: {response.message}")
        return response

    # ========================================================
    # Servo correction
    # ========================================================

    @staticmethod
    def _limit_vector(vector, maximum):
        magnitude = math.sqrt(sum(value * value for value in vector))
        if magnitude <= maximum or magnitude < 1e-12:
            return tuple(vector)
        scale = maximum / magnitude
        return tuple(value * scale for value in vector)

    @staticmethod
    def _slew_vector(target, previous, max_delta):
        delta = tuple(target[i] - previous[i] for i in range(3))
        delta = OpenArmXCSVCircle._limit_vector(delta, max_delta)
        return tuple(previous[i] + delta[i] for i in range(3))

    def servo_correct(self, target_pose):
        self.telemetry_target_pose = tuple(target_pose)
        self.publish_telemetry(stage="SERVO_CORRECTION", force=True)
        if not self.execute_enabled:
            self.get_logger().warning(
                "DRY RUN: Servo correction skipped"
            )
            return False

        self.check_joint_state()

        start_time = time.monotonic()
        period = 1.0 / self.servo_rate

        success = False

        try:
            servo_start_request_time = time.monotonic()
            self.set_servo_paused(False)
            status_deadline = time.monotonic() + 2.0
            while rclpy.ok():
                received_at = self.servo_status_received_at
                if (
                    received_at is not None
                    and received_at >= servo_start_request_time
                ):
                    self.check_servo_status()
                    break
                if time.monotonic() >= status_deadline:
                    raise RuntimeError(
                        "Timed out waiting for a fresh MoveIt Servo status after start"
                    )
                self.spin_wait(0.02)

            while rclpy.ok():
                if self.stop_requested:
                    raise StopRequested("STOP & HOLD requested during Servo correction")
                elapsed = time.monotonic() - start_time

                if elapsed > self.max_correction_time:
                    raise RuntimeError(
                        "Servo correction timeout"
                    )

                self.check_joint_state()
                self.check_servo_status()

                actual_pose = self.get_tcp_pose()

                (
                    position_error,
                    orientation_error,
                    position_vector,
                    rotation_vector
                ) = pose_errors(target_pose, actual_pose)

                self.record_actual_pose(actual_pose)

                now = time.monotonic()
                if now - self.last_servo_log >= self.servo_log_period:
                    self.get_logger().info(
                        "TCP error: "
                        f"{position_error * 1000:.2f} mm, "
                        f"{math.degrees(orientation_error):.2f} deg"
                    )
                    self.last_servo_log = now

                if (
                    position_error <= self.position_tolerance
                    and
                    orientation_error <= self.orientation_tolerance
                ):
                    success = True
                    self.publish_telemetry(
                        stage="TARGET_REACHED",
                        actual_pose=actual_pose,
                        linear_correction=(0.0, 0.0, 0.0),
                        angular_correction=(0.0, 0.0, 0.0),
                        force=True
                    )
                    break

                # Vector saturation preserves direction (unlike per-axis clipping).
                linear_raw = tuple(
                    self.servo_linear_gain * value
                    for value in position_vector
                )
                angular_raw = tuple(
                    self.servo_angular_gain * value
                    for value in rotation_vector
                )
                linear = self._limit_vector(
                    linear_raw, self.max_linear_speed
                )
                angular = self._limit_vector(
                    angular_raw, self.max_angular_speed
                )

                dt = period if self.last_servo_command_time is None else clamp(
                    now - self.last_servo_command_time, 0.001, 0.1
                )
                linear = self._slew_vector(
                    linear, self.last_servo_linear,
                    self.max_linear_acceleration * dt
                )
                angular = self._slew_vector(
                    angular, self.last_servo_angular,
                    self.max_angular_acceleration * dt
                )
                self.last_servo_linear = linear
                self.last_servo_angular = angular
                self.last_servo_command_time = now

                self.publish_servo_velocity(linear, angular)
                self.publish_telemetry(
                    actual_pose=actual_pose,
                    linear_correction=linear,
                    angular_correction=angular
                )

                self.spin_wait(period)

            return success

        finally:
            self.last_servo_linear = (0.0, 0.0, 0.0)
            self.last_servo_angular = (0.0, 0.0, 0.0)
            self.last_servo_command_time = None
            try:
                self.publish_zero_velocity()
            except Exception as exc:
                self.get_logger().error(
                    f"Zero velocity publish failed: {exc}"
                )

            try:
                self.set_servo_paused(True, allow_stop=True)
            except Exception as exc:
                self.get_logger().error(
                    f"Servo stop failed: {exc}"
                )

    # ========================================================
    # Waypoint processing
    # ========================================================

    def process_waypoint(
        self,
        waypoint,
        group_id,
        waypoint_index
    ):
        target = waypoint["pose"]
        self.telemetry_group_id = str(group_id)
        self.telemetry_waypoint_index = int(waypoint_index)
        self.telemetry_csv_index = self.telemetry_completed + 1
        self.telemetry_csv_line = int(waypoint["line"])
        self.telemetry_target_pose = tuple(target)
        self.telemetry_joint_target = {}
        self.publish_telemetry(stage="PLANNING", force=True)

        self.get_logger().info(
            "================================================"
        )

        self.get_logger().info(
            f"Group: {group_id}, "
            f"Waypoint: {waypoint_index}, "
            f"CSV line: {waypoint['line']}"
        )

        actual = self.get_tcp_pose()
        self.publish_telemetry(actual_pose=actual, force=True)

        pe, oe, _, _ = pose_errors(target, actual)

        self.get_logger().info(
            f"Before MoveIt: "
            f"{pe * 1000:.2f} mm, "
            f"{math.degrees(oe):.2f} deg"
        )

        trajectory = self.plan_cartesian_segment(target)
        joint_trajectory = trajectory.joint_trajectory
        if joint_trajectory.points:
            self.telemetry_joint_target = {
                name: float(value)
                for name, value in zip(
                    joint_trajectory.joint_names,
                    joint_trajectory.points[-1].positions
                )
            }
        self.publish_telemetry(stage="MOVEIT_EXECUTION", force=True)

        if not self.execute_enabled and joint_trajectory.points:
            final_point = joint_trajectory.points[-1]
            self.virtual_joint_positions = {
                name: float(value)
                for name, value in zip(
                    joint_trajectory.joint_names, final_point.positions
                )
            }
            self.virtual_tcp_pose = tuple(target)

        self.execute_moveit_trajectory(trajectory)

        if not self.execute_enabled:
            self.publish_telemetry(
                stage="DRY_RUN_WAYPOINT_PLANNED",
                actual_pose=self.get_tcp_pose(),
                force=True
            )
            return

        corrected = self.servo_correct(target)

        if not corrected:
            raise RuntimeError(
                "Servo failed to reach waypoint tolerance"
            )

        final_pose = self.get_tcp_pose()
        self.record_actual_pose(final_pose, force=True)
        self.publish_telemetry(
            stage="WAYPOINT_COMPLETE",
            actual_pose=final_pose,
            linear_correction=(0.0, 0.0, 0.0),
            angular_correction=(0.0, 0.0, 0.0),
            force=True
        )

        pe, oe, _, _ = pose_errors(target, final_pose)

        self.get_logger().info(
            f"Waypoint final error: "
            f"{pe * 1000:.2f} mm, "
            f"{math.degrees(oe):.2f} deg"
        )

        if (
            pe > self.position_tolerance
            or
            oe > self.orientation_tolerance
        ):
            raise RuntimeError(
                "Waypoint final tolerance verification failed"
            )


    # ========================================================
    # Execution preflight
    # ========================================================

    def preflight_execution_interfaces(self):
        """Fail before motion if any required MoveIt/Servo interface is absent."""
        checks = (
            (self.cartesian_client, "/compute_cartesian_path"),
            (self.pause_servo_client, "/servo_node/pause_servo"),
        )

        for client, name in checks:
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"Required service unavailable: {name}")

        if not self.execute_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Required action server unavailable: /execute_trajectory")

        # Servo commands are expressed in robot_link_command_frame.
        # Resolve its TF now, rather than discovering a frame mismatch during correction.
        self.get_command_frame_orientation()

        self.get_logger().info(
            "Execution preflight passed: MoveIt, Servo services, action server and command-frame TF"
        )

    # ========================================================
    # Main workflow
    # ========================================================

    def run(self):
        self.get_logger().info(
            "========== OPENARMX CSV SERVO PLAYER =========="
        )

        self.get_logger().info(f"CSV: {self.csv_path}")
        self.get_logger().info(f"Base frame: {self.base_frame}")
        self.get_logger().info(f"TCP frame: {self.tcp_link}")
        self.get_logger().info(
            f"Command frame: {self.command_frame}"
        )
        self.get_logger().info(
            f"MoveIt group: {self.group_name}"
        )

        self.get_logger().info(
            f"Position tolerance: "
            f"{self.position_tolerance * 1000:.1f} mm"
        )

        self.get_logger().info(
            f"Orientation tolerance: "
            f"{math.degrees(self.orientation_tolerance):.1f} deg"
        )

        if self.execute_enabled:
            self.get_logger().warning(
                "REAL EXECUTION ENABLED"
            )
        else:
            self.get_logger().warning(
                "DRY RUN ENABLED"
            )

        # 1. Joint feedback
        self.get_logger().info(
            "STEP 1: Waiting for joint states"
        )

        self.wait_for_joint_state()

        # 2. TF
        self.get_logger().info(
            "STEP 2: Waiting for TCP TF"
        )

        self.wait_for_tf()

        if self.execute_enabled:
            self.preflight_execution_interfaces()

            # This player publishes TwistStamped to delta_twist_cmds.
            # Servo must be explicitly switched from UNSET to TWIST first.
            self.set_servo_command_type_twist()

        # 3. Initial pose
        initial_pose = self.get_tcp_pose()
        self.virtual_tcp_pose = tuple(initial_pose)
        self.virtual_joint_positions = dict(self.check_joint_state())

        self.get_logger().info(
            "Initial TCP pose:\n"
            f"  x={initial_pose[0]:.6f}\n"
            f"  y={initial_pose[1]:.6f}\n"
            f"  z={initial_pose[2]:.6f}\n"
            f"  qx={initial_pose[3]:.6f}\n"
            f"  qy={initial_pose[4]:.6f}\n"
            f"  qz={initial_pose[5]:.6f}\n"
            f"  qw={initial_pose[6]:.6f}"
        )

        # 4. CSV
        self.get_logger().info("STEP 3: Loading CSV")

        groups = self.load_csv()
        self.publish_target_path(groups)
        self.record_actual_pose(self.get_tcp_pose(), force=True)

        total = sum(
            len(points)
            for points in groups.values()
        )
        self.telemetry_total = total
        self.telemetry_completed = 0
        self.telemetry_target_pose = None
        self.publish_telemetry(
            stage="CSV_LOADED",
            actual_pose=self.get_tcp_pose(),
            force=True
        )

        self.get_logger().info(
            f"Total waypoints: {total}"
        )

        # 5. Waypoints
        completed = 0

        for group_id, waypoints in groups.items():
            self.get_logger().info(
                f"========== GROUP {group_id} =========="
            )

            for index, waypoint in enumerate(
                waypoints,
                start=1
            ):
                self.process_waypoint(
                    waypoint,
                    group_id,
                    index
                )

                completed += 1
                self.telemetry_completed = completed
                self.publish_telemetry(
                    stage="PLAYBACK_PROGRESS",
                    actual_pose=self.get_tcp_pose(),
                    force=True
                )

                self.get_logger().info(
                    f"Progress: {completed}/{total}"
                )

        self.publish_telemetry(
            stage="PLAYBACK_FINISHED",
            actual_pose=self.get_tcp_pose(),
            force=True
        )
        self.get_logger().info(
            "========== CSV PLAYBACK FINISHED =========="
        )

        self.get_logger().info(
            f"Completed: {completed}/{total}"
        )


# ============================================================
# Main
# ============================================================

def main():
    parser = argparse.ArgumentParser(
        description="OpenArmX V10 MoveIt Servo CSV Player"
    )

    parser.add_argument(
        "--execute",
        action="store_true",
        help="Enable real robot execution"
    )

    args = parser.parse_args()

    rclpy.init()

    node = OpenArmXCSVCircle(
        execute=args.execute
    )

    # The GUI sends SIGINT for STOP & HOLD. Override rclpy's default SIGINT
    # shutdown handler so this node can cancel the active MoveIt action first.
    signal.signal(signal.SIGINT, lambda signum, frame: node.request_stop())

    exit_code = 0

    try:
        node.run()

    except StopRequested:
        node.get_logger().warning(
            "STOP & HOLD completed; CSV playback terminated by operator"
        )
        exit_code = 130

    except KeyboardInterrupt:
        node.get_logger().warning(
            "Interrupted by user"
        )
        exit_code = 130

    except Exception as exc:
        node.get_logger().error(
            f"FATAL: {exc}"
        )

        node.get_logger().error(
            traceback.format_exc()
        )

        exit_code = 1

    finally:
        if args.execute:
            try:
                node.publish_zero_velocity()
            except Exception:
                pass

            try:
                node.set_servo_paused(True, allow_stop=True)
            except Exception:
                pass

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
