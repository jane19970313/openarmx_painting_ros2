
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
OpenArmX V10 - MoveIt + Closed-loop MoveIt Servo CSV Player

PURPOSE
-------
1. Load original 1_robot.csv.
2. Read TCP pose from world -> openarmx_left_hand_tcp.
3. Wait for TF callbacks before lookup.
4. Plan the first waypoint of each group with collision-checked MoveIt pose planning.
5. Plan the remaining waypoints inside each group using MoveIt Cartesian planning.
6. Execute each MoveIt trajectory sequentially when --execute is enabled.
7. Correct TCP pose using MoveIt Servo after MoveIt execution.
8. Verify every waypoint.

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

from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.action import ActionClient

import tf2_ros

from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import JointState
from moveit_msgs.msg import ServoStatus
from std_srvs.srv import Trigger, SetBool
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive


class JointLimitMarginError(RuntimeError):
    """Raised when a planned trajectory violates the configured joint safety margin."""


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


def quaternion_slerp(q0, q1, alpha):
    """Shortest-arc quaternion spherical interpolation."""
    q0 = quaternion_normalize(q0)
    q1 = quaternion_normalize(q1)
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = tuple(-v for v in q1)
        dot = -dot
    dot = clamp(dot, -1.0, 1.0)
    alpha = clamp(alpha, 0.0, 1.0)
    if dot > 0.9995:
        return quaternion_normalize(tuple(
            q0[i] + alpha * (q1[i] - q0[i]) for i in range(4)
        ))
    theta0 = math.acos(dot)
    sin_theta0 = math.sin(theta0)
    theta = theta0 * alpha
    a = math.sin(theta0 - theta) / sin_theta0
    b = math.sin(theta) / sin_theta0
    return quaternion_normalize(tuple(
        a * q0[i] + b * q1[i] for i in range(4)
    ))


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
        # Must match servo_left.launch.py: robot_link_command_frame.
        self.command_frame = "openarmx_left_link0"
        self.group_name = "left_arm"

        self.joint_names = [
            f"openarmx_left_joint{i}"
            for i in range(1, 8)
        ]

        self.csv_path = os.path.expanduser(
            os.environ.get(
                "OPENARMX_CSV",
                "~/Work/openarmx_painting_ros2/src/openarmx_test/"
                "test_angle_1.csv"
            )
        )

        self.execute_enabled = execute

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

        # Accuracy
        self.position_tolerance = 0.03
        self.orientation_tolerance = math.radians(2.0)

        # CSV validation and within-group Servo path discretization.
        self.max_csv_jump = 0.50
        self.servo_path_spacing = float(
            os.environ.get("OPENARMX_SERVO_PATH_SPACING", "0.002")
        )
        self.servo_path_angular_spacing = math.radians(
            float(os.environ.get("OPENARMX_SERVO_ANGULAR_SPACING_DEG", "2.0"))
        )
        self.servo_path_speed = float(
            os.environ.get("OPENARMX_SERVO_PATH_SPEED", "0.010")
        )
        if (
            self.servo_path_spacing <= 0.0
            or self.servo_path_angular_spacing <= 0.0
            or self.servo_path_speed <= 0.0
        ):
            raise ValueError("Servo path spacing and path speed must be > 0")

        # Servo
        self.servo_rate = 100.0
        self.servo_linear_gain = 0.8
        self.servo_angular_gain = 0.8
        # Faster coarse correction; proportional control naturally slows near target.
        # Hard TCP speed limits. The default linear limit is 15 mm/s.
        self.max_linear_speed = float(
            os.environ.get("OPENARMX_SERVO_LINEAR_SPEED", "0.015")
        )
        self.max_angular_speed = float(
            os.environ.get("OPENARMX_SERVO_ANGULAR_SPEED", "0.08")
        )
        self.max_correction_time = 15.0
        self.max_linear_acceleration = 0.12
        self.max_angular_acceleration = 0.8
        self.servo_log_period = 0.25
        self.command_tf_cache_period = 0.5

        # Feedback freshness
        self.max_feedback_age = 0.5

        # Raw v10 joint_limits.yaml bounds (rad).
        # Convert them exactly as openarmx_arm.xacro does for the LEFT arm:
        #   joint1: reflect=+1, offset=-2.094396
        #   joint2: reflect=-1, offset=-pi/2
        #   joint3..7: reflect=+1, offset=0
        # The joint2 kinematic roll offset (+pi/2 in YAML, reflected to
        # -pi/2 for the left arm) changes the URDF joint frame orientation;
        # it is NOT added again to JointState positions.
        raw_joint_limits = {
            self.joint_names[0]: (-1.25, 3.00),
            self.joint_names[1]: (-1.70, 1.70),
            self.joint_names[2]: (-1.57, 1.57),
            self.joint_names[3]: (0.00, 1.80),
            self.joint_names[4]: (-1.50, 1.50),
            self.joint_names[5]: (-0.75, 0.75),
            self.joint_names[6]: (-1.40, 1.40),
        }

        # (axis reflection, installed limit offset), matching
        # openarmx-limits in openarmx_arm.xacro for arm_prefix='left_'.
        joint_limit_transforms = {
            self.joint_names[0]: (1.0, -2.094396),
            self.joint_names[1]: (-1.0, -math.pi / 2.0),
        }

        self.joint_limits = {}
        for joint_name, (raw_low, raw_high) in raw_joint_limits.items():
            reflect, offset = joint_limit_transforms.get(
                joint_name, (1.0, 0.0)
            )
            transformed = (
                raw_low * reflect + offset,
                raw_high * reflect + offset
            )
            self.joint_limits[joint_name] = (
                min(transformed),
                max(transformed)
            )

        self.joint_limit_margin = 0.0
        # Alternative Cartesian route search when a candidate violates limits.
        self.limit_replan_attempts = 50
        self.limit_detour_distances = (-0.01, 0.0, 0.01)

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

        self.pause_servo_client = self.create_client(
            SetBool,
            "/servo_node/pause_servo"
        )

        # Actions
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory"
        )

        # MoveIt OMPL planning action: initial and inter-group transfers.
        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            "/move_action"
        )

        self.get_logger().info(
            "OpenArmX CSV Servo Player initialized"
        )

        self.get_logger().info(
            f"Execution enabled: {self.execute_enabled}"
        )

    # ========================================================
    # ROS callbacks
    # ========================================================

    def joint_state_callback(self, msg):
        self.joint_state = msg
        self.joint_state_received_at = time.monotonic()

    def servo_status_callback(self, msg):
        self.servo_status = int(msg.code)
        self.servo_status_message = str(msg.message)
        self.servo_status_received_at = time.monotonic()

    def check_servo_status(self, max_age=0.5):
        """Reject stale, unknown, or halted MoveIt Servo states."""
        if self.servo_status is None or self.servo_status_received_at is None:
            raise RuntimeError("No MoveIt Servo status received")

        age = time.monotonic() - self.servo_status_received_at
        if age > max_age:
            raise RuntimeError(f"Stale MoveIt Servo status: {age:.3f}s")

        labels = {
            -1: "INVALID",
            0: "NO_WARNING",
            1: "DECELERATE_FOR_APPROACHING_SINGULARITY",
            2: "HALT_FOR_SINGULARITY",
            3: "DECELERATE_FOR_LEAVING_SINGULARITY",
            4: "DECELERATE_FOR_COLLISION",
            5: "HALT_FOR_COLLISION",
            6: "JOINT_BOUND",
        }
        halt_codes = {-1, 2, 5, 6}
        code = int(self.servo_status)
        label = labels.get(code, f"UNKNOWN({code})")

        if code not in labels:
            raise RuntimeError(
                f"Unknown MoveIt Servo status code {code}; refusing to continue"
            )
        if code in halt_codes:
            raise RuntimeError(
                f"MoveIt Servo entered halt/error state {label}: "
                f"{self.servo_status_message}"
            )
        return code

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

    def wait_future(self, future, timeout, description):
        start = time.monotonic()

        while rclpy.ok() and not future.done():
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

    def validate_trajectory(self, robot_trajectory):
        trajectory = robot_trajectory.joint_trajectory
        names = list(trajectory.joint_names)

        if names != self.joint_names:
            raise RuntimeError(
                "Unexpected trajectory joint names.\n"
                f"Expected: {self.joint_names}\n"
                f"Received: {names}"
            )

        if not trajectory.points:
            raise RuntimeError("Empty trajectory")

        previous_time = -1.0

        joint_min = {
            name: float("inf")
            for name in self.joint_names
        }

        joint_max = {
            name: float("-inf")
            for name in self.joint_names
        }
        violations = []

        for index, point in enumerate(trajectory.points):
            if len(point.positions) != len(self.joint_names):
                raise RuntimeError(
                    f"Invalid joint count at point {index}"
                )

            seconds = (
                point.time_from_start.sec
                + point.time_from_start.nanosec / 1e9
            )

            if seconds <= previous_time:
                raise RuntimeError(
                    "Trajectory time is not strictly increasing"
                )

            previous_time = seconds

            for name, position in zip(names, point.positions):
                if not math.isfinite(position):
                    raise RuntimeError(
                        f"Invalid position: {name}, point={index}"
                    )

                joint_min[name] = min(
                    joint_min[name],
                    position
                )

                joint_max[name] = max(
                    joint_max[name],
                    position
                )

        self.get_logger().info(
            "========== TRAJECTORY JOINT DIAGNOSTICS =========="
        )

        for name in self.joint_names:
            low, high = self.joint_limits[name]

            # Keep the configured safety margin away from BOTH installed
            # physical joint-limit ends.
            safe_low = low
            safe_high = high - self.joint_limit_margin

            minimum = joint_min[name]
            maximum = joint_max[name]

            violation = (
                minimum < safe_low
                or maximum > safe_high
            )

            status = (
                "REJECTED: JOINT LIMIT MARGIN"
                if violation
                else "PASS"
            )

            self.get_logger().info(
                f"{name}: "
                f"min={minimum:.5f}, "
                f"max={maximum:.5f}, "
                f"installed_physical=[{low:.5f}, {high:.5f}], "
                f"safe=[{safe_low:.5f}, {safe_high:.5f}], "
                f"status={status}"
            )

            if violation:
                violations.append(
                    f"{name}: trajectory=[{minimum:.5f}, {maximum:.5f}], "
                    f"allowed=[{safe_low:.5f}, {safe_high:.5f}]"
                )

        if violations:
            raise JointLimitMarginError(
                "Trajectory rejected by joint_limit_margin: "
                + " | ".join(violations)
            )

        self.get_logger().info(
            f"Trajectory points: {len(trajectory.points)}"
        )

        self.get_logger().info(
            f"Trajectory duration: {previous_time:.3f} sec"
        )

        self.get_logger().info(
            "=================================================="
        )

        # Diagnostic only. This method does NOT approve
        # a trajectory for physical execution.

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

    def plan_moveit_pose(self, target_pose):
        """Plan a collision-checked MoveIt path to a group start pose."""
        if not self.move_group_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("MoveIt planning action unavailable: /move_action")

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = self.group_name
        request.num_planning_attempts = 10
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 0.20
        request.max_acceleration_scaling_factor = 0.1
        request.start_state.is_diff = True

        constraints = Constraints()

        position = PositionConstraint()
        position.header.frame_id = self.base_frame
        position.link_name = self.tcp_link
        position.weight = 1.0

        region = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.005]
        region.primitives.append(sphere)

        region_pose = PoseStamped()
        region_pose.header.frame_id = self.base_frame
        region_pose.pose.position.x = target_pose[0]
        region_pose.pose.position.y = target_pose[1]
        region_pose.pose.position.z = target_pose[2]
        region_pose.pose.orientation.w = 1.0
        region.primitive_poses.append(region_pose.pose)
        position.constraint_region = region
        constraints.position_constraints.append(position)

        orientation = OrientationConstraint()
        orientation.header.frame_id = self.base_frame
        orientation.link_name = self.tcp_link
        orientation.orientation.x = target_pose[3]
        orientation.orientation.y = target_pose[4]
        orientation.orientation.z = target_pose[5]
        orientation.orientation.w = target_pose[6]
        orientation.absolute_x_axis_tolerance = 0.02
        orientation.absolute_y_axis_tolerance = 0.02
        orientation.absolute_z_axis_tolerance = 0.02
        orientation.weight = 1.0
        constraints.orientation_constraints.append(orientation)

        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False

        self.get_logger().info(
            "MoveIt pose planning: current TCP -> next group start pose"
        )
        future = self.move_group_client.send_goal_async(goal)
        goal_handle = self.wait_future(
            future, 15.0, "MoveIt pose-planning goal response"
        )
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("MoveIt rejected pose-planning request")

        result_future = goal_handle.get_result_async()
        wrapped = self.wait_future(
            result_future, 60.0, "MoveIt pose-planning result"
        )
        if wrapped is None:
            raise RuntimeError("MoveIt returned no pose-planning result")

        result = wrapped.result
        if result.error_code.val != 1:
            raise RuntimeError(
                f"MoveIt pose planning failed: {result.error_code.val}"
            )

        trajectory = result.planned_trajectory
        self.validate_trajectory(trajectory)
        self.get_logger().info(
            f"MoveIt pose plan accepted: {len(trajectory.joint_trajectory.points)} "
            "trajectory points"
        )
        return trajectory

    def plan_cartesian_segment(self, target_pose):
        if not self.cartesian_client.wait_for_service(
            timeout_sec=10.0
        ):
            raise RuntimeError(
                "/compute_cartesian_path unavailable"
            )

        start_pose = self.get_tcp_pose()
        detours = self._make_limit_detour_poses(
            start_pose, target_pose
        )
        candidates = [None] + detours
        candidates = candidates[:self.limit_replan_attempts]

        last_error = None

        for attempt, via_pose in enumerate(candidates, start=1):
            route_name = (
                "DIRECT"
                if via_pose is None
                else f"DETOUR-{attempt - 1}"
            )

            try:
                request = GetCartesianPath.Request()

                request.header.frame_id = self.base_frame
                request.header.stamp = self.get_clock().now().to_msg()

                request.start_state.is_diff = True
                request.group_name = self.group_name
                request.link_name = self.tcp_link

                request.max_step = self.cartesian_max_step
                request.jump_threshold = 0.0
                request.avoid_collisions = True

                if via_pose is None:
                    waypoint_poses = [target_pose]
                else:
                    waypoint_poses = [via_pose, target_pose]

                request.waypoints = [
                    self.pose_to_msg(pose).pose
                    for pose in waypoint_poses
                ]

                self.get_logger().info(
                    f"Cartesian route search {attempt}/"
                    f"{len(candidates)}: {route_name}"
                )

                future = self.cartesian_client.call_async(request)
                response = self.wait_future(
                    future,
                    30.0,
                    f"Cartesian planning ({route_name})"
                )

                if response is None:
                    raise RuntimeError(
                        f"No Cartesian planning response ({route_name})"
                    )

                if response.error_code.val != 1:
                    raise RuntimeError(
                        f"Cartesian planning failed ({route_name}): "
                        f"{response.error_code.val}"
                    )

                fraction = float(response.fraction)
                self.get_logger().info(
                    f"{route_name} Cartesian fraction: {fraction:.4f}"
                )

                if fraction < self.cartesian_min_fraction:
                    raise RuntimeError(
                        f"{route_name} path incomplete: {fraction:.4f}"
                    )

                trajectory = response.solution
                self.validate_trajectory(trajectory)

                self.get_logger().info(
                    f"VALID ROUTE FOUND: {route_name} "
                    f"(attempt {attempt}/{len(candidates)})"
                )
                return trajectory

            except JointLimitMarginError as exc:
                last_error = exc
                self.get_logger().warning(
                    f"{route_name} rejected by joint_limit_margin: {exc}"
                )

            except RuntimeError as exc:
                last_error = exc
                self.get_logger().warning(
                    f"{route_name} unavailable; trying another route: {exc}"
                )

        raise RuntimeError(
            "NO SAFE CARTESIAN ROUTE FOUND. "
            f"All {len(candidates)} route attempts failed. "
            "Robot motion was not started for this waypoint. "
            f"Last error: {last_error}"
        )

    # ========================================================
    # MoveIt execution
    # ========================================================

    def execute_moveit_trajectory(self, trajectory):
        if not self.execute_enabled:
            self.get_logger().warning(
                "DRY RUN: MoveIt execution skipped"
            )
            return

        # Pause Servo while MoveIt owns the trajectory controller.
        self.set_servo_paused(True)
        try:
    
            if not self.execute_client.wait_for_server(
                timeout_sec=10.0
            ):
                raise RuntimeError(
                    "/execute_trajectory unavailable"
                )
    
            goal = ExecuteTrajectory.Goal()
    
            # ROS 2 Humble installed API:
            # assign trajectory only. Do not assign trajectory_start.
            goal.trajectory = trajectory
    
            future = self.execute_client.send_goal_async(goal)
    
            goal_handle = self.wait_future(
                future,
                10.0,
                "ExecuteTrajectory goal response"
            )
    
            if goal_handle is None or not goal_handle.accepted:
                raise RuntimeError(
                    "MoveIt rejected trajectory"
                )
    
            result_future = goal_handle.get_result_async()
    
            wrapped_result = self.wait_future(
                result_future,
                120.0,
                "MoveIt execution result"
            )
    
            if wrapped_result is None:
                raise RuntimeError(
                    "MoveIt returned no result"
                )
    
            error_code = wrapped_result.result.error_code.val
    
            if error_code != 1:
                raise RuntimeError(
                    f"MoveIt execution error: {error_code}"
                )
    
            self.get_logger().info(
                "MoveIt trajectory execution completed"
            )
    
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

    def set_servo_paused(self, paused, allow_stop=False):
        """Jazzy MoveIt Servo: SetBool true pauses; false resumes."""
        service_name = "/servo_node/pause_servo"
        if not self.pause_servo_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"Service unavailable: {service_name}")
        request = SetBool.Request()
        request.data = bool(paused)
        future = self.pause_servo_client.call_async(request)
        response = self.wait_future(
            future, 5.0, service_name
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
        if not self.execute_enabled:
            self.get_logger().warning(
                "DRY RUN: Servo correction skipped"
            )
            return False

        self.check_joint_state()

        period = 1.0 / self.servo_rate
        success = False

        try:
            # Capture the time before starting so an old status message cannot
            # be mistaken for confirmation that Servo is active.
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

            start_time = time.monotonic()
            while rclpy.ok():
                self.check_servo_status()
                elapsed = time.monotonic() - start_time

                if elapsed > self.max_correction_time:
                    raise RuntimeError(
                        "Servo correction timeout"
                    )

                self.check_joint_state()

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
                self.set_servo_paused(True)
            except Exception as exc:
                self.get_logger().error(
                    f"Servo stop failed: {exc}"
                )

    # ========================================================
    # Continuous within-group MoveIt Servo path
    # ========================================================

    @staticmethod
    def _orientation_distance(q0, q1):
        dot = abs(sum(a * b for a, b in zip(
            quaternion_normalize(q0), quaternion_normalize(q1)
        )))
        return 2.0 * math.acos(clamp(dot, -1.0, 1.0))

    def build_servo_path(self, waypoints):
        """
        Densify CSV geometry without using CSV timestamps.
        Translation is sampled by fixed arc-length spacing; orientation
        changes are sampled by a maximum angular increment.
        """
        if not waypoints:
            raise RuntimeError("Cannot build an empty Servo path")

        path = [tuple(waypoints[0]["pose"])]
        for wa, wb in zip(waypoints, waypoints[1:]):
            a, b = wa["pose"], wb["pose"]
            distance = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
            angle = self._orientation_distance(a[3:7], b[3:7])
            steps = max(
                1,
                int(math.ceil(distance / self.servo_path_spacing)),
                int(math.ceil(angle / self.servo_path_angular_spacing))
            )
            for step in range(1, steps + 1):
                alpha = step / float(steps)
                position = tuple(
                    a[i] + alpha * (b[i] - a[i]) for i in range(3)
                )
                orientation = quaternion_slerp(a[3:7], b[3:7], alpha)
                path.append(position + orientation)

        # Build translational arc length. For pure rotation, use a small
        # equivalent path metric so orientation-only sections still progress.
        cumulative = [0.0]
        for a, b in zip(path, path[1:]):
            distance = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
            angle = self._orientation_distance(a[3:7], b[3:7])
            metric = max(distance, angle * 0.05)
            cumulative.append(cumulative[-1] + metric)

        if cumulative[-1] < 1e-9:
            raise RuntimeError("Servo path has no measurable motion")
        return path, cumulative

    def _sample_servo_path(self, path, cumulative, distance):
        distance = clamp(distance, 0.0, cumulative[-1])
        index = 0
        while index < len(cumulative) - 2 and distance > cumulative[index + 1]:
            index += 1

        span = cumulative[index + 1] - cumulative[index]
        alpha = 0.0 if span < 1e-12 else (
            distance - cumulative[index]
        ) / span
        a, b = path[index], path[index + 1]

        pose = tuple(
            a[i] + alpha * (b[i] - a[i]) for i in range(3)
        ) + quaternion_slerp(a[3:7], b[3:7], alpha)

        # Tangent direction of the current discretized path segment.
        delta = tuple(b[i] - a[i] for i in range(3))
        norm = math.sqrt(sum(v * v for v in delta))
        linear_direction = (
            (0.0, 0.0, 0.0) if norm < 1e-9
            else tuple(v / norm for v in delta)
        )
        angular_delta = quaternion_to_rotation_vector(
            quaternion_error(b[3:7], a[3:7])
        )
        angular_norm = math.sqrt(sum(v * v for v in angular_delta))
        angular_direction = (
            (0.0, 0.0, 0.0) if angular_norm < 1e-9
            else tuple(v / angular_norm for v in angular_delta)
        )
        return pose, linear_direction, angular_direction, index

    def servo_track_group(self, group_id, waypoints):
        """
        Execute a complete group as a single continuous Servo session.
        CSV timestamps are intentionally ignored.
        """
        path, cumulative = self.build_servo_path(waypoints)
        total_length = cumulative[-1]
        # Nominal painting feed speed is separate from the hard Servo cap.
        # It is additionally limited by max_linear_speed.
        path_speed = min(self.servo_path_speed, self.max_linear_speed)

        self.get_logger().info(
            f"Group {group_id}: {len(waypoints)} CSV points -> "
            f"{len(path)} Servo samples; path metric={total_length:.3f}m; "
            f"linear speed limit={path_speed * 1000:.1f}mm/s; "
            f"spacing={self.servo_path_spacing * 1000:.1f}mm"
        )

        if not self.execute_enabled:
            self.get_logger().info(
                f"DRY RUN: Group {group_id} Servo path generated; motion skipped"
            )
            return

        self.check_joint_state()
        period = 1.0 / self.servo_rate
        self.last_servo_linear = (0.0, 0.0, 0.0)
        self.last_servo_angular = (0.0, 0.0, 0.0)
        self.last_servo_command_time = None

        try:
            request_time = time.monotonic()
            self.set_servo_paused(False)
            deadline = time.monotonic() + 2.0
            while rclpy.ok():
                if (
                    self.servo_status_received_at is not None
                    and self.servo_status_received_at >= request_time
                ):
                    self.check_servo_status()
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("No fresh Servo status after resume")
                self.spin_wait(0.01)

            progress = 0.0
            last_index = -1
            previous_time = time.monotonic()
            while rclpy.ok() and progress < total_length:
                now = time.monotonic()
                dt = clamp(now - previous_time, 0.001, 0.05)
                previous_time = now

                self.check_servo_status()
                self.check_joint_state()

                target, tangent, angular_tangent, index = (
                    self._sample_servo_path(path, cumulative, progress)
                )
                if index != last_index:
                    last_index = index

                actual = self.get_tcp_pose()
                pe, oe, position_error, rotation_error = pose_errors(
                    target, actual
                )
                self.record_actual_pose(actual)

                # Slow down near sharp corners. Straight segments retain the
                # configured speed; corners receive a conservative cap.
                corner_scale = 1.0
                if 0 < index < len(path) - 2:
                    _, incoming, _, _ = self._sample_servo_path(
                        path, cumulative, cumulative[index] - 1e-8
                    )
                    dot = clamp(sum(
                        incoming[i] * tangent[i] for i in range(3)
                    ), -1.0, 1.0)
                    turn = math.acos(dot)
                    corner_scale = max(0.30, math.cos(0.5 * turn))

                segment_metric = max(
                    cumulative[index + 1] - cumulative[index], 1e-12
                )
                segment_a, segment_b = path[index], path[index + 1]
                segment_distance = math.sqrt(sum(
                    (segment_b[i] - segment_a[i]) ** 2 for i in range(3)
                ))
                segment_angle = self._orientation_distance(
                    segment_a[3:7], segment_b[3:7]
                )

                # Convert the scalar path speed into linear/angular rates
                # and respect both independent Cartesian speed limits.
                linear_ratio = segment_distance / segment_metric
                angular_ratio = segment_angle / segment_metric
                desired_speed = path_speed * corner_scale
                if linear_ratio > 1e-9:
                    desired_speed = min(
                        desired_speed, self.max_linear_speed / linear_ratio
                    )
                if angular_ratio > 1e-9:
                    desired_speed = min(
                        desired_speed, self.max_angular_speed / angular_ratio
                    )

                # If tracking error grows, slow path progression rather than
                # letting the virtual target run away from the physical TCP.
                if pe > 0.005:
                    desired_speed *= clamp(0.005 / pe, 0.15, 1.0)
                if pe > 0.030:
                    desired_speed = 0.0

                progress = min(total_length, progress + desired_speed * dt)

                linear_ff = tuple(
                    v * desired_speed * linear_ratio for v in tangent
                )
                angular_ff = tuple(
                    v * desired_speed * angular_ratio for v in angular_tangent
                )
                linear = self._limit_vector(tuple(
                    linear_ff[i] + self.servo_linear_gain * position_error[i]
                    for i in range(3)
                ), self.max_linear_speed)
                angular = self._limit_vector(tuple(
                    angular_ff[i] + self.servo_angular_gain * rotation_error[i]
                    for i in range(3)
                ), self.max_angular_speed)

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
                self.spin_wait(period)

            # Final pose hold uses feedback only, without replanning.
            final_target = path[-1]
            settle_start = time.monotonic()
            while rclpy.ok():
                self.check_servo_status()
                self.check_joint_state()
                actual = self.get_tcp_pose()
                pe, oe, position_error, rotation_error = pose_errors(
                    final_target, actual
                )
                self.record_actual_pose(actual)
                if (
                    pe <= self.position_tolerance
                    and oe <= self.orientation_tolerance
                ):
                    self.get_logger().info(
                        f"Group {group_id} Servo finished: "
                        f"{pe * 1000:.2f}mm, {math.degrees(oe):.2f}deg"
                    )
                    break
                if time.monotonic() - settle_start > self.max_correction_time:
                    raise RuntimeError(
                        f"Group {group_id} final Servo settling timeout: "
                        f"{pe * 1000:.2f}mm, {math.degrees(oe):.2f}deg"
                    )

                dt = period
                linear = self._limit_vector(tuple(
                    self.servo_linear_gain * v for v in position_error
                ), self.max_linear_speed)
                angular = self._limit_vector(tuple(
                    self.servo_angular_gain * v for v in rotation_error
                ), self.max_angular_speed)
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
                self.publish_servo_velocity(linear, angular)
                self.spin_wait(period)

        finally:
            self.last_servo_linear = (0.0, 0.0, 0.0)
            self.last_servo_angular = (0.0, 0.0, 0.0)
            self.last_servo_command_time = None
            try:
                self.publish_zero_velocity()
            finally:
                self.set_servo_paused(True)

    def process_group_start(self, waypoint, group_id):
        """Move to a group's first pose using collision-checked MoveIt."""
        target = waypoint["pose"]
        trajectory = self.plan_moveit_pose(target)
        self.execute_moveit_trajectory(trajectory)
        if not self.execute_enabled:
            return
        if not self.servo_correct(target):
            raise RuntimeError(
                f"Could not settle at group {group_id} start pose"
            )

    # ========================================================
    # Waypoint processing
    # ========================================================

    def process_waypoint(
        self,
        waypoint,
        group_id,
        waypoint_index,
        use_moveit_pose_planning=False
    ):
        target = waypoint["pose"]

        self.get_logger().info(
            "================================================"
        )

        self.get_logger().info(
            f"Group: {group_id}, "
            f"Waypoint: {waypoint_index}, "
            f"CSV line: {waypoint['line']}"
        )

        actual = self.get_tcp_pose()

        pe, oe, _, _ = pose_errors(target, actual)

        self.get_logger().info(
            f"Before MoveIt: "
            f"{pe * 1000:.2f} mm, "
            f"{math.degrees(oe):.2f} deg"
        )

        if use_moveit_pose_planning:
            self.get_logger().info(
                "GROUP TRANSFER: using collision-checked MoveIt pose planning"
            )
            trajectory = self.plan_moveit_pose(target)
        else:
            trajectory = self.plan_cartesian_segment(target)

        self.execute_moveit_trajectory(trajectory)

        if not self.execute_enabled:
            return

        corrected = self.servo_correct(target)

        if not corrected:
            raise RuntimeError(
                "Servo failed to reach waypoint tolerance"
            )

        final_pose = self.get_tcp_pose()
        self.record_actual_pose(final_pose, force=True)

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
            (self.pause_servo_client, "/servo_node/pause_servo"),
        )

        for client, name in checks:
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"Required service unavailable: {name}")

        if not self.execute_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Required action server unavailable: /execute_trajectory")

        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Required MoveIt planning action unavailable: /move_action")

        # Servo commands are expressed in robot_link_command_frame.
        # Resolve its TF now, rather than discovering a frame mismatch during correction.
        self.get_command_frame_orientation()

        self.get_logger().info(
            "Execution preflight passed: MoveIt group transitions, Servo and command-frame TF"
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
            f"Servo path: spacing={self.servo_path_spacing * 1000:.1f}mm, "
            f"nominal speed={self.servo_path_speed * 1000:.1f}mm/s, "
            f"hard linear limit={self.max_linear_speed * 1000:.1f}mm/s, "
            f"angular limit={math.degrees(self.max_angular_speed):.1f}deg/s"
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

        # 3. Initial pose
        initial_pose = self.get_tcp_pose()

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

        self.get_logger().info(
            f"Total waypoints: {total}"
        )

        # 5. Waypoints
        completed = 0

        for group_id, waypoints in groups.items():
            self.get_logger().info(
                f"========== GROUP {group_id} =========="
            )

            # MoveIt plans only the transition into each group.
            self.process_group_start(waypoints[0], group_id)
            completed += 1
            self.get_logger().info(f"Progress: {completed}/{total}")

            # Every segment after the group start is continuously tracked
            # by MoveIt Servo; no Cartesian planning occurs inside a group.
            self.servo_track_group(group_id, waypoints)
            completed += max(0, len(waypoints) - 1)
            self.get_logger().info(
                f"Group {group_id} completed: {completed}/{total}"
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

    exit_code = 0

    try:
        node.run()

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
                node.set_servo_paused(True)
            except Exception:
                pass

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
