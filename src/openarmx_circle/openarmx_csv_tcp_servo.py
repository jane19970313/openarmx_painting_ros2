#!/usr/bin/env python3
"""Real-time, constant path-speed CSV TCP tracker for OpenArmX (ROS 2 Jazzy).

Keeps openarmx_csv_tcp_path.py untouched. MoveGroup is reused only for
approach and inter-group travel; each painting group is tracked with MoveIt Servo.
"""
import csv
import math
import os
import time
from collections import OrderedDict

import rclpy
from geometry_msgs.msg import Pose, TwistStamped
from sensor_msgs.msg import JointState
from moveit_msgs.srv import ServoCommandType
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from openarmx_csv_tcp_path import OpenArmXCSVCircle


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vmul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return vmul(a, 1.0 / n) if n > 1e-12 else (0.0, 0.0, 0.0)


def xyz(p):
    return (p.position.x, p.position.y, p.position.z)


def quat(p):
    return (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)


def qnormalize(q):
    n = math.sqrt(sum(x*x for x in q))
    if n < 1e-12:
        raise ValueError("zero quaternion in path")
    return tuple(x/n for x in q)


def slerp(q0, q1, u):
    q0, q1 = qnormalize(q0), qnormalize(q1)
    d = sum(a*b for a, b in zip(q0, q1))
    if d < 0.0:
        q1 = tuple(-x for x in q1)
        d = -d
    d = clamp(d, -1.0, 1.0)
    if d > 0.9995:
        return qnormalize(tuple(a + u*(b-a) for a, b in zip(q0, q1)))
    theta = math.acos(d)
    st = math.sin(theta)
    a = math.sin((1-u)*theta)/st
    b = math.sin(u*theta)/st
    return tuple(a*x + b*y for x, y in zip(q0, q1))


def quaternion_error_vector(q_current, q_target):
    """Shortest world-frame rotation vector taking current orientation to target."""
    qc = qnormalize(q_current)
    qt = qnormalize(q_target)
    # q_error = q_target * conjugate(q_current)
    x1, y1, z1, w1 = qt
    x2, y2, z2, w2 = (-qc[0], -qc[1], -qc[2], qc[3])
    qe = (
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    )
    if qe[3] < 0.0:
        qe = tuple(-x for x in qe)
    sn = norm(qe[:3])
    if sn < 1e-10:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(sn, clamp(qe[3], -1.0, 1.0))
    return vmul(qe[:3], angle/sn)


class OpenArmXCSVServo(OpenArmXCSVCircle):
    def __init__(self):
        super().__init__()
        self.declare_parameter("path_speed", 0.010)          # m/s; start conservatively
        self.declare_parameter("control_rate", 100.0)        # Hz
        self.declare_parameter("position_gain", 2.0)         # 1/s
        self.declare_parameter("orientation_gain", 2.0)      # 1/s
        self.declare_parameter("joint_limit_soft_margin", 0.25)  # rad
        self.declare_parameter("joint_limit_hard_margin", 0.08)  # rad
        self.declare_parameter("orientation_relax_min_scale", 0.15)
        self.declare_parameter("max_orientation_deviation_deg", 8.0)
        self.declare_parameter("max_correction_speed", 0.020)
        self.declare_parameter("max_angular_speed", 0.50)    # rad/s
        self.declare_parameter("path_acceleration", 0.03)     # m/s^2
        self.declare_parameter("endpoint_tolerance", 0.002)   # m
        self.declare_parameter("orientation_tolerance_deg", 2.0)
        self.declare_parameter("servo_topic", "/servo_node/delta_twist_cmds")
        self.path_speed = float(self.get_parameter("path_speed").value)
        self.period = 1.0 / float(self.get_parameter("control_rate").value)
        self.kp = float(self.get_parameter("position_gain").value)
        self.kr = float(self.get_parameter("orientation_gain").value)
        self.joint_soft_margin = float(self.get_parameter("joint_limit_soft_margin").value)
        self.joint_hard_margin = float(self.get_parameter("joint_limit_hard_margin").value)
        self.orientation_relax_min = float(self.get_parameter("orientation_relax_min_scale").value)
        self.max_orientation_deviation = math.radians(
            float(self.get_parameter("max_orientation_deviation_deg").value))
        if not (0.0 < self.joint_hard_margin < self.joint_soft_margin):
            raise ValueError("joint_limit margins must satisfy 0 < hard < soft")
        self._joint_positions = {}
        self._joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10)
        self.max_correction = float(self.get_parameter("max_correction_speed").value)
        self.max_angular = float(self.get_parameter("max_angular_speed").value)
        self.path_accel = float(self.get_parameter("path_acceleration").value)
        self.endpoint_tol = float(self.get_parameter("endpoint_tolerance").value)
        self.orientation_tol = math.radians(
            float(self.get_parameter("orientation_tolerance_deg").value))
        topic = str(self.get_parameter("servo_topic").value)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE)
        self.twist_pub = self.create_publisher(TwistStamped, topic, qos)
        # Jazzy Servo starts with CommandType::UNSET. Explicitly select TWIST
        # through Servo's switch_command_type service before publishing commands.
        self.command_type_client = self.create_client(
            ServoCommandType, "/servo_node/switch_command_type")
        self._last_log = 0.0

    def load_csv_groups(self, filename):
        """Load geometry only. The CSV 't' column is deliberately not read."""
        if not os.path.isfile(filename):
            raise FileNotFoundError(f"CSV file not found: {filename}")
        required = ("x", "y", "z", "qx", "qy", "qz", "qw", "group_id")
        groups = OrderedDict()
        with open(filename, "r", newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames is None:
                raise ValueError("CSV file has no header")
            missing = [key for key in required if key not in reader.fieldnames]
            if missing:
                raise ValueError("Missing CSV columns: " + ", ".join(missing))
            for row_number, row in enumerate(reader, start=2):
                group_id = (row.get("group_id") or "").strip()
                if not group_id:
                    raise ValueError(f"Empty group_id at CSV row {row_number}")
                values = {
                    key: self.parse_finite_float(
                        (row.get(key) or "").strip(), key, row_number)
                    for key in ("x", "y", "z", "qx", "qy", "qz", "qw")
                }
                q = self.normalize_quaternion(
                    (values["qx"], values["qy"], values["qz"], values["qw"]))
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = (
                    values["x"], values["y"], values["z"])
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
                groups.setdefault(group_id, []).append(pose)

        if not groups:
            raise ValueError("CSV contains no waypoints")
        for group_id, points in groups.items():
            if len(points) < 2:
                raise ValueError(f"Group {group_id} needs at least 2 points")
            for i in range(1, len(points)):
                distance = norm(vsub(xyz(points[i]), xyz(points[i-1])))
                if distance > self.max_csv_jump:
                    raise ValueError(
                        f"Large waypoint jump in group {group_id}: "
                        f"point {i-1}->{i}, {distance:.4f} m")
        return groups, []

    def _joint_state_callback(self, msg):
        self._joint_positions = dict(zip(msg.name, msg.position))

    def joint_limit_orientation_scale(self):
        """Soften orientation tracking near the known left-arm joint limits.

        TCP translation remains the primary task. Orientation is preserved
        whenever joint clearance permits, then softened as a bounded fallback.
        """
        limits = {
            "openarmx_left_joint2": (-3.2707963268, 0.1292036732),
            "openarmx_left_joint4": (0.0, 1.8),
        }
        margins = []
        for name, (lower, upper) in limits.items():
            value = self._joint_positions.get(name)
            if value is None:
                return 1.0
            margins.append(min(value - lower, upper - value))
        clearance = min(margins)
        if clearance >= self.joint_soft_margin:
            return 1.0
        if clearance <= self.joint_hard_margin:
            return self.orientation_relax_min
        u = ((clearance - self.joint_hard_margin) /
             (self.joint_soft_margin - self.joint_hard_margin))
        return self.orientation_relax_min + u * (1.0 - self.orientation_relax_min)

    def current_pose_now(self):
        tf = self.tf_buffer.lookup_transform(
            self.base_frame, self.tcp_link, rclpy.time.Time(),
            timeout=Duration(seconds=0.03))
        return self.transform_to_pose(tf)

    @staticmethod
    def build_path(waypoints):
        """Build an arc-length lookup table from the CSV polyline; CSV t is ignored."""
        samples = []
        cumulative = 0.0
        for i in range(len(waypoints)-1):
            p0, p1 = xyz(waypoints[i]), xyz(waypoints[i+1])
            distance = norm(vsub(p1, p0))
            if distance < 1e-8:
                continue
            q0, q1 = quat(waypoints[i]), quat(waypoints[i+1])
            if not samples:
                samples.append((0.0, p0, q0))
            cumulative += distance
            samples.append((cumulative, p1, q1))
        if len(samples) < 2 or cumulative < 1e-6:
            raise ValueError("Group path has no usable translational length")
        return samples, cumulative

    @staticmethod
    def sample_path(samples, s):
        s = clamp(s, 0.0, samples[-1][0])
        lo, hi = 0, len(samples)-1
        while lo + 1 < hi:
            mid = (lo + hi)//2
            if samples[mid][0] <= s:
                lo = mid
            else:
                hi = mid
        a, b = samples[lo], samples[hi]
        ds = b[0] - a[0]
        u = 0.0 if ds <= 1e-12 else (s-a[0])/ds
        pos = vadd(a[1], vmul(vsub(b[1], a[1]), u))
        q = slerp(a[2], b[2], u)
        tangent = unit(vsub(b[1], a[1]))
        return pos, q, tangent

    def publish_twist(self, linear=(0.0, 0.0, 0.0),
                      angular=(0.0, 0.0, 0.0)):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = linear
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = angular
        self.twist_pub.publish(msg)

    def track_group(self, group_id, waypoints):
        samples, total_length = self.build_path(waypoints)
        self.get_logger().info(
            f"[SERVO] group={group_id}, length={total_length:.4f} m, "
            f"requested path speed={self.path_speed:.4f} m/s")
        s = 0.0
        speed = 0.0
        last = time.monotonic()
        started = time.monotonic()
        final_q = samples[-1][2]
        final_p = samples[-1][1]
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            dt = clamp(now-last, 0.001, 0.05)
            last = now
            try:
                actual = self.current_pose_now()
            except Exception as exc:
                self.publish_twist()
                self.get_logger().error(f"TF lost during Servo tracking: {exc}")
                return False

            actual_p = xyz(actual)
            remaining = max(0.0, total_length-s)
            # Smooth stop at the end while holding requested speed on the main path.
            target_speed = min(self.path_speed,
                               math.sqrt(max(0.0, 2.0*self.path_accel*remaining)))
            speed += clamp(target_speed-speed,
                           -self.path_accel*dt, self.path_accel*dt)
            s = min(total_length, s + speed*dt)
            if total_length-s <= self.endpoint_tol*0.25:
                s = total_length
                speed = 0.0

            desired_p, desired_q, tangent = self.sample_path(samples, s)
            error = vsub(desired_p, actual_p)
            # Only cross-track correction is added: it does not alter path progress.
            along_error = dot(error, tangent)
            cross_error = vsub(error, vmul(tangent, along_error))
            # At the endpoint, allow along-track correction too so residual
            # stopping error can converge instead of timing out beside the target.
            if s >= total_length-1e-5:
                correction = vmul(error, self.kp)
            else:
                correction = vmul(cross_error, self.kp)
            cn = norm(correction)
            if cn > self.max_correction:
                correction = vmul(correction, self.max_correction/cn)
            linear = vadd(vmul(tangent, speed), correction)

            rot_error = quaternion_error_vector(quat(actual), desired_q)
            orientation_scale = self.joint_limit_orientation_scale()
            angular = vmul(rot_error, self.kr * orientation_scale)
            # Never silently sacrifice the TCP attitude: stop if the bounded
            # joint-limit fallback would exceed the configured orientation band.
            if norm(rot_error) > self.max_orientation_deviation:
                self.publish_twist()
                self.get_logger().error(
                    "[SERVO] Orientation deviation exceeded "
                    f"{math.degrees(self.max_orientation_deviation):.1f} deg; "
                    "stopping rather than drifting farther from the CSV pose.")
                return False
            an = norm(angular)
            if an > self.max_angular:
                angular = vmul(angular, self.max_angular/an)

            self.publish_twist(linear, angular)

            pos_end_error = norm(vsub(final_p, actual_p))
            ori_end_error = norm(quaternion_error_vector(quat(actual), final_q))
            if s >= total_length-1e-5 and pos_end_error <= self.endpoint_tol \
                    and ori_end_error <= self.orientation_tol:
                self.publish_twist()
                self.get_logger().info(
                    f"[SERVO] group {group_id} complete; "
                    f"endpoint error={pos_end_error*1000:.2f} mm, "
                    f"elapsed={time.monotonic()-started:.2f}s")
                return True

            if now-self._last_log > 1.0:
                self._last_log = now
                self.get_logger().info(
                    f"[SERVO] {group_id}: s={s:.3f}/{total_length:.3f} m, "
                    f"speed={speed:.4f} m/s, cross_track={norm(cross_error)*1000:.2f} mm, "
                    f"orientation_scale={orientation_scale:.2f}")

            if time.monotonic()-started > max(60.0, total_length/max(self.path_speed, 1e-4)*5.0):
                self.publish_twist()
                self.get_logger().error(f"[SERVO] group {group_id} timed out")
                return False
            time.sleep(max(0.0, self.period-(time.monotonic()-now)))

        self.publish_twist()
        return False

    def run(self):
        self.get_logger().info("Starting CSV TCP path with MoveIt Servo tracking")
        if self.path_speed <= 0.0:
            raise ValueError("path_speed must be > 0")
        self.get_logger().info("Waiting for MoveIt Servo command-type service...")
        service_wait_until = time.monotonic() + 20.0
        while rclpy.ok() and not self.command_type_client.wait_for_service(timeout_sec=0.2):
            if time.monotonic() >= service_wait_until:
                self.get_logger().error(
                    "MoveIt Servo service /servo_node/switch_command_type is unavailable. "
                    "Check that servo_left.launch.py is running and the node name is servo_node.")
                return False
            rclpy.spin_once(self, timeout_sec=0.0)

        request = ServoCommandType.Request()
        request.command_type = 1  # moveit_servo::CommandType::TWIST
        future = self.command_type_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None or not future.result().success:
            self.get_logger().error(
                "MoveIt Servo rejected TWIST command mode; refusing to publish path commands.")
            return False
        self.get_logger().info("MoveIt Servo command type set to TWIST.")

        self.get_logger().info("Waiting for MoveIt Servo command subscriber...")
        wait_until = time.monotonic() + 15.0
        while rclpy.ok() and self.twist_pub.get_subscription_count() == 0:
            if time.monotonic() >= wait_until:
                self.get_logger().error(
                    "No Servo subscriber on the configured Twist topic. "
                    "Start servo_left.launch.py first.")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        initial_pose = self.get_current_tcp_pose()
        if initial_pose is None:
            self.get_logger().error("Cannot read initial TCP pose")
            return False
        groups, _metadata = self.load_csv_groups(self.csv_file)
        self.print_csv_summary(groups)
        items = list(groups.items())

        first_id, first_points = items[0]
        self.compare_initial_tcp_pose(first_points[0])
        if not self.move_to_pose(first_points[0], f"Initial approach to group {first_id}"):
            return False
        if not self.verify_pose(first_points[0], "Initial TCP approach"):
            return False

        for index, (group_id, points) in enumerate(items):
            if not self.track_group(group_id, points):
                return False
            if index < len(items)-1:
                next_id, next_points = items[index+1]
                if not self.move_to_pose(
                    next_points[0], f"MoveGroup transition {group_id} -> {next_id}"):
                    return False
                if not self.verify_pose(next_points[0], f"Group {next_id} start"):
                    return False

        self.publish_twist()
        self.get_logger().info("All CSV groups tracked successfully.")
        return True


def main():
    rclpy.init()
    node = OpenArmXCSVServo()
    try:
        ok = node.run()
        if not ok:
            raise RuntimeError("CSV Servo path execution failed")
    except KeyboardInterrupt:
        node.publish_twist()
    except Exception as exc:
        node.get_logger().error(f"Fatal error: {exc}")
        node.publish_twist()
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
