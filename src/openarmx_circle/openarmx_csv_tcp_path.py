#!/usr/bin/env python3

import csv
import math
import os
import traceback
import time
from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient

import tf2_ros

from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
    RobotState,
)


class OpenArmXCSVCircle(Node):

    def __init__(self):
        super().__init__('openarmx_csv_group_painting')

        # CSV의 pose를 TCP(openarmx_left_hand_tcp)의 목표 pose로 직접 사용.
        # 전제: CSV의 좌표계가 base_frame(world)이고 CSV 기준점이
        # 실제 openarmx_left_hand_tcp와 일치해야 함.
        self.base_frame = 'world'
        self.tcp_link = 'openarmx_left_hand_tcp'
        self.group_name = 'left_arm'

        self.expected_joint_names = [
            'openarmx_left_joint1',
            'openarmx_left_joint2',
            'openarmx_left_joint3',
            'openarmx_left_joint4',
            'openarmx_left_joint5',
            'openarmx_left_joint6',
            'openarmx_left_joint7',
        ]

        default_csv = os.path.expanduser(
            '~/Work/openarmx_painting_ros2/src/openarmx_test/84.csv'
        )
        self.csv_file = os.environ.get('OPENARMX_CSV', default_csv)
        self.max_csv_jump = 0.50

        self.velocity_scale = 0.05 # 0.20
        self.acceleration_scale = 0.025 # 0.10
        self.planning_time = 20.0
        self.planning_attempts = 10

        self.approach_position_tolerance = 0.005
        self.approach_orientation_tolerance = 0.02
        self.verify_position_tolerance = 0.02 # 0.02
        self.verify_orientation_tolerance = math.radians(5.0)

        self.max_step = 0.0025
        self.jump_threshold = 0.0
        self.minimum_fraction = 0.999

        self.tf_timeout = 20.0
        self.stable_samples_required = 5
        self.stable_position_tolerance = 0.0005
        self.stable_orientation_tolerance = math.radians(0.5)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Live joint feedback used for 5 Hz actual-vs-planned diagnostics.
        self.latest_joint_positions = {}
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 20
        )
        self.joint_limits = {
            'openarmx_left_joint1': (-3.344396, 0.905604),
            'openarmx_left_joint2': (-3.2707963268, 0.1292036732),
            'openarmx_left_joint3': (-1.57, 1.57),
            'openarmx_left_joint4': (0.0, 1.8),
            'openarmx_left_joint5': (-1.5, 1.5),
            'openarmx_left_joint6': (-0.75, 0.75),
            'openarmx_left_joint7': (-1.4, 1.4),
        }

        self.move_group_client = ActionClient(
            self, MoveGroup, '/move_action'
        )
        self.cartesian_client = self.create_client(
            GetCartesianPath, '/compute_cartesian_path'
        )
        self.execute_client = ActionClient(
            self, ExecuteTrajectory, '/execute_trajectory'
        )

        self.get_logger().info(
            f'Initialized. CSV target link: {self.tcp_link}'
        )

    # ------------------------------------------------------
    # Quaternion / pose utilities
    # ------------------------------------------------------

    @staticmethod
    def normalize_quaternion(q):
        norm = math.sqrt(sum(v * v for v in q))
        if norm < 1e-12:
            raise ValueError('Invalid quaternion: norm is zero.')
        return tuple(v / norm for v in q)

    @staticmethod
    def quaternion_difference(q1, q2):
        dot = (
            q1.x * q2.x + q1.y * q2.y +
            q1.z * q2.z + q1.w * q2.w
        )
        dot = max(-1.0, min(1.0, abs(dot)))
        return 2.0 * math.acos(dot)

    @staticmethod
    def copy_pose(pose):
        result = Pose()
        result.position.x = pose.position.x
        result.position.y = pose.position.y
        result.position.z = pose.position.z
        result.orientation.x = pose.orientation.x
        result.orientation.y = pose.orientation.y
        result.orientation.z = pose.orientation.z
        result.orientation.w = pose.orientation.w
        return result

    @staticmethod
    def transform_to_pose(transform):
        pose = Pose()
        pose.position.x = transform.transform.translation.x
        pose.position.y = transform.transform.translation.y
        pose.position.z = transform.transform.translation.z
        pose.orientation.x = transform.transform.rotation.x
        pose.orientation.y = transform.transform.rotation.y
        pose.orientation.z = transform.transform.rotation.z
        pose.orientation.w = transform.transform.rotation.w
        return pose

    # ------------------------------------------------------
    # TF: stable current TCP pose
    # ------------------------------------------------------

    def get_current_tcp_pose(self):
        start_time = time.time()
        previous_pose = None
        stable_count = 0

        while rclpy.ok():
            if time.time() - start_time > self.tf_timeout:
                self.get_logger().error(
                    f'Timed out waiting for stable pose of {self.tcp_link}.'
                )
                return None

            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame, self.tcp_link, Time()
                )
                current_pose = self.transform_to_pose(transform)

                if previous_pose is None:
                    previous_pose = current_pose
                    stable_count = 1
                else:
                    dx = current_pose.position.x - previous_pose.position.x
                    dy = current_pose.position.y - previous_pose.position.y
                    dz = current_pose.position.z - previous_pose.position.z
                    position_error = math.sqrt(dx*dx + dy*dy + dz*dz)
                    orientation_error = self.quaternion_difference(
                        current_pose.orientation, previous_pose.orientation
                    )

                    if (
                        position_error <= self.stable_position_tolerance
                        and orientation_error <= self.stable_orientation_tolerance
                    ):
                        stable_count += 1
                    else:
                        stable_count = 0
                    previous_pose = current_pose

                if stable_count >= self.stable_samples_required:
                    return current_pose

            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ):
                pass

            rclpy.spin_once(self, timeout_sec=0.05)

        return None

    # ------------------------------------------------------
    # CSV loading and validation
    # ------------------------------------------------------

    @staticmethod
    def get_csv_value(row, key):
        value = row.get(key)
        if value is None or value.strip() == '':
            raise ValueError(f'Missing or empty CSV value: {key}')
        return value.strip()

    @staticmethod
    def parse_finite_float(value, column_name, row_number):
        try:
            result = float(value)
        except (TypeError, ValueError):
            raise ValueError(
                f'Invalid number at CSV row {row_number}, '
                f'column {column_name}: {value}'
            )
        if not math.isfinite(result):
            raise ValueError(
                f'Non-finite number at CSV row {row_number}, '
                f'column {column_name}: {value}'
            )
        return result

    def load_csv_groups(self, filename):
        if not os.path.isfile(filename):
            raise FileNotFoundError(f'CSV file not found: {filename}')

        required_columns = [
            't', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'group_id'
        ]
        groups = OrderedDict()
        metadata = []

        with open(filename, 'r', newline='', encoding='utf-8-sig') as csvfile:
            reader = csv.DictReader(csvfile)
            if reader.fieldnames is None:
                raise ValueError('CSV file has no header.')

            missing = [c for c in required_columns if c not in reader.fieldnames]
            if missing:
                raise ValueError('Missing CSV columns: ' + ', '.join(missing))

            for row_number, row in enumerate(reader, start=2):
                group_id = self.get_csv_value(row, 'group_id')
                groups.setdefault(group_id, [])

                values = {
                    key: self.parse_finite_float(
                        self.get_csv_value(row, key), key, row_number
                    )
                    for key in ('t', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
                }

                q = self.normalize_quaternion((
                    values['qx'], values['qy'], values['qz'], values['qw']
                ))

                pose = Pose()
                pose.position.x = values['x']
                pose.position.y = values['y']
                pose.position.z = values['z']
                pose.orientation.x = q[0]
                pose.orientation.y = q[1]
                pose.orientation.z = q[2]
                pose.orientation.w = q[3]

                # 오프셋 변환 없이 CSV pose를 TCP pose로 그대로 저장.
                groups[group_id].append(pose)
                metadata.append({
                    'row': row_number,
                    't': values['t'],
                    'group_id': group_id,
                })

        if not groups:
            raise ValueError('CSV contains no waypoints.')

        for group_id, waypoints in groups.items():
            if len(waypoints) < 2:
                raise ValueError(
                    f'Group {group_id} has only {len(waypoints)} waypoint(s); '
                    'each group needs at least 2.'
                )

            for i in range(1, len(waypoints)):
                p1 = waypoints[i - 1].position
                p2 = waypoints[i].position
                dx = p2.x - p1.x
                dy = p2.y - p1.y
                dz = p2.z - p1.z
                distance = math.sqrt(dx*dx + dy*dy + dz*dz)

                if distance > self.max_csv_jump:
                    raise ValueError(
                        f'Large waypoint jump inside group {group_id}: '
                        f'waypoint {i-1} -> {i}, distance={distance:.4f} m'
                    )

        return groups, metadata

    def print_csv_summary(self, groups):
        total = sum(len(points) for points in groups.values())
        self.get_logger().info('==========================================')
        self.get_logger().info(f'CSV file: {self.csv_file}')
        self.get_logger().info(f'Target link: {self.tcp_link}')
        self.get_logger().info(f'Total groups: {len(groups)}')
        self.get_logger().info(f'Total waypoints: {total}')

        for group_id, points in groups.items():
            first = points[0].position
            last = points[-1].position
            self.get_logger().info(
                f'Group {group_id}: {len(points)} waypoints; '
                f'start=({first.x:.4f}, {first.y:.4f}, {first.z:.4f}), '
                f'end=({last.x:.4f}, {last.y:.4f}, {last.z:.4f})'
            )
        self.get_logger().info('==========================================')

    # ------------------------------------------------------
    # Trajectory diagnostics
    # ------------------------------------------------------

    def print_trajectory_diagnostics(self, trajectory, label):
        jt = trajectory.joint_trajectory
        if not jt.points:
            self.get_logger().error(f'{label}: trajectory has no points.')
            return False

        joint_names = list(jt.joint_names)
        if joint_names != self.expected_joint_names:
            self.get_logger().error(
                f'{label}: unexpected joint names: {joint_names}'
            )
            return False

        previous_time = -1.0
        for index, point in enumerate(jt.points):
            if len(point.positions) != len(joint_names):
                self.get_logger().error(
                    f'{label}: invalid positions length at point {index}.'
                )
                return False
            if point.velocities and len(point.velocities) != len(joint_names):
                self.get_logger().error(
                    f'{label}: invalid velocities length at point {index}.'
                )
                return False

            current_time = (
                point.time_from_start.sec +
                point.time_from_start.nanosec * 1e-9
            )
            if current_time <= previous_time:
                self.get_logger().error(
                    f'{label}: non-increasing trajectory time at point {index}.'
                )
                return False
            previous_time = current_time

        self.get_logger().info(
            f'{label}: trajectory validation passed '
            f'({len(jt.points)} points).'
        )
        return True

    # ------------------------------------------------------
    # MoveGroup pose-goal planning
    # ------------------------------------------------------

    def compute_pose_goal_plan(self, target_pose, label):
        self.get_logger().info(f'Planning TCP pose goal: {label}')

        if not self.move_group_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('/move_action server is unavailable.')
            return None

        goal = MoveGroup.Goal()
        goal.request.group_name = self.group_name
        goal.request.num_planning_attempts = self.planning_attempts
        goal.request.allowed_planning_time = self.planning_time
        goal.request.max_velocity_scaling_factor = self.velocity_scale
        goal.request.max_acceleration_scaling_factor = self.acceleration_scale
        goal.request.start_state = RobotState()
        goal.request.start_state.is_diff = True

        constraints = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = self.tcp_link
        pc.weight = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [self.approach_position_tolerance]

        sphere_pose = Pose()
        sphere_pose.position.x = target_pose.position.x
        sphere_pose.position.y = target_pose.position.y
        sphere_pose.position.z = target_pose.position.z
        sphere_pose.orientation.w = 1.0

        volume = BoundingVolume()
        volume.primitives.append(sphere)
        volume.primitive_poses.append(sphere_pose)
        pc.constraint_region = volume
        constraints.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = self.base_frame
        oc.link_name = self.tcp_link
        oc.orientation = target_pose.orientation
        oc.absolute_x_axis_tolerance = self.approach_orientation_tolerance
        oc.absolute_y_axis_tolerance = self.approach_orientation_tolerance
        oc.absolute_z_axis_tolerance = self.approach_orientation_tolerance
        # oc.absolute_x_axis_tolerance = 3.14

        # oc.absolute_y_axis_tolerance = 3.14

        # oc.absolute_z_axis_tolerance = 3.14
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False

        send_future = self.move_group_client.send_goal_async(goal)

        start_time = time.time()

        rclpy.spin_until_future_complete(
            self, send_future, timeout_sec=30.0
        )

        goal_wait_time = time.time() - start_time

        print("Goal response wait:", goal_wait_time)

        if not send_future.done():
            self.get_logger().error(
                f'{label}: goal submission timed out.'
            )
            return None

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                f'{label}: MoveGroup goal rejected.'
            )
            return None

        result_future = goal_handle.get_result_async()

        result_start = time.time()

        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=60.0
        )

        planning_wait_time = time.time() - result_start

        print("Planning result wait:", planning_wait_time)
        if not result_future.done():
            self.get_logger().error(f'{label}: planning timed out.')
            return None
        result = result_future.result()

        print("\n========== MOVEIT DEBUG ==========")
        print("Action status:", result.status)

        moveit_result = result.result

        print("MoveIt error code:",
            moveit_result.error_code.val)

        print("MoveIt error object:",
            moveit_result.error_code)

        print("Planning time:",
            moveit_result.planning_time)

        print("Trajectory joint names:",
            moveit_result.planned_trajectory.joint_trajectory.joint_names)

        print("Trajectory points:",
            len(moveit_result.planned_trajectory.joint_trajectory.points))

        print("==================================\n")

        if moveit_result.error_code.val != 1:
            self.get_logger().error(
                f'{label}: planning failed; '
                f'error={moveit_result.error_code.val}'
            )
            return None

        trajectory = moveit_result.planned_trajectory
        if not self.print_trajectory_diagnostics(trajectory, label):
            return None
        return trajectory

    # ------------------------------------------------------
    # Cartesian path planning
    # ------------------------------------------------------

    def compute_cartesian_path(self, waypoints, label):
        self.get_logger().info(f'Computing Cartesian TCP path: {label}')

        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                '/compute_cartesian_path service unavailable.'
            )
            return None

        request = GetCartesianPath.Request()
        request.header.frame_id = self.base_frame
        request.header.stamp = self.get_clock().now().to_msg()
        request.start_state = RobotState()
        request.start_state.is_diff = True
        request.group_name = self.group_name
        request.link_name = self.tcp_link
        request.waypoints = [self.copy_pose(p) for p in waypoints]
        request.max_step = self.max_step
        request.jump_threshold = self.jump_threshold
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = self.velocity_scale
        request.max_acceleration_scaling_factor = self.acceleration_scale

        future = self.cartesian_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        if not future.done():
            self.get_logger().error(f'{label}: Cartesian request timed out.')
            return None

        response = future.result()
        if response is None:
            self.get_logger().error(f'{label}: no Cartesian response.')
            return None
        if response.error_code.val != 1:
            self.get_logger().error(
                f'{label}: Cartesian planning failed; '
                f'error={response.error_code.val}'
            )
            return None

        fraction = response.fraction
        self.get_logger().info(f'{label}: Cartesian fraction={fraction:.4f}')
        if fraction < self.minimum_fraction:
            self.get_logger().error(
                f'{label}: fraction too low; required={self.minimum_fraction:.4f}, '
                f'actual={fraction:.4f}'
            )
            return None

        trajectory = response.solution
        if not self.print_trajectory_diagnostics(trajectory, label):
            return None
        return trajectory

    # ------------------------------------------------------
    # Live TCP tracking diagnostics
    # ------------------------------------------------------

    def get_tcp_pose_once(self):
        """Read the latest measured TCP pose from TF without waiting for stability."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, self.tcp_link, Time()
            )
            return self.transform_to_pose(transform)
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            return None

    @staticmethod
    def closest_point_on_tcp_path(actual_pose, reference_waypoints):
        """Project the measured TCP position onto the closest path segment."""
        if not reference_waypoints:
            return None

        actual = actual_pose.position
        if len(reference_waypoints) == 1:
            return reference_waypoints[0]

        best_distance_sq = float('inf')
        best_point = None

        for start, end in zip(reference_waypoints[:-1], reference_waypoints[1:]):
            a = start.position
            b = end.position
            vx = b.x - a.x
            vy = b.y - a.y
            vz = b.z - a.z
            length_sq = vx*vx + vy*vy + vz*vz

            if length_sq < 1e-16:
                ratio = 0.0
            else:
                ratio = (
                    (actual.x - a.x) * vx +
                    (actual.y - a.y) * vy +
                    (actual.z - a.z) * vz
                ) / length_sq
                ratio = max(0.0, min(1.0, ratio))

            point = Pose()
            point.position.x = a.x + ratio * vx
            point.position.y = a.y + ratio * vy
            point.position.z = a.z + ratio * vz

            # Keep the start orientation for this segment; position tracking
            # error is the primary live diagnostic.
            point.orientation = start.orientation

            dx = actual.x - point.position.x
            dy = actual.y - point.position.y
            dz = actual.z - point.position.z
            distance_sq = dx*dx + dy*dy + dz*dz

            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                best_point = point

        return best_point

    def joint_state_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.expected_joint_names:
                self.latest_joint_positions[name] = position

    @staticmethod
    def trajectory_time_seconds(point):
        return (
            point.time_from_start.sec
            + point.time_from_start.nanosec * 1e-9
        )

    def get_trajectory_target_at(self, trajectory, elapsed):
        """Linearly interpolate the planned joint target at elapsed seconds."""
        jt = trajectory.joint_trajectory
        points = jt.points
        if not points:
            return None

        names = list(jt.joint_names)
        if elapsed <= self.trajectory_time_seconds(points[0]):
            return dict(zip(names, points[0].positions))

        for p0, p1 in zip(points[:-1], points[1:]):
            t0 = self.trajectory_time_seconds(p0)
            t1 = self.trajectory_time_seconds(p1)
            if elapsed <= t1:
                if t1 <= t0:
                    return dict(zip(names, p1.positions))
                ratio = max(0.0, min(1.0, (elapsed - t0) / (t1 - t0)))
                return {
                    name: a + ratio * (b - a)
                    for name, a, b in zip(names, p0.positions, p1.positions)
                }

        return dict(zip(names, points[-1].positions))

    def log_joint_tracking(self, label, trajectory, elapsed):
        target = self.get_trajectory_target_at(trajectory, elapsed)
        if target is None:
            self.get_logger().warning(
                f'[{label}] Joint diagnostic unavailable: empty trajectory.'
            )
            return

        missing = [
            name for name in self.expected_joint_names
            if name not in self.latest_joint_positions
        ]
        if missing:
            self.get_logger().warning(
                f'[{label}] Waiting for /joint_states: {", ".join(missing)}'
            )
            return

        lines = [
            f'[{label}] JOINT TRACKING t={elapsed:.2f}s '
            '(actual / target / error / lower..upper; deg)'
        ]
        for name in self.expected_joint_names:
            actual = self.latest_joint_positions[name]
            desired = target.get(name)
            if desired is None:
                lines.append(f'  {name}: target missing from trajectory')
                continue

            error = desired - actual
            lower, upper = self.joint_limits[name]
            within_limits = lower <= actual <= upper and lower <= desired <= upper
            state = 'OK' if within_limits else 'LIMIT!'
            short_name = name.rsplit('_', 1)[-1]
            lines.append(
                f'  {short_name}: actual={math.degrees(actual):+7.2f} '
                f'target={math.degrees(desired):+7.2f} '
                f'err={math.degrees(error):+7.2f} | '
                f'lim=[{math.degrees(lower):+7.2f},'
                f'{math.degrees(upper):+7.2f}] {state}'
            )

        self.get_logger().info('\\n'.join(lines))

    def log_tcp_tracking(self, label, reference_waypoints, elapsed):
        actual_pose = self.get_tcp_pose_once()
        if actual_pose is None:
            self.get_logger().warning(
                f'[{label}] t={elapsed:.2f}s TCP TF unavailable; '
                'cannot calculate live position error.'
            )
            return

        reference_pose = self.closest_point_on_tcp_path(
            actual_pose, reference_waypoints
        )
        if reference_pose is None:
            self.get_logger().warning(
                f'[{label}] t={elapsed:.2f}s no TCP reference path supplied.'
            )
            return

        ax = actual_pose.position.x
        ay = actual_pose.position.y
        az = actual_pose.position.z
        rx = reference_pose.position.x
        ry = reference_pose.position.y
        rz = reference_pose.position.z

        dx = ax - rx
        dy = ay - ry
        dz = az - rz
        error_mm = math.sqrt(dx*dx + dy*dy + dz*dz) * 1000.0

        self.get_logger().info(
            f'[{label}] t={elapsed:.2f}s '
            f'ACTUAL TCP=({ax:.4f}, {ay:.4f}, {az:.4f}) m | '
            f'REF TCP=({rx:.4f}, {ry:.4f}, {rz:.4f}) m | '
            f'ERROR=({dx*1000.0:+.1f}, {dy*1000.0:+.1f}, '
            f'{dz*1000.0:+.1f}) mm | '
            f'POSITION ERROR={error_mm:.1f} mm'
        )

    # ------------------------------------------------------
    # Execute trajectory
    # ------------------------------------------------------

    def execute_trajectory(
        self, trajectory, label, reference_waypoints=None
    ):
        self.get_logger().info(f'Executing trajectory: {label}')

        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('/execute_trajectory server unavailable.')
            return False
        if not self.print_trajectory_diagnostics(trajectory, label):
            return False

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=30.0)
        if not send_future.done():
            self.get_logger().error(
                f'{label}: execution goal submission timed out.'
            )
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'{label}: execution rejected.')
            return False

        result_future = goal_handle.get_result_async()

        # Monitor measured TCP pose while the controller is executing.
        # 0.2 s interval = 5 Hz log rate.
        if reference_waypoints is None:
            reference_waypoints = []

        execution_start = time.monotonic()
        next_log_time = execution_start
        execution_deadline = execution_start + 180.0

        while rclpy.ok() and not result_future.done():
            now = time.monotonic()
            if now >= execution_deadline:
                self.get_logger().error(f'{label}: execution timed out.')
                return False

            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()

            if now >= next_log_time:
                elapsed = now - execution_start
                self.log_tcp_tracking(
                    label, reference_waypoints, elapsed
                )
                self.log_joint_tracking(label, trajectory, elapsed)
                next_log_time = now + 0.2

        if not result_future.done():
            self.get_logger().error(
                f'{label}: execution interrupted before result was received.'
            )
            return False

        result = result_future.result().result
        if result.error_code.val != 1:
            self.get_logger().error(
                f'{label}: execution failed; error={result.error_code.val}'
            )
            return False

        self.get_logger().info(f'{label}: execution completed.')
        return True

    def move_to_pose(self, target_pose, label):
        trajectory = self.compute_pose_goal_plan(target_pose, label)
        if trajectory is None:
            return False
        return self.execute_trajectory(
            trajectory, label, reference_waypoints=[target_pose]
        )

    # ------------------------------------------------------
    # Verify actual TCP pose
    # ------------------------------------------------------

    def verify_pose(self, target_pose, label):
        self.get_logger().info(f'Verifying TCP pose: {label}')
        current_pose = self.get_current_tcp_pose()
        if current_pose is None:
            self.get_logger().error(
                f'{label}: could not obtain current TCP pose.'
            )
            return False

        dx = current_pose.position.x - target_pose.position.x
        dy = current_pose.position.y - target_pose.position.y
        dz = current_pose.position.z - target_pose.position.z
        position_error = math.sqrt(dx*dx + dy*dy + dz*dz)
        orientation_error = self.quaternion_difference(
            current_pose.orientation, target_pose.orientation
        )

        self.get_logger().info(
            f'{label}: position error={position_error * 1000.0:.2f} mm'
        )
        self.get_logger().info(
            f'{label}: orientation error={math.degrees(orientation_error):.3f} deg'
        )

        if position_error > self.verify_position_tolerance:
            self.get_logger().error(f'{label}: position verification failed.')
            return False
        if orientation_error > self.verify_orientation_tolerance:
            self.get_logger().error(
                f'{label}: orientation verification failed.'
            )
            return False

        self.get_logger().info(f'{label}: pose verification passed.')
        return True

    
    def compare_initial_tcp_pose(self, target_pose):
        """Compare current TCP pose with the first CSV target before motion."""
        import math

        from tf2_ros import Time
        from geometry_msgs.msg import TransformStamped

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tcp_link,
                Time()
            )

            current = transform.transform

            # Current TCP position
            cx = current.translation.x
            cy = current.translation.y
            cz = current.translation.z

            # Current TCP orientation
            cq = current.rotation

            # Target TCP pose from first CSV waypoint
            tx = target_pose.position.x
            ty = target_pose.position.y
            tz = target_pose.position.z

            tq = target_pose.orientation

            # Position error
            position_error = math.sqrt(
                (tx - cx) ** 2 +
                (ty - cy) ** 2 +
                (tz - cz) ** 2
            )

            # Quaternion angular error
            dot = abs(
                cq.x * tq.x +
                cq.y * tq.y +
                cq.z * tq.z +
                cq.w * tq.w
            )
            dot = max(-1.0, min(1.0, dot))
            orientation_error = 2.0 * math.acos(dot)

            self.get_logger().info("========== INITIAL TCP COMPARISON ==========")

            self.get_logger().info(
                f"Current TCP position: "
                f"({cx:.6f}, {cy:.6f}, {cz:.6f})"
            )

            self.get_logger().info(
                f"Target TCP position:  "
                f"({tx:.6f}, {ty:.6f}, {tz:.6f})"
            )

            self.get_logger().info(
                f"Initial position error: {position_error * 1000:.2f} mm"
            )

            self.get_logger().info(
                f"Current TCP quaternion: "
                f"({cq.x:.6f}, {cq.y:.6f}, {cq.z:.6f}, {cq.w:.6f})"
            )

            self.get_logger().info(
                f"Target TCP quaternion:  "
                f"({tq.x:.6f}, {tq.y:.6f}, {tq.z:.6f}, {tq.w:.6f})"
            )

            self.get_logger().info(
                f"Initial orientation error: "
                f"{math.degrees(orientation_error):.3f} deg"
            )

            self.get_logger().info("============================================")

        except Exception as e:
            self.get_logger().error(
                f"Initial TCP comparison failed: {str(e)}"
            )


    # ------------------------------------------------------
    # Main workflow
    # ------------------------------------------------------

    def run(self):
        self.get_logger().info('==========================================')
        self.get_logger().info('Starting OpenArmX CSV TCP Path')
        self.get_logger().info(f'Target link: {self.tcp_link}')
        self.get_logger().info('==========================================')

        # 초기 위치 역시 TCP 링크 기준으로 저장.
        self.get_logger().info('Waiting for initial stable TCP pose...')
        initial_pose = self.get_current_tcp_pose()
        if initial_pose is None:
            self.get_logger().error('Failed to read initial TCP pose.')
            return False

        try:
            csv_groups, metadata = self.load_csv_groups(self.csv_file)
        except Exception as error:
            self.get_logger().error(f'CSV loading failed: {error}')
            return False

        self.print_csv_summary(csv_groups)

        # 좌표 변환 없음: CSV pose 자체가 TCP 목표 pose.
        tcp_groups = csv_groups
        self.get_logger().info(
            'CSV waypoints will be sent directly as TCP target poses; '
            'no hand/tool offset is applied.'
        )

        group_items = list(tcp_groups.items())
        first_group_id, first_waypoints = group_items[0]
        first_pose = first_waypoints[0]
        self.compare_initial_tcp_pose(first_waypoints[0])
        self.get_logger().info(
            f'Approaching first TCP waypoint of group {first_group_id}.'
        )
        print("^"*50)
        if not self.move_to_pose(
            first_pose, f'Initial approach to group {first_group_id}'
        ):
            return False
        if not self.verify_pose(first_pose, 'Initial TCP approach'):
            return False

        for group_index, (group_id, waypoints) in enumerate(group_items):
            self.get_logger().info('==========================================')
            self.get_logger().info(
                f'Starting group {group_id} '
                f'({group_index + 1}/{len(group_items)})'
            )
            self.get_logger().info(f'Waypoints: {len(waypoints)}')

            trajectory = self.compute_cartesian_path(
                waypoints, f'Cartesian TCP group {group_id}'
            )
            if trajectory is None:
                self.get_logger().error(
                    f'Group {group_id}: Cartesian planning failed.'
                )
                return False

            if not self.execute_trajectory(
                trajectory,
                f'Cartesian TCP group {group_id}',
                reference_waypoints=waypoints,
            ):
                self.get_logger().error(
                    f'Group {group_id}: execution failed.'
                )
                return False

            if not self.verify_pose(
                waypoints[-1], f'Group {group_id} final TCP pose'
            ):
                return False

            self.get_logger().info(f'Group {group_id} completed.')

            if group_index < len(group_items) - 1:
                next_group_id, next_waypoints = group_items[group_index + 1]
                next_start = next_waypoints[0]

                self.get_logger().info(
                    f'Moving from group {group_id} to group {next_group_id} '
                    f'using MoveGroup (TCP target).'
                )
                if not self.move_to_pose(
                    next_start,
                    f'TCP transition {group_id} -> {next_group_id}'
                ):
                    return False
                if not self.verify_pose(
                    next_start, f'Group {next_group_id} start TCP pose'
                ):
                    return False

        self.get_logger().info('==========================================')
        self.get_logger().info(
            'All CSV groups completed. Returning to initial TCP pose.'
        )

        # if not self.move_to_pose(
        #     initial_pose, 'Return to initial TCP pose'
        # ):
        #     return False
        # if not self.verify_pose(
        #     initial_pose, 'Final initial TCP pose verification'
        # ):
        #     return False

        self.get_logger().info('==========================================')
        self.get_logger().info('CSV TCP PATH COMPLETED SUCCESSFULLY.')
        self.get_logger().info('Robot returned to its initial TCP pose.')
        self.get_logger().info('==========================================')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = OpenArmXCSVCircle()
        success = node.run()
        if success:
            node.get_logger().info('Program finished successfully.')
        else:
            node.get_logger().error(
                'Program stopped because an operation failed.'
            )

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning('Keyboard interrupt received.')
    except Exception as error:
        if node is not None:
            node.get_logger().error(f'Unexpected error: {error}')
        traceback.print_exc()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
