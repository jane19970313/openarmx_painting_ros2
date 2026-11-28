#!/usr/bin/env python3

import csv
import math
import os
import sys
import time
import traceback

from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient

import tf2_ros

from geometry_msgs.msg import Pose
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

        # --------------------------------------------------
        # Robot configuration
        # --------------------------------------------------

        self.base_frame = 'world'
        self.tcp_link = 'openarmx_left_hand'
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

        # Virtual Spray Tip -> Robot Hand offset
        #
        # CSV 좌표는 Virtual Spray Tip 기준 좌표이며,
        # MoveIt에 전달하는 좌표는 실제 Hand 기준 좌표입니다.
        #
        # P_hand = P_tip - R(q) * tool_offset

        self.tool_offset = (0.0, 0.0, 0.095420)

        # --------------------------------------------------
        # CSV configuration
        # --------------------------------------------------

        default_csv = os.path.expanduser(
            '~/Work/openarmx_painting_ros2/src/openarmx_circle/'
            'spray_circle.csv'
        )

        self.csv_file = os.environ.get(
            'OPENARMX_CSV',
            default_csv
        )

        # 같은 group 내부의 연속 waypoint 간 최대 거리
        # 50 mm
        self.max_csv_jump = 0.050

        # --------------------------------------------------
        # MoveIt configuration
        # --------------------------------------------------

        self.velocity_scale = 0.20
        self.acceleration_scale = 0.10

        self.planning_time = 10.0
        self.planning_attempts = 10

        self.approach_position_tolerance = 0.005
        self.approach_orientation_tolerance = 0.02

        self.verify_position_tolerance = 0.010
        self.verify_orientation_tolerance = math.radians(2.0)

        # --------------------------------------------------
        # Cartesian path configuration
        # --------------------------------------------------

        self.max_step = 0.0025
        self.jump_threshold = 0.0
        self.minimum_fraction = 0.999

        # --------------------------------------------------
        # TF configuration
        # --------------------------------------------------

        self.tf_timeout = 20.0
        self.stable_samples_required = 5

        self.stable_position_tolerance = 0.0005
        self.stable_orientation_tolerance = math.radians(0.5)

        # --------------------------------------------------
        # ROS 2 TF
        # --------------------------------------------------

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )

        # --------------------------------------------------
        # MoveIt Action / Service clients
        # --------------------------------------------------

        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )

        self.cartesian_client = self.create_client(
            GetCartesianPath,
            '/compute_cartesian_path'
        )

        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            '/execute_trajectory'
        )

        self.get_logger().info(
            'OpenArmX CSV Group Painting Node initialized.'
        )

    # ======================================================
    # Quaternion utilities
    # ======================================================

    @staticmethod
    def normalize_quaternion(q):
        norm = math.sqrt(
            q[0] * q[0] +
            q[1] * q[1] +
            q[2] * q[2] +
            q[3] * q[3]
        )

        if norm < 1e-12:
            raise ValueError('Invalid quaternion: norm is zero.')

        return (
            q[0] / norm,
            q[1] / norm,
            q[2] / norm,
            q[3] / norm
        )

    @staticmethod
    def quaternion_difference(q1, q2):
        dot = (
            q1.x * q2.x +
            q1.y * q2.y +
            q1.z * q2.z +
            q1.w * q2.w
        )

        dot = max(-1.0, min(1.0, abs(dot)))

        return 2.0 * math.acos(dot)

    @staticmethod
    def rotate_vector_by_quaternion(vector, q):
        """
        Rotate vector by quaternion q.

        q = (x, y, z, w)
        """

        qx, qy, qz, qw = q

        vx, vy, vz = vector

        # Quaternion vector rotation:
        # v' = q * v * q^-1

        tx = 2.0 * (qy * vz - qz * vy)
        ty = 2.0 * (qz * vx - qx * vz)
        tz = 2.0 * (qx * vy - qy * vx)

        rx = vx + qw * tx + (qy * tz - qz * ty)
        ry = vy + qw * ty + (qz * tx - qx * tz)
        rz = vz + qw * tz + (qx * ty - qy * tx)

        return rx, ry, rz

    # ======================================================
    # Pose utilities
    # ======================================================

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

    def spray_tip_to_hand_pose(self, tip_pose):
        """
        Convert Virtual Spray Tip pose to Robot Hand pose.

        P_hand = P_tip - R(q) * tool_offset

        Orientation remains unchanged.
        """

        q = (
            tip_pose.orientation.x,
            tip_pose.orientation.y,
            tip_pose.orientation.z,
            tip_pose.orientation.w
        )

        q = self.normalize_quaternion(q)

        rotated_offset = self.rotate_vector_by_quaternion(
            self.tool_offset,
            q
        )

        hand_pose = Pose()

        hand_pose.position.x = (
            tip_pose.position.x - rotated_offset[0]
        )

        hand_pose.position.y = (
            tip_pose.position.y - rotated_offset[1]
        )

        hand_pose.position.z = (
            tip_pose.position.z - rotated_offset[2]
        )

        hand_pose.orientation.x = q[0]
        hand_pose.orientation.y = q[1]
        hand_pose.orientation.z = q[2]
        hand_pose.orientation.w = q[3]

        return hand_pose

    # ======================================================
    # TF: Get stable current hand pose
    # ======================================================

    def get_current_tcp_pose(self):

        start_time = time.time()

        previous_pose = None
        stable_count = 0

        while rclpy.ok():

            if time.time() - start_time > self.tf_timeout:
                self.get_logger().error(
                    'Timed out while waiting for stable TCP pose.'
                )
                return None

            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    self.tcp_link,
                    Time()
                )

                current_pose = self.transform_to_pose(transform)

                if previous_pose is None:
                    previous_pose = current_pose
                    stable_count = 1

                else:
                    dx = (
                        current_pose.position.x -
                        previous_pose.position.x
                    )

                    dy = (
                        current_pose.position.y -
                        previous_pose.position.y
                    )

                    dz = (
                        current_pose.position.z -
                        previous_pose.position.z
                    )

                    position_error = math.sqrt(
                        dx * dx + dy * dy + dz * dz
                    )

                    orientation_error = self.quaternion_difference(
                        current_pose.orientation,
                        previous_pose.orientation
                    )

                    if (
                        position_error <= self.stable_position_tolerance
                        and
                        orientation_error <= self.stable_orientation_tolerance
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
                tf2_ros.ExtrapolationException
            ):
                pass

            rclpy.spin_once(self, timeout_sec=0.05)

        return None

    # ======================================================
    # CSV utilities
    # ======================================================

    @staticmethod
    def get_csv_value(row, key):
        value = row.get(key)

        if value is None:
            raise ValueError(
                f'Missing CSV column: {key}'
            )

        value = value.strip()

        if value == '':
            raise ValueError(
                f'Empty CSV value in column: {key}'
            )

        return value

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

    def load_csv_groups(self, filename, default_orientation):

        if not os.path.isfile(filename):
            raise FileNotFoundError(
                f'CSV file not found: {filename}'
            )

        required_columns = [
            't',
            'x',
            'y',
            'z',
            'qx',
            'qy',
            'qz',
            'qw',
            'group_id'
        ]

        groups = OrderedDict()

        metadata = []

        with open(
            filename,
            'r',
            newline='',
            encoding='utf-8-sig'
        ) as csvfile:

            reader = csv.DictReader(csvfile)

            if reader.fieldnames is None:
                raise ValueError('CSV file has no header.')

            missing_columns = [
                column
                for column in required_columns
                if column not in reader.fieldnames
            ]

            if missing_columns:
                raise ValueError(
                    'Missing CSV columns: '
                    + ', '.join(missing_columns)
                )

            for row_number, row in enumerate(reader, start=2):

                group_id = self.get_csv_value(
                    row,
                    'group_id'
                )

                if group_id not in groups:
                    groups[group_id] = []

                t = self.parse_finite_float(
                    self.get_csv_value(row, 't'),
                    't',
                    row_number
                )

                x = self.parse_finite_float(
                    self.get_csv_value(row, 'x'),
                    'x',
                    row_number
                )

                y = self.parse_finite_float(
                    self.get_csv_value(row, 'y'),
                    'y',
                    row_number
                )

                z = self.parse_finite_float(
                    self.get_csv_value(row, 'z'),
                    'z',
                    row_number
                )

                qx = self.parse_finite_float(
                    self.get_csv_value(row, 'qx'),
                    'qx',
                    row_number
                )

                qy = self.parse_finite_float(
                    self.get_csv_value(row, 'qy'),
                    'qy',
                    row_number
                )

                qz = self.parse_finite_float(
                    self.get_csv_value(row, 'qz'),
                    'qz',
                    row_number
                )

                qw = self.parse_finite_float(
                    self.get_csv_value(row, 'qw'),
                    'qw',
                    row_number
                )

                quaternion = self.normalize_quaternion(
                    (qx, qy, qz, qw)
                )

                pose = Pose()

                pose.position.x = x
                pose.position.y = y
                pose.position.z = z

                pose.orientation.x = quaternion[0]
                pose.orientation.y = quaternion[1]
                pose.orientation.z = quaternion[2]
                pose.orientation.w = quaternion[3]

                groups[group_id].append(pose)

                metadata.append({
                    'row': row_number,
                    't': t,
                    'group_id': group_id
                })

        if not groups:
            raise ValueError('CSV contains no waypoints.')

        # --------------------------------------------------
        # Validate each group
        # --------------------------------------------------

        for group_id, waypoints in groups.items():

            if len(waypoints) < 2:
                raise ValueError(
                    f'Group {group_id} has only '
                    f'{len(waypoints)} waypoint(s). '
                    'Each group must contain at least 2 waypoints.'
                )

            # Check jumps only inside the same group.
            # Group-to-group transitions are handled by MoveGroup.

            for i in range(1, len(waypoints)):

                p1 = waypoints[i - 1].position
                p2 = waypoints[i].position

                dx = p2.x - p1.x
                dy = p2.y - p1.y
                dz = p2.z - p1.z

                distance = math.sqrt(
                    dx * dx + dy * dy + dz * dz
                )

                if distance > self.max_csv_jump:
                    raise ValueError(
                        f'Large waypoint jump inside group '
                        f'{group_id}: '
                        f'waypoint {i - 1} -> {i}, '
                        f'distance = {distance:.4f} m'
                    )

        return groups, metadata

    # ======================================================
    # CSV diagnostics
    # ======================================================

    def print_csv_summary(self, groups, metadata):

        total_points = sum(
            len(points)
            for points in groups.values()
        )

        self.get_logger().info(
            '=========================================='
        )

        self.get_logger().info(
            f'CSV file: {self.csv_file}'
        )

        self.get_logger().info(
            f'Total groups: {len(groups)}'
        )

        self.get_logger().info(
            f'Total waypoints: {total_points}'
        )

        self.get_logger().info(
            'Group execution order: first appearance in CSV'
        )

        for group_id, points in groups.items():

            self.get_logger().info(
                f'Group {group_id}: {len(points)} waypoints'
            )

            first = points[0].position
            last = points[-1].position

            self.get_logger().info(
                f'  Start: '
                f'({first.x:.4f}, {first.y:.4f}, {first.z:.4f})'
            )

            self.get_logger().info(
                f'  End: '
                f'({last.x:.4f}, {last.y:.4f}, {last.z:.4f})'
            )

        self.get_logger().info(
            '=========================================='
        )

    # ======================================================
    # Trajectory diagnostics
    # ======================================================

    def print_trajectory_diagnostics(self, trajectory, label):

        joint_trajectory = trajectory.joint_trajectory

        if not joint_trajectory.points:
            self.get_logger().error(
                f'{label}: trajectory has no points.'
            )
            return False

        joint_names = list(joint_trajectory.joint_names)

        if joint_names != self.expected_joint_names:
            self.get_logger().error(
                f'{label}: unexpected joint names: {joint_names}'
            )
            return False

        previous_time = -1.0

        for index, point in enumerate(joint_trajectory.points):

            if len(point.positions) != len(joint_names):
                self.get_logger().error(
                    f'{label}: invalid positions length '
                    f'at point {index}.'
                )
                return False

            if (
                point.velocities
                and len(point.velocities) != len(joint_names)
            ):
                self.get_logger().error(
                    f'{label}: invalid velocities length '
                    f'at point {index}.'
                )
                return False

            current_time = (
                point.time_from_start.sec +
                point.time_from_start.nanosec * 1e-9
            )

            if current_time <= previous_time:
                self.get_logger().error(
                    f'{label}: non-increasing trajectory time '
                    f'at point {index}.'
                )
                return False

            previous_time = current_time

        self.get_logger().info(
            f'{label}: trajectory validation passed '
            f'({len(joint_trajectory.points)} points).'
        )

        return True

    # ======================================================
    # MoveGroup: Pose goal planning
    # ======================================================

    def compute_pose_goal_plan(self, target_pose, label):

        self.get_logger().info(
            f'Planning MoveGroup pose goal: {label}'
        )

        if not self.move_group_client.wait_for_server(
            timeout_sec=10.0
        ):
            self.get_logger().error(
                '/move_action server is not available.'
            )
            return None

        goal = MoveGroup.Goal()

        goal.request.group_name = self.group_name
        goal.request.pipeline_id = 'ompl'

        goal.request.num_planning_attempts = (
            self.planning_attempts
        )

        goal.request.allowed_planning_time = (
            self.planning_time
        )

        goal.request.max_velocity_scaling_factor = (
            self.velocity_scale
        )

        goal.request.max_acceleration_scaling_factor = (
            self.acceleration_scale
        )

        goal.request.start_state = RobotState()
        goal.request.start_state.is_diff = True

        # --------------------------------------------------
        # Position constraint
        # --------------------------------------------------

        constraints = Constraints()

        position_constraint = PositionConstraint()

        position_constraint.header.frame_id = self.base_frame
        position_constraint.link_name = self.tcp_link

        position_constraint.weight = 1.0

        bounding_volume = BoundingVolume()

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE

        sphere.dimensions = [
            self.approach_position_tolerance
        ]

        bounding_volume.primitives.append(sphere)

        sphere_pose = Pose()

        sphere_pose.position.x = target_pose.position.x
        sphere_pose.position.y = target_pose.position.y
        sphere_pose.position.z = target_pose.position.z

        sphere_pose.orientation.w = 1.0

        bounding_volume.primitive_poses.append(sphere_pose)

        position_constraint.constraint_region = bounding_volume

        constraints.position_constraints.append(
            position_constraint
        )

        # --------------------------------------------------
        # Orientation constraint
        # --------------------------------------------------

        orientation_constraint = OrientationConstraint()

        orientation_constraint.header.frame_id = self.base_frame
        orientation_constraint.link_name = self.tcp_link

        orientation_constraint.orientation = (
            target_pose.orientation
        )

        orientation_constraint.absolute_x_axis_tolerance = (
            self.approach_orientation_tolerance
        )

        orientation_constraint.absolute_y_axis_tolerance = (
            self.approach_orientation_tolerance
        )

        orientation_constraint.absolute_z_axis_tolerance = (
            self.approach_orientation_tolerance
        )

        orientation_constraint.weight = 1.0

        constraints.orientation_constraints.append(
            orientation_constraint
        )

        goal.request.goal_constraints.append(constraints)

        # --------------------------------------------------
        # Planning options
        # --------------------------------------------------

        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False

        send_future = self.move_group_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=30.0
        )

        if not send_future.done():
            self.get_logger().error(
                f'{label}: MoveGroup goal submission timed out.'
            )
            return None

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                f'{label}: MoveGroup goal rejected.'
            )
            return None

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=60.0
        )

        if not result_future.done():
            self.get_logger().error(
                f'{label}: MoveGroup planning timed out.'
            )
            return None

        result = result_future.result().result

        if result.error_code.val != 1:
            self.get_logger().error(
                f'{label}: MoveGroup planning failed. '
                f'Error code: {result.error_code.val}'
            )
            return None

        trajectory = result.planned_trajectory

        if not self.print_trajectory_diagnostics(
            trajectory,
            label
        ):
            return None

        return trajectory

    # ======================================================
    # Cartesian Path planning
    # ======================================================

    def compute_cartesian_path(self, waypoints, label):

        self.get_logger().info(
            f'Computing Cartesian Path: {label}'
        )

        if not self.cartesian_client.wait_for_service(
            timeout_sec=10.0
        ):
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

        request.waypoints = [
            self.copy_pose(pose)
            for pose in waypoints
        ]

        request.max_step = self.max_step
        request.jump_threshold = self.jump_threshold

        request.avoid_collisions = True

        request.max_velocity_scaling_factor = (
            self.velocity_scale
        )

        request.max_acceleration_scaling_factor = (
            self.acceleration_scale
        )

        future = self.cartesian_client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=60.0
        )

        if not future.done():
            self.get_logger().error(
                f'{label}: Cartesian Path request timed out.'
            )
            return None

        response = future.result()

        if response is None:
            self.get_logger().error(
                f'{label}: Cartesian Path returned no response.'
            )
            return None

        if response.error_code.val != 1:
            self.get_logger().error(
                f'{label}: Cartesian Path failed. '
                f'Error code: {response.error_code.val}'
            )
            return None

        fraction = response.fraction

        self.get_logger().info(
            f'{label}: Cartesian fraction = {fraction:.4f}'
        )

        if fraction < self.minimum_fraction:
            self.get_logger().error(
                f'{label}: Cartesian fraction too low. '
                f'Required: {self.minimum_fraction:.4f}, '
                f'actual: {fraction:.4f}'
            )
            return None

        trajectory = response.solution

        if not self.print_trajectory_diagnostics(
            trajectory,
            label
        ):
            return None

        return trajectory

    # ======================================================
    # Execute trajectory
    # ======================================================

    def execute_trajectory(self, trajectory, label):

        self.get_logger().info(
            f'Executing trajectory: {label}'
        )

        if not self.execute_client.wait_for_server(
            timeout_sec=10.0
        ):
            self.get_logger().error(
                '/execute_trajectory server unavailable.'
            )
            return False

        if not self.print_trajectory_diagnostics(
            trajectory,
            label
        ):
            return False

        goal = ExecuteTrajectory.Goal()

        goal.trajectory = trajectory

        # No YES confirmation:
        # Execute immediately after successful planning.

        send_future = self.execute_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=30.0
        )

        if not send_future.done():
            self.get_logger().error(
                f'{label}: ExecuteTrajectory submission timed out.'
            )
            return False

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                f'{label}: trajectory execution rejected.'
            )
            return False

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=180.0
        )

        if not result_future.done():
            self.get_logger().error(
                f'{label}: trajectory execution timed out.'
            )
            return False

        result = result_future.result().result

        if result.error_code.val != 1:
            self.get_logger().error(
                f'{label}: execution failed. '
                f'Error code: {result.error_code.val}'
            )
            return False

        self.get_logger().info(
            f'{label}: execution completed.'
        )

        return True

    # ======================================================
    # MoveGroup plan + execute
    # ======================================================

    def move_to_pose(self, target_pose, label):

        trajectory = self.compute_pose_goal_plan(
            target_pose,
            label
        )

        if trajectory is None:
            return False

        return self.execute_trajectory(
            trajectory,
            label
        )

    # ======================================================
    # Verify robot pose
    # ======================================================

    def verify_pose(self, target_pose, label):

        self.get_logger().info(
            f'Verifying pose: {label}'
        )

        current_pose = self.get_current_tcp_pose()

        if current_pose is None:
            self.get_logger().error(
                f'{label}: could not obtain current TCP pose.'
            )
            return False

        dx = (
            current_pose.position.x -
            target_pose.position.x
        )

        dy = (
            current_pose.position.y -
            target_pose.position.y
        )

        dz = (
            current_pose.position.z -
            target_pose.position.z
        )

        position_error = math.sqrt(
            dx * dx + dy * dy + dz * dz
        )

        orientation_error = self.quaternion_difference(
            current_pose.orientation,
            target_pose.orientation
        )

        self.get_logger().info(
            f'{label}: position error = '
            f'{position_error * 1000.0:.2f} mm'
        )

        self.get_logger().info(
            f'{label}: orientation error = '
            f'{math.degrees(orientation_error):.3f} deg'
        )

        if position_error > self.verify_position_tolerance:
            self.get_logger().error(
                f'{label}: position verification failed.'
            )
            return False

        if (
            orientation_error >
            self.verify_orientation_tolerance
        ):
            self.get_logger().error(
                f'{label}: orientation verification failed.'
            )
            return False

        self.get_logger().info(
            f'{label}: pose verification passed.'
        )

        return True

    # ======================================================
    # Main execution workflow
    # ======================================================

    def run(self):

        self.get_logger().info(
            '=========================================='
        )

        self.get_logger().info(
            'Starting OpenArmX CSV Group Painting'
        )

        self.get_logger().info(
            '=========================================='
        )

        # --------------------------------------------------
        # 1. Read initial robot pose
        # --------------------------------------------------

        self.get_logger().info(
            'Waiting for initial stable robot pose...'
        )

        initial_pose = self.get_current_tcp_pose()

        if initial_pose is None:
            self.get_logger().error(
                'Failed to read initial robot pose.'
            )
            return False

        self.get_logger().info(
            'Initial robot pose recorded.'
        )

        # --------------------------------------------------
        # 2. Load CSV
        # --------------------------------------------------

        try:
            tip_groups, metadata = self.load_csv_groups(
                self.csv_file,
                initial_pose.orientation
            )

        except Exception as error:
            self.get_logger().error(
                f'CSV loading failed: {error}'
            )
            return False

        self.print_csv_summary(
            tip_groups,
            metadata
        )

        # --------------------------------------------------
        # 3. Convert Virtual Spray Tip -> Robot Hand
        # --------------------------------------------------

        hand_groups = OrderedDict()

        for group_id, tip_waypoints in tip_groups.items():

            hand_waypoints = []

            for tip_pose in tip_waypoints:

                hand_pose = self.spray_tip_to_hand_pose(
                    tip_pose
                )

                hand_waypoints.append(hand_pose)

            hand_groups[group_id] = hand_waypoints

        self.get_logger().info(
            'Virtual Spray Tip coordinates converted '
            'to Robot Hand coordinates.'
        )

        # --------------------------------------------------
        # 4. Move to first waypoint of first group
        # --------------------------------------------------

        group_items = list(hand_groups.items())

        first_group_id = group_items[0][0]
        first_group_waypoints = group_items[0][1]

        first_pose = first_group_waypoints[0]

        self.get_logger().info(
            f'Approaching first waypoint of group '
            f'{first_group_id}.'
        )

        if not self.move_to_pose(
            first_pose,
            f'Initial approach to group {first_group_id}'
        ):
            return False

        if not self.verify_pose(
            first_pose,
            'Initial approach'
        ):
            return False

        # --------------------------------------------------
        # 5. Execute each group
        # --------------------------------------------------

        for group_index, (
            group_id,
            waypoints
        ) in enumerate(group_items):

            self.get_logger().info(
                '=========================================='
            )

            self.get_logger().info(
                f'Starting group {group_id} '
                f'({group_index + 1}/{len(group_items)})'
            )

            self.get_logger().info(
                f'Waypoints in this group: {len(waypoints)}'
            )

            # ----------------------------------------------
            # Cartesian Path inside current group
            # ----------------------------------------------

            cartesian_trajectory = self.compute_cartesian_path(
                waypoints,
                f'Cartesian group {group_id}'
            )

            if cartesian_trajectory is None:
                self.get_logger().error(
                    f'Group {group_id}: Cartesian planning failed.'
                )
                return False

            if not self.execute_trajectory(
                cartesian_trajectory,
                f'Cartesian group {group_id}'
            ):
                self.get_logger().error(
                    f'Group {group_id}: execution failed.'
                )
                return False

            # ----------------------------------------------
            # Verify current group's final waypoint
            # ----------------------------------------------

            group_end_pose = waypoints[-1]

            if not self.verify_pose(
                group_end_pose,
                f'Group {group_id} final pose'
            ):
                return False

            self.get_logger().info(
                f'Group {group_id} completed.'
            )

            # ----------------------------------------------
            # Move to next group start using MoveGroup
            # ----------------------------------------------

            if group_index < len(group_items) - 1:

                next_group_id, next_waypoints = (
                    group_items[group_index + 1]
                )

                next_group_start = next_waypoints[0]

                self.get_logger().info(
                    f'Moving from group {group_id} '
                    f'to group {next_group_id} '
                    f'using MoveGroup.'
                )

                if not self.move_to_pose(
                    next_group_start,
                    f'Group transition '
                    f'{group_id} -> {next_group_id}'
                ):
                    return False

                if not self.verify_pose(
                    next_group_start,
                    f'Group {next_group_id} start pose'
                ):
                    return False

        # --------------------------------------------------
        # 6. Return to initial robot pose using MoveGroup
        # --------------------------------------------------

        self.get_logger().info(
            '=========================================='
        )

        self.get_logger().info(
            'All CSV groups completed.'
        )

        self.get_logger().info(
            'Returning to initial robot pose using MoveGroup.'
        )

        if not self.move_to_pose(
            initial_pose,
            'Return to initial robot pose'
        ):
            return False

        if not self.verify_pose(
            initial_pose,
            'Final initial-pose verification'
        ):
            return False

        # --------------------------------------------------
        # 7. Finished
        # --------------------------------------------------

        self.get_logger().info(
            '=========================================='
        )

        self.get_logger().info(
            'CSV GROUP PAINTING COMPLETED SUCCESSFULLY.'
        )

        self.get_logger().info(
            'Robot returned to its initial pose.'
        )

        self.get_logger().info(
            '=========================================='
        )

        return True


# ==========================================================
# Main
# ==========================================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = OpenArmXCSVCircle()

        success = node.run()

        if success:
            node.get_logger().info(
                'Program finished successfully.'
            )
        else:
            node.get_logger().error(
                'Program stopped because an operation failed.'
            )

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning(
                'Keyboard interrupt received.'
            )

    except Exception as error:
        if node is not None:
            node.get_logger().error(
                f'Unexpected error: {error}'
            )

        traceback.print_exc()

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()