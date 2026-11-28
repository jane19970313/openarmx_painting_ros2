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

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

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
            '~/Work/openarmx_ws/src/openarmx_circle/final.csv'
        )
        self.csv_file = os.environ.get('OPENARMX_CSV', default_csv)
        self.max_csv_jump = 0.50

        self.velocity_scale = 0.20
        self.acceleration_scale = 0.10
        self.planning_time = 10.0
        self.planning_attempts = 10

        self.approach_position_tolerance = 0.005
        self.approach_orientation_tolerance = 0.02
        self.verify_position_tolerance = 0.010
        self.verify_orientation_tolerance = math.radians(2.0)

        self.max_step = 0.0025
        self.jump_threshold = 0.0
        self.minimum_fraction = 0.999

        self.tf_timeout = 20.0
        self.stable_samples_required = 5
        self.stable_position_tolerance = 0.0005
        self.stable_orientation_tolerance = math.radians(0.5)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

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

        # ======================================================
        # TCP VISUALIZATION INITIALIZATION
        # ======================================================

        # RViz2와 호환되는 QoS
        # VOLATILE이므로 RViz2의 기본 QoS와 호환되고,
        # 아래 Timer에서 반복 발행하여 늦은 구독도 처리합니다.

        visualization_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # CSV target path
        self.csv_path_pub = self.create_publisher(
            MarkerArray,
            '/tcp_csv_path',
            visualization_qos
        )

        # Actual TCP trajectory
        self.actual_path_pub = self.create_publisher(
            Marker,
            '/tcp_actual_path',
            visualization_qos
        )

        # Current TCP position
        self.current_tcp_pub = self.create_publisher(
            Marker,
            '/tcp_current_position',
            visualization_qos
        )

        # CSV visualization data
        self.csv_marker_array = None

        # Actual TCP positions
        self.actual_tcp_points = []

        # Visualization settings
        self.actual_path_min_distance = 0.0005
        self.actual_path_max_points = 20000

        # CSV path republishing
        self.csv_publish_timer = self.create_timer(
            1.0,
            self.republish_csv_path
        )

        # Actual TCP visualization
        self.visualization_timer = self.create_timer(
            0.05,
            self.visualize_actual_tcp
        )

        self.get_logger().info(
            'TCP visualization publishers initialized.'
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
    # Execute trajectory
    # ------------------------------------------------------

    def execute_trajectory(self, trajectory, label):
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
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=180.0
        )
        if not result_future.done():
            self.get_logger().error(f'{label}: execution timed out.')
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
        return self.execute_trajectory(trajectory, label)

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

        # ==========================================
        # Publish complete CSV TCP trajectory
        # ==========================================

        self.publish_csv_path(csv_groups)

        self.get_logger().info(
            'CSV TCP trajectory visualization is ready.'
        )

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
                trajectory, f'Cartesian TCP group {group_id}'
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

        # ======================================================
        # TCP VISUALIZATION
        # ======================================================

        # ======================================================
        # MARKER CREATION
        # ======================================================

    def make_marker(self, marker_id, marker_type, namespace):

        marker = Marker()

        marker.header.frame_id = self.base_frame
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = namespace
        marker.id = marker_id

        marker.type = marker_type
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        # Infinite lifetime
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        return marker

    # ------------------------------------------------------
    # Publish CSV target path
    # ------------------------------------------------------

    def publish_csv_path(self, groups):

        marker_array = MarkerArray()

        colors = [
            (0.0, 1.0, 0.0),   # Green
            (0.0, 0.8, 1.0),   # Cyan
            (1.0, 0.5, 0.0),   # Orange
            (1.0, 0.0, 1.0),   # Magenta
            (1.0, 1.0, 0.0),   # Yellow
            (0.0, 1.0, 1.0),   # Cyan
        ]

        group_index = 0

        for group_id, waypoints in groups.items():

            color = colors[group_index % len(colors)]

            # ------------------------------------------
            # CSV LINE STRIP
            # ------------------------------------------

            line = self.make_marker(
                group_index,
                Marker.LINE_STRIP,
                'csv_tcp_path'
            )

            line.scale.x = 0.008

            line.color.r = color[0]
            line.color.g = color[1]
            line.color.b = color[2]
            line.color.a = 1.0

            for pose in waypoints:

                point = Point()

                point.x = pose.position.x
                point.y = pose.position.y
                point.z = pose.position.z

                line.points.append(point)

            if len(line.points) >= 2:
                marker_array.markers.append(line)

            # ------------------------------------------
            # WAYPOINT SPHERES
            # ------------------------------------------

            for i, pose in enumerate(waypoints):

                sphere = self.make_marker(
                    group_index * 10000 + i,
                    Marker.SPHERE,
                    'csv_tcp_waypoints'
                )

                sphere.pose.position.x = pose.position.x
                sphere.pose.position.y = pose.position.y
                sphere.pose.position.z = pose.position.z

                sphere.scale.x = 0.015
                sphere.scale.y = 0.015
                sphere.scale.z = 0.015

                sphere.color.r = color[0]
                sphere.color.g = color[1]
                sphere.color.b = color[2]
                sphere.color.a = 1.0

                marker_array.markers.append(sphere)

            group_index += 1

        # Save complete marker array
        self.csv_marker_array = marker_array

        # Publish immediately
        self.csv_path_pub.publish(marker_array)

        self.get_logger().info(
            f'CSV path published: {len(marker_array.markers)} markers.'
        )

    # ======================================================
    # REPUBLISH CSV PATH
    # ======================================================

    def republish_csv_path(self):

        if self.csv_marker_array is None:
            return

        # Update timestamp
        stamp = self.get_clock().now().to_msg()

        for marker in self.csv_marker_array.markers:
            marker.header.stamp = stamp

        self.csv_path_pub.publish(
            self.csv_marker_array
        )

    # ------------------------------------------------------
    # Publish actual TCP trajectory
    # ------------------------------------------------------

    # ======================================================
    # VISUALIZE ACTUAL TCP TRAJECTORY
    # ======================================================

    def visualize_actual_tcp(self):

        try:

            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tcp_link,
                Time()
            )

            p = transform.transform.translation

            point = Point()

            point.x = p.x
            point.y = p.y
            point.z = p.z

            # ------------------------------------------
            # RECORD ACTUAL TCP POSITION
            # ------------------------------------------

            add_point = True

            if self.actual_tcp_points:

                previous = self.actual_tcp_points[-1]

                dx = point.x - previous.x
                dy = point.y - previous.y
                dz = point.z - previous.z

                distance = math.sqrt(
                    dx * dx + dy * dy + dz * dz
                )

                if distance < self.actual_path_min_distance:
                    add_point = False

            if add_point:

                self.actual_tcp_points.append(point)

                if len(self.actual_tcp_points) > self.actual_path_max_points:
                    self.actual_tcp_points.pop(0)

            # ------------------------------------------
            # ACTUAL TCP LINE STRIP
            # ------------------------------------------

            if len(self.actual_tcp_points) >= 2:

                line = self.make_marker(
                    0,
                    Marker.LINE_STRIP,
                    'actual_tcp_path'
                )

                line.scale.x = 0.008

                line.color.r = 0.0
                line.color.g = 0.3
                line.color.b = 1.0
                line.color.a = 1.0

                line.points = list(self.actual_tcp_points)

                self.actual_path_pub.publish(line)

            # ------------------------------------------
            # CURRENT TCP POSITION
            # ------------------------------------------

            sphere = self.make_marker(
                0,
                Marker.SPHERE,
                'current_tcp_position'
            )

            sphere.pose.position.x = p.x
            sphere.pose.position.y = p.y
            sphere.pose.position.z = p.z

            sphere.scale.x = 0.025
            sphere.scale.y = 0.025
            sphere.scale.z = 0.025

            sphere.color.r = 1.0
            sphere.color.g = 0.0
            sphere.color.b = 0.0
            sphere.color.a = 1.0

            self.current_tcp_pub.publish(sphere)

        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):

            pass
        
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
