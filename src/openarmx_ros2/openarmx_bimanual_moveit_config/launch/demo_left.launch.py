#!/usr/bin/env python3
"""Left-arm-only MoveIt bringup.

The robot model keeps both arms for correct geometry, but the right arm is
always backed by mock ros2_control hardware. Only left-arm controllers spawn.
For real hardware, the left arm uses the OpenArmX CAN driver.
"""
import os
import math
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _robot_description(context):
    description_package = context.perform_substitution(
        LaunchConfiguration("description_package"))
    description_file = context.perform_substitution(
        LaunchConfiguration("description_file"))
    xacro_path = os.path.join(
        get_package_share_directory(description_package),
        "urdf", "robot", description_file)
    use_fake = context.perform_substitution(
        LaunchConfiguration("use_fake_hardware"))
    can_fd = context.perform_substitution(LaunchConfiguration("can_fd"))
    control_mode = context.perform_substitution(
        LaunchConfiguration("control_mode"))
    left_can = context.perform_substitution(
        LaunchConfiguration("left_can_interface"))
    right_can = context.perform_substitution(
        LaunchConfiguration("right_can_interface"))

    return xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": "v10",
            "bimanual": "true",
            "use_fake_hardware": use_fake,
            "right_arm_fake_hardware": "true",
            "ros2_control": "true",
            "can_fd": can_fd,
            "control_mode": control_mode,
            "left_can_interface": left_can,
            "right_can_interface": right_can,
        },
    ).toprettyxml(indent="  ")


def _start_robot(context):
    description = _robot_description(context)
    config_path = os.path.join(
        get_package_share_directory("openarmx_bimanual_moveit_config"),
        "config", "left_only_ros2_controllers.yaml")
    params = {"robot_description": description}
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[params]),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="both",
            parameters=[params, config_path]),
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("description_package",
                              default_value="openarmx_description"),
        DeclareLaunchArgument("description_file",
                              default_value="v10.urdf.xacro"),
        DeclareLaunchArgument("use_fake_hardware", default_value="false"),
        DeclareLaunchArgument("left_can_interface", default_value="can1"),
        DeclareLaunchArgument("right_can_interface", default_value="can0"),
        DeclareLaunchArgument("can_fd", default_value="false"),
        DeclareLaunchArgument("control_mode", default_value="mit",
                              choices=["mit", "csp"]),
        DeclareLaunchArgument(
            "check_motor_status", default_value="true",
            description="Run the existing read-only motor-angle startup check"),
    ]

    moveit = MoveItConfigsBuilder(
        "openarmx_bimanual",
        package_name="openarmx_bimanual_moveit_config").to_moveit_configs()
    moveit_params = moveit.to_dict()
    rviz_config = os.path.join(
        get_package_share_directory("openarmx_bimanual_moveit_config"),
        "config", "moveit.rviz")

    # Existing startup safety check reads motor status; it does not send motion.
    def _check_motor_status(context):
        from openarmx_arm_driver import Robot
        from math import pi
        robot = None
        try:
            robot = Robot(
                right_can_channel=context.perform_substitution(
                    LaunchConfiguration("right_can_interface")),
                left_can_channel=context.perform_substitution(
                    LaunchConfiguration("left_can_interface")))
            statuses = robot.get_all_status()
            for arm, values in statuses.items():
                if "left" not in str(arm).lower():
                    continue
                for motor_id, status in values.items():
                    angle = abs(float(status["angle"]))
                    print(f"[LEFT-ONLY SAFETY] left motor {motor_id}: {angle:.4f} rad")
                    if angle > 30.0 * pi / 180.0:
                        raise RuntimeError(
                            f"Left motor {motor_id} is more than 30 degrees "
                            "from zero. Power off and manually check the arm.")
        finally:
            if robot is not None:
                robot.shutdown()
        return []

    check = OpaqueFunction(function=_check_motor_status,
                           condition=IfCondition(
                               LaunchConfiguration("check_motor_status")))

    jsb = Node(
        package="controller_manager", executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"])
    left_arm = Node(
        package="controller_manager", executable="spawner",
        arguments=["left_joint_trajectory_controller",
                   "--controller-manager", "/controller_manager"])
    left_gripper = Node(
        package="controller_manager", executable="spawner",
        arguments=["left_gripper_controller",
                   "--controller-manager", "/controller_manager"])

    move_group = Node(
        package="moveit_ros_move_group", executable="move_group",
        output="screen", parameters=[moveit_params])
    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        output="log", arguments=["-d", rviz_config],
        parameters=[moveit_params])

    return LaunchDescription(args + [
        check,
        OpaqueFunction(function=_start_robot),
        TimerAction(period=2.0, actions=[jsb]),
        TimerAction(period=3.0, actions=[left_arm]),
        TimerAction(period=3.5, actions=[left_gripper]),
        move_group,
        rviz,
    ])
