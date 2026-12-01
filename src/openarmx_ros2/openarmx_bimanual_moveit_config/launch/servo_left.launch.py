#!/usr/bin/env python3
"""Launch the left-arm MoveIt Servo node alongside the existing MoveGroup stack.

Start demo_sim.launch.py (or the hardware MoveIt launch) first. This launch
starts only Servo and intentionally does not start another move_group.
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            "openarmx_bimanual",
            package_name="openarmx_bimanual_moveit_config",
        ).to_moveit_configs()
    )

    servo = {
        "move_group_name": "left_arm",
        "planning_frame": "world",
        "ee_frame_name": "openarmx_left_hand_tcp",
        "robot_link_command_frame": "openarmx_left_link0",
        "command_in_type": "speed_units",
        "cartesian_command_in_topic": "~/delta_twist_cmds",
        "joint_command_in_topic": "~/delta_joint_cmds",
        "joint_topic": "/joint_states",
        "status_topic": "~/status",
        "command_out_topic": "/left_joint_trajectory_controller/joint_trajectory",
        "command_out_type": "trajectory_msgs/JointTrajectory",
        "publish_period": 0.025,
        "max_expected_latency": 0.1,
        "incoming_command_timeout": 0.15,
        "num_outgoing_halt_msgs_to_publish": 4,
        "scale": {
            "linear": 0.10,
            "rotational": 0.50,
            "joint": 0.50,
        },
        "publish_joint_positions": True,
        "publish_joint_velocities": False,
        "publish_joint_accelerations": False,
        "use_smoothing": True,
        "smoothing_filter_plugin_name":
            "online_signal_smoothing::ButterworthFilterPlugin",
        "low_pass_filter_coeff": 2.0,
        "is_primary_planning_scene_monitor": False,
        "check_octomap_collisions": False,
        "check_collisions": False,
        "collision_check_rate": 10.0,
        "self_collision_proximity_threshold": 0.01,
        "scene_collision_proximity_threshold": 0.02,
        "lower_singularity_threshold": 200.0,
        "hard_stop_singularity_threshold": 300.0,
        "leaving_singularity_threshold_multiplier": 2.0,
        "joint_limit_margins": [0.0],
    }

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"moveit_servo": servo},
        ],
    )

    return LaunchDescription([servo_node])
