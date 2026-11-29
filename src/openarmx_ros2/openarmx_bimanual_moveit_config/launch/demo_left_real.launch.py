from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    left_only = PathJoinSubstitution([
        FindPackageShare("openarmx_bimanual_moveit_config"),
        "launch",
        "demo_left.launch.py",
    ])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(left_only),
            launch_arguments={
                "use_fake_hardware": "false",
                "check_motor_status": "true",
                "left_can_interface": "can1",
            }.items(),
        )
    ])
