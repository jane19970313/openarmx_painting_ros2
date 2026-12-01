
#!/usr/bin/env python3
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
)
from sensor_msgs.msg import JointState


class BackHome(Node):

    def __init__(self, arm, duration):
        super().__init__("backhome")

        self.arm = arm
        self.duration = duration

        self.group_name = f"{arm}_arm"
        self.action_client = ActionClient(
            self,
            MoveGroup,
            "/move_action"
        )

        self.joint_names = [
            f"openarmx_{arm}_joint{i}"
            for i in range(1, 8)
        ]

        self.current_state = None
        self.joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10
        )

    def joint_state_callback(self, msg):
        self.current_state = msg

    def wait_for_joint_state(self, timeout=5.0):
        start = time.time()

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.current_state is not None:
                available = set(self.current_state.name)
                if all(j in available for j in self.joint_names):
                    return True

            if time.time() - start > timeout:
                return False

        return False

    def move_home(self):
        self.get_logger().info(
            f"Selected arm: {self.arm}"
        )

        self.get_logger().info(
            f"Requested duration: {self.duration:.2f} sec"
        )

        if not self.wait_for_joint_state():
            self.get_logger().error(
                "Could not obtain all seven joint states."
            )
            return False

        self.get_logger().info(
            "Waiting for MoveIt action server..."
        )

        if not self.action_client.wait_for_server(
            timeout_sec=10.0
        ):
            self.get_logger().error(
                "MoveIt /move_action server unavailable."
            )
            return False

        goal = MoveGroup.Goal()
        request = MotionPlanRequest()

        request.group_name = self.group_name
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1

        constraints = Constraints()

        for joint_name in self.joint_names:
            joint_goal = JointConstraint()
            joint_goal.joint_name = joint_name
            joint_goal.position = 0.0
            joint_goal.tolerance_above = 0.01
            joint_goal.tolerance_below = 0.01
            joint_goal.weight = 1.0

            constraints.joint_constraints.append(
                joint_goal
            )

        request.goal_constraints.append(constraints)

        goal.request = request

        self.get_logger().info(
            f"Planning {self.group_name} -> home..."
        )

        send_future = self.action_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self, send_future
        )

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                "MoveIt rejected the goal."
            )
            return False

        self.get_logger().info(
            "Goal accepted. Waiting for execution result..."
        )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self, result_future
        )

        result = result_future.result()

        if result is None:
            self.get_logger().error(
                "No result received from MoveIt."
            )
            return False

        error_code = result.result.error_code.val

        if error_code == 1:
            self.get_logger().info(
                "Home motion completed successfully."
            )
            return True

        self.get_logger().error(
            f"MoveIt failed. Error code: {error_code}"
        )
        return False


def main():
    parser = argparse.ArgumentParser(
        description="Move selected OpenArmX arm to Home."
    )

    parser.add_argument(
        "--arm",
        choices=["left", "right"],
        required=True
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=5.0
    )

    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("--duration must be greater than zero")

    rclpy.init()

    node = BackHome(
        arm=args.arm,
        duration=args.duration
    )

    try:
        success = node.move_home()
        return 0 if success else 1

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
