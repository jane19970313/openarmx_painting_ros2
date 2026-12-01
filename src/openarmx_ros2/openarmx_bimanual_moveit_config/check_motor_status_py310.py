#!/usr/bin/env python3

import sys
import math

from openarmx_arm_driver import Robot


def main():
    robot = None

    try:
        print("[INFO] Starting OpenArmX SDK 1.3.3 motor check")
        robot = Robot(
            right_can_channel="can0",
            left_can_channel="can1",
        )

        # Right: 8 motors, Left: 7 motors
        robot.right_arm.motor_ids = list(range(1, 9))
        robot.left_arm.motor_ids = list(range(1, 8))

        result = robot.get_all_status()

        for arm_name, expected_ids in (
            ("right", range(1, 9)),
            ("left", range(1, 8)),
        ):
            values = result.get(arm_name)

            if not isinstance(values, dict):
                raise RuntimeError(
                    f"{arm_name}: invalid status response"
                )

            for motor_id in expected_ids:
                status = values.get(motor_id)

                if not isinstance(status, dict):
                    raise RuntimeError(
                        f"{arm_name} motor {motor_id}: "
                        "feedback missing"
                    )

                angle = status.get("angle")

                if not isinstance(angle, (int, float)):
                    raise RuntimeError(
                        f"{arm_name} motor {motor_id}: "
                        "invalid angle"
                    )

                print(
                    f"[INFO] {arm_name} motor {motor_id}: "
                    f"{angle:.6f} rad"
                )

                if abs(angle) > math.radians(30):
                    raise RuntimeError(
                        f"{arm_name} motor {motor_id}: "
                        "angle exceeds 30 degrees"
                    )

        print("[SUCCESS] All 15 motors passed status check")
        return 0

    except Exception as exc:
        print(f"[ERROR] Motor check failed: {exc}", file=sys.stderr)
        return 1

    finally:
        if robot is not None:
            robot.shutdown()


if __name__ == "__main__":
    sys.exit(main())