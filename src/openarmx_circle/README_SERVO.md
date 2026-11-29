# OpenArmX CSV TCP Servo tracker (ROS 2 Jazzy)

This is a separate implementation. The original `openarmx_csv_tcp_path.py`
is intentionally unchanged.

## Architecture

- MoveGroup: initial approach and travel between CSV groups.
- MoveIt Servo: real-time Cartesian twist tracking inside each group.
- Path progress is based on cumulative geometric arc length. CSV column `t`
  is not used by the tracker.
- `path_speed` is the requested tangential path speed in m/s. Start/end
  acceleration and deceleration are applied; Servo may further reduce motion
  near collisions, singularities, or joint limits.

## Start (three terminals)

1. Start the existing robot/MoveIt simulation exactly as before, for example:

   ```bash
   ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py
   ```

   Ensure the left joint trajectory controller is active.

2. In a second terminal, source the same workspace and start Servo:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/openarmx_ws/install/setup.bash
   ros2 launch openarmx_bimanual_moveit_config servo_left.launch.py
   ```

   This launch starts only the Servo node; it does not start another MoveGroup
   or controller manager.

3. In a third terminal, source the workspace and run the new tracker:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/openarmx_ws/install/setup.bash
   export OPENARMX_CSV="$HOME/openarmx_ws/src/openarmx_painting_ros2/src/openarmx_circle/final.csv"
   python3 ~/openarmx_ws/src/openarmx_painting_ros2/src/openarmx_circle/openarmx_csv_tcp_servo.py
   ```

   Change the CSV path to the actual checkout location.

## Parameters

The conservative default path speed is 0.010 m/s (10 mm/s).

```bash
python3 openarmx_csv_tcp_servo.py --ros-args \
  -p path_speed:=0.005 \
  -p control_rate:=100.0 \
  -p endpoint_tolerance:=0.002
```

- `path_speed`: requested tangential path speed [m/s].
- `control_rate`: path tracker command rate [Hz]; default 100.
- `position_gain`: cross-track correction gain [1/s].
- `orientation_gain`: orientation correction gain [1/s].
- `joint_limit_soft_margin`: start softening orientation tracking when joint 2 or 4 is within this distance of a limit [rad].
- `joint_limit_hard_margin`: minimum orientation scale is used inside this distance [rad].
- `orientation_relax_min_scale`: minimum orientation correction scale in the fallback.
- `max_orientation_deviation_deg`: stop the path if orientation drifts farther from the CSV target than this bound.
- `endpoint_tolerance`: final TCP position tolerance [m].

## Important first-run precautions

- Use simulation first and begin at 5 mm/s.
- Keep a reachable emergency stop available. Do not run on real hardware until
  the Servo configuration, controller topic, frame names, collision scene,
  and measured tracking error have been verified.
- The current path interpolator follows the CSV polyline segment-by-segment.
  At sharp corners, the tangent changes abruptly; use suitably dense/smoothed
  CSV geometry and inspect the measured TCP trace.
- Servo safety scaling can reduce actual speed. Therefore the requested
  tangential speed is a target, not a guarantee of physical speed.

## Left-arm-only test setup

The left-only bringup keeps the bimanual robot geometry in the URDF/SRDF so
the left arm retains the correct body-mounted frame. The right arm's
ros2_control interface is switched to `mock_components/GenericSystem` and
no right-arm trajectory or gripper controller is spawned. In real-hardware
mode, only the left arm loads the OpenArmX CAN hardware plugin.

From the repository root, rebuild after pulling the changes:

```bash
colcon build --symlink-install
source install/local_setup.bash
```

Start simulation (fake hardware on both arms, but only the left arm has
controllers):

```bash
bash src/openarmx_ros2/openarmx_bimanual_moveit_config/run_left_arm_sim.sh
```

Start real hardware (left arm only; CAN1 must already be configured and UP):

```bash
bash src/openarmx_ros2/openarmx_bimanual_moveit_config/run_left_arm_real.sh
```

After either bringup is running, start the left Servo node in another
terminal:

```bash
source /opt/ros/jazzy/setup.bash
source <workspace>/install/local_setup.bash
ros2 launch openarmx_bimanual_moveit_config servo_left.launch.py
```

Then run the CSV tracker from the repository root:

```bash
python3 src/openarmx_circle/openarmx_csv_tcp_servo.py --ros-args -p path_speed:=0.005
```

The real-hardware launch keeps the existing motor-angle startup check enabled.
That driver API currently reads status from both CAN channels, but the
right-arm ros2_control hardware plugin is mocked and no right-arm motion
controller is spawned. If the right CAN device is physically disconnected,
do not bypass the startup check casually; first confirm the left-arm-only
motor-status check supported by the installed `openarmx_arm_driver` version.
