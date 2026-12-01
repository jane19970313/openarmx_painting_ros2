# OpenArmX ROS 2 Painting Robot
This is a OpenArmX painting robot control and simualation engine

## Execution commands

### Real Robot
```bash
cd ~/Work/openarmx_painting_ros2
source /install/setup.bash
./src/openarmx_ros2/openarmx_bimanual_moveit_config/run_bimanual_moveit_with_can2.0.sh
```

### Simulation
```bash
cd ~/Work/openarmx_painting_ros2
source install/setup.bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py
```

### Moveit Planing + Cartesian Path
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_circle
python3 openarmx_csv_tcp_path.py
```

### Moveit Servo Launch
```bash
cd ~/Work/openarmx_painting_ros2
source install/setup.bash
ros2 launch openarmx_bimanual_moveit_config servo_left.launch.py
```

### Moveit Planing + Moveit Servo
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_moveit_hybrid
python3 openarmx_csv_servo_player_origin.py --execute
```

### Show Marker Array
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_test
python3 paint_collision_visualizer.py --mesh ~/Work/openarmx_painting_ros2/src/openarmx_test/pump_A.STL --collision-mesh ~/Work/openarmx_painting_ros2/src/openarmx_test/pump_A.STL --csv ~/Work/openarmx_painting_ros2/src/openarmx_test/91.csv
```

### Motor Calibration
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_test
python3 motor_calibration.py
```

### Motor Manager
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_motor_manager
env -u PYTHONPATH python GUI_MultiRobot.py
```

### Go back to initial point
```bash
cd ~/Work/openarmx_painting_ros2/src/openarmx_test
python3 backhome.py --arm left --duration 5
```