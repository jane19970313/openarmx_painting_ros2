#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT=""
SEARCH_DIR="$SCRIPT_DIR"
while [[ "$SEARCH_DIR" != "/" ]]; do
  if [[ -f "$SEARCH_DIR/install/local_setup.bash" ]]; then
    WORKSPACE_ROOT="$SEARCH_DIR"
    break
  fi
  SEARCH_DIR="$(dirname "$SEARCH_DIR")"
done

echo "=================================================="
echo " OpenArmX LEFT ARM ONLY - SIMULATION"
echo " Right arm: mock state only; no right controller"
echo "=================================================="

source /opt/ros/jazzy/setup.bash
if [[ -n "$WORKSPACE_ROOT" ]]; then
  source "$WORKSPACE_ROOT/install/local_setup.bash"
else
  echo "[INFO] No ancestor install/local_setup.bash found; using the ROS environment already available."
  if ! ros2 pkg prefix openarmx_bimanual_moveit_config >/dev/null 2>&1; then
    echo "[ERROR] openarmx_bimanual_moveit_config is not in the ROS package path."
    echo "Build and source the workspace containing this repository first."
    exit 1
  fi
fi

exec ros2 launch openarmx_bimanual_moveit_config demo_left_sim.launch.py \
  use_fake_hardware:=true \
  check_motor_status:=false
