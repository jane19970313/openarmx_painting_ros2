#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"

echo "=================================================="
echo " OpenArmX LEFT ARM ONLY - SIMULATION"
echo " Right arm: mock state only; no right controller"
echo "=================================================="

source /opt/ros/jazzy/setup.bash
if [[ ! -f "$WORKSPACE_ROOT/install/local_setup.bash" ]]; then
  echo "[ERROR] Workspace overlay not found:"
  echo "        $WORKSPACE_ROOT/install/local_setup.bash"
  echo "Build the workspace first, then rerun this script."
  exit 1
fi
source "$WORKSPACE_ROOT/install/local_setup.bash"

exec ros2 launch openarmx_bimanual_moveit_config demo_left.launch.py \
  use_fake_hardware:=true \
  check_motor_status:=false
