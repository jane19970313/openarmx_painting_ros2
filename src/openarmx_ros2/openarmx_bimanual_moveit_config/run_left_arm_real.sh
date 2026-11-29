#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"

echo "=================================================="
echo " OpenArmX LEFT ARM ONLY - REAL HARDWARE"
echo " Left arm: real CAN hardware"
echo " Right arm: mock ros2_control hardware; no commands"
echo "=================================================="

source /opt/ros/jazzy/setup.bash
if [[ ! -f "$WORKSPACE_ROOT/install/local_setup.bash" ]]; then
  echo "[ERROR] Workspace overlay not found:"
  echo "        $WORKSPACE_ROOT/install/local_setup.bash"
  echo "Build the workspace first, then rerun this script."
  exit 1
fi
source "$WORKSPACE_ROOT/install/local_setup.bash"

# This setup uses CAN1 for the left arm. Do not automatically bring up
# or reconfigure CAN devices from this script.
if ! ip link show can1 >/dev/null 2>&1; then
  echo "[ERROR] can1 does not exist. Configure the left-arm CAN interface first."
  exit 1
fi
if ! ip -o link show can1 | grep -q '<[^>]*UP'; then
  echo "[ERROR] can1 is not UP. Bring up the left-arm CAN interface first."
  exit 1
fi

exec ros2 launch openarmx_bimanual_moveit_config demo_left.launch.py \
  use_fake_hardware:=false \
  left_can_interface:=can1 \
  check_motor_status:=true
