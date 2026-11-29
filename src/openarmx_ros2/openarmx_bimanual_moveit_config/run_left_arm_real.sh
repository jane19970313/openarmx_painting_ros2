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
echo " OpenArmX LEFT ARM ONLY - REAL HARDWARE"
echo " Left arm: real CAN hardware"
echo " Right arm: mock ros2_control hardware; no commands"
echo "=================================================="

# ROS setup scripts may reference unset variables; keep nounset disabled
# only while sourcing them. errexit and pipefail remain enabled.
set +u
source /opt/ros/jazzy/setup.bash
if [[ -n "$WORKSPACE_ROOT" ]]; then
  source "$WORKSPACE_ROOT/install/local_setup.bash"
fi
set -u

if [[ -z "$WORKSPACE_ROOT" ]]; then
  echo "[INFO] No ancestor install/local_setup.bash found; using the ROS environment already available."
  if ! ros2 pkg prefix openarmx_bimanual_moveit_config >/dev/null 2>&1; then
    echo "[ERROR] openarmx_bimanual_moveit_config is not in the ROS package path."
    echo "Build and source the workspace containing this repository first."
    exit 1
  fi
fi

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

exec ros2 launch openarmx_bimanual_moveit_config demo_left_real.launch.py \
  use_fake_hardware:=false \
  left_can_interface:=can1 \
  check_motor_status:=true
