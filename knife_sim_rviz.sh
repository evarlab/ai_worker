#!/usr/bin/env bash
# Knife-cutting policy in MuJoCo (CPU), shown on the live-URDF robot in RViz. No robot output.
#   ./knife_sim_rviz.sh [--rate 0.5] [--food carrot] [--thick 15] [--export DIR]
set -eo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$REPO_DIR/ffw_teleop/scripts/session_log.sh"
teleop_session_log "$@"
SIM_REPO="${FFW_SHARPA_SIM:-$HOME/ffw_sharpa_sim}"
VENV_PY="${KNIFE_POLICY_PYTHON:-$HOME/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python}"
URDF="$HOME/.cache/ai_worker/vr_preview/robot.urdf"
[[ -f "$URDF" ]] || { echo "モデルがありません: $URDF (./preview_vr.sh --refresh-model で取得)"; exit 1; }
[[ -x "$VENV_PY" ]] || { echo "mjlab venv がありません: $VENV_PY"; exit 1; }
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${KNIFE_SIM_DOMAIN:-96}"
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$REPO_DIR/ffw_teleop${PYTHONPATH:+:$PYTHONPATH}"
pids=()
cleanup() { trap - EXIT INT TERM; for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
trap 'exit 130' INT TERM
ros2 run robot_state_publisher robot_state_publisher "$URDF" > /dev/null 2>&1 &
pids+=("$!")
/usr/bin/python3 -m ffw_teleop.knife_rviz_bridge &
pids+=("$!")
rviz2 -d "$REPO_DIR/ffw_teleop/config/knife_policy.rviz" > /dev/null 2>&1 &
pids+=("$!")
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID (localhost のみ)。実機への出力はありません。終了は Ctrl+C。"
PYTHONPATH="$REPO_DIR/ffw_teleop" "$VENV_PY" -m ffw_teleop.knife_sim_stream --sim-repo "$SIM_REPO" "$@" &
pids+=("$!")
wait "${pids[-1]}"
