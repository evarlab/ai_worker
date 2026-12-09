#!/usr/bin/env bash
# Knife-cutting student policy on the real robot, run from this PC. SHADOW MODE by default:
# the policy runs on the live /joint_states and RViz shows its targets; nothing is sent until
#   ros2 service call /knife_policy/enable_commands std_srvs/srv/SetBool "{data: true}"
# See ffw_teleop/KNIFE_POLICY.md for the procedure.
#   ./knife_policy_real.sh [--no-rviz] [runner options, e.g. --export DIR]
set -eo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$REPO_DIR/ffw_teleop/scripts/session_log.sh"
teleop_session_log "$@"
SIM_REPO="${FFW_SHARPA_SIM:-$HOME/ffw_sharpa_sim}"
VENV_PY="${KNIFE_POLICY_PYTHON:-$HOME/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python}"
# Frozen copy of the policy (the learning side re-exports to the same deploy/ path)
EXPORT="${KNIFE_POLICY_EXPORT:-$HOME/knife_policies/knife_tall_lag_handle3_student}"
[[ -f "$EXPORT/policy.pt" && -f "$EXPORT/meta.json" && -f "$EXPORT/scene.mjb" ]] || { echo "ポリシーがありません: $EXPORT"; exit 1; }
if [[ -f "$EXPORT/SHA256SUMS" ]]; then (cd "$EXPORT" && sha256sum --quiet -c SHA256SUMS) || { echo "ポリシーのハッシュが一致しません: $EXPORT"; exit 1; }; fi
echo "ポリシー: $EXPORT"
URDF="$HOME/.cache/ai_worker/vr_preview/robot.urdf"
[[ -f "$URDF" ]] || { echo "モデルがありません: $URDF (./preview_vr.sh --refresh-model で取得)"; exit 1; }
[[ -x "$VENV_PY" ]] || { echo "mjlab venv がありません: $VENV_PY"; exit 1; }
RVIZ=1
if [[ "${1:-}" == "--no-rviz" ]]; then RVIZ=0; shift; fi
set +u
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0   # the robot's domain
unset ROS_LOCALHOST_ONLY
export PYTHONPATH="$REPO_DIR/ffw_teleop${PYTHONPATH:+:$PYTHONPATH}"
pids=()
cleanup() { trap - EXIT INT TERM; for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
trap 'exit 130' INT TERM
PYTHONPATH="$REPO_DIR/ffw_teleop" "$VENV_PY" -m ffw_teleop.knife_policy_runner --sim-repo "$SIM_REPO" --urdf "$URDF" --export "$EXPORT" "$@" &
pids+=("$!")
sleep 3
/usr/bin/python3 -m ffw_teleop.knife_policy_ros &
pids+=("$!")
if [[ $RVIZ == 1 ]]; then
  /usr/bin/python3 -m ffw_teleop.knife_rviz_bridge --no-joint-states &
  pids+=("$!")
  rviz2 -d "$REPO_DIR/ffw_teleop/config/knife_policy.rviz" > /dev/null 2>&1 &
  pids+=("$!")
fi
echo "シャドーモードで起動しました(指令は送りません)。状態: ros2 topic echo /knife_policy/status"
wait "${pids[0]}"
