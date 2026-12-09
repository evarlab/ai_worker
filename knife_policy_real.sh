#!/usr/bin/env bash
# Knife-cutting student policy on the real robot, run from this PC. SHADOW MODE by default:
# the policy runs on the live /joint_states and RViz shows its targets; nothing is sent until
#   ros2 service call /knife_policy/enable_commands std_srvs/srv/SetBool "{data: true}"
# See ffw_teleop/KNIFE_POLICY.md for the procedure.
#   ./knife_policy_real.sh [--no-rviz] [runner options, e.g. --export DIR]
#   KNIFE_CONDITION=proposed|no_depth|no_lag|fixed  [KNIFE_RUNNER_ONLY=1]  ./knife_policy_real.sh ...
set -eo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$REPO_DIR/ffw_teleop/scripts/session_log.sh"
teleop_session_log "$@"
SIM_REPO="${FFW_SHARPA_SIM:-$HOME/ffw_sharpa_sim}"
VENV_PY="${KNIFE_POLICY_PYTHON:-$HOME/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python}"
# Frozen copy of the policy (the learning side re-exports to the same deploy/ path)
# Comparison runs: KNIFE_CONDITION=proposed|no_depth|no_lag|fixed picks the export (+ baseline option)
# and labels each episode log; see "比較実験" in ffw_teleop/KNIFE_POLICY.md.
COND_ARGS=()
case "${KNIFE_CONDITION:-}" in
  "") ;;
  proposed) EXPORT_DEFAULT="$HOME/knife_policies/knife_tall_lag_handle3_depth_student" ;;
  no_depth) EXPORT_DEFAULT="$HOME/knife_policies/knife_tall_lag_handle3_student" ;;
  no_lag)   EXPORT_DEFAULT="$HOME/knife_policies/${KNIFE_NO_LAG_EXPORT:-knife_slice_student_it3000}" ;;
  fixed)    EXPORT_DEFAULT="$HOME/knife_policies/knife_tall_lag_handle3_student"
            COND_ARGS=(--fixed-action "${KNIFE_FIXED_ACTION:-0.5,0,0,0.5}") ;;
  *) echo "KNIFE_CONDITION は proposed / no_depth / no_lag / fixed のどれか: ${KNIFE_CONDITION}"; exit 1 ;;
esac
[[ -n "${KNIFE_CONDITION:-}" ]] && COND_ARGS+=(--condition "$KNIFE_CONDITION")
EXPORT="${KNIFE_POLICY_EXPORT:-${EXPORT_DEFAULT:-$HOME/knife_policies/knife_tall_lag_handle3_student}}"
[[ -f "$EXPORT/policy.pt" && -f "$EXPORT/meta.json" && -f "$EXPORT/scene.mjb" ]] || { echo "ポリシーがありません: $EXPORT"; exit 1; }
if [[ -f "$EXPORT/SHA256SUMS" ]]; then (cd "$EXPORT" && sha256sum --quiet -c SHA256SUMS) || { echo "ポリシーのハッシュが一致しません: $EXPORT"; exit 1; }; fi
echo "ポリシー: $EXPORT${KNIFE_CONDITION:+  (条件: $KNIFE_CONDITION ${COND_ARGS[*]})}"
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
# Comparison runs swap the runner per condition and keep the ROS node / RViz (and its plan):
#   terminal 1: KNIFE_NO_RUNNER=1 ./knife_policy_real.sh
#   terminal 2: KNIFE_CONDITION=<name> KNIFE_RUNNER_ONLY=1 ./knife_policy_real.sh <runner options>   (Ctrl-C, next)
if [[ "${KNIFE_NO_RUNNER:-0}" != 1 ]]; then
  PYTHONPATH="$REPO_DIR/ffw_teleop" "$VENV_PY" -m ffw_teleop.knife_policy_runner --sim-repo "$SIM_REPO" --urdf "$URDF" --export "$EXPORT" "${COND_ARGS[@]}" "$@" &
  pids+=("$!")
  if [[ "${KNIFE_RUNNER_ONLY:-0}" == 1 ]]; then
    echo "ランナーだけ起動しました(ROS ノードは別に起動済みのもの)。plan 済みなら prepare から続けられます。"
    wait "${pids[0]}"; exit
  fi
  sleep 3
fi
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
