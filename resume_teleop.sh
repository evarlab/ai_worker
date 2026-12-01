#!/usr/bin/env bash
# Resume the stopped command gates; do not reboot hardware or the Quest server.
set -eo pipefail
if [[ "${1:-}" == '--help' || "${1:-}" == '-h' ]]; then
    echo 'usage: ./resume_teleop.sh [--keep-current]'
    echo '通常: 両腕を登録済みの待機姿勢へゆっくり移動し、VR基準を登録して追従開始。'
    echo '--keep-current: 腕を初期姿勢へ動かさず、現在の姿勢でVR基準を登録して追従開始。'
    exit 0
fi
KEEP_CURRENT_POSE=false
if [[ $# -eq 1 && "$1" == --keep-current ]]; then
    KEEP_CURRENT_POSE=true
elif [[ $# -ne 0 ]]; then
    echo 'usage: ./resume_teleop.sh [--keep-current]' >&2
    exit 2
fi
source "$(dirname "${BASH_SOURCE[0]}")/ffw_teleop/scripts/session_log.sh"
teleop_session_log "$@"
source /opt/ros/jazzy/setup.bash
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="$REPO_DIR/ffw_teleop${PYTHONPATH:+:$PYTHONPATH}"
OPERATION_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/ai_worker"
mkdir -p "$OPERATION_DIR"
exec 8>"$OPERATION_DIR/resume.lock"
flock -n 8 || { echo '7番の開始処理が実行中です。中止は8番。' >&2; exit 1; }
export AI_WORKER_OPERATION_FILE="$OPERATION_DIR/stop-generation"
export AI_WORKER_OPERATION_TOKEN="$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)"
echo "$$" > "$OPERATION_DIR/resume.pid"
cleanup_operation() {
    operation_status=$?
    rm -f "$OPERATION_DIR/resume.pid"
    if [[ "$operation_status" -ne 0 ]]; then
        bash "$REPO_DIR/stop_teleop.sh" || true
    fi
    if [[ "$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)" != "$AI_WORKER_OPERATION_TOKEN" ]]; then
        systemctl --user stop contactglove-sharpa.service || true
    fi
}
trap cleanup_operation EXIT
trap 'exit 130' INT TERM
systemctl --user stop contactglove-sharpa.service
# Start disabled to discover inputs/feedback while arm checks run.
systemctl --user start contactglove-sharpa.service
ROBOT="${AI_WORKER_SSH_HOST:-robotis@ffw-snpr48a1130.local}"
SOCKET="${AI_WORKER_SSH_SOCKET:-/tmp/contactglove-aiworker-ssh}"
ssh_status=0
timeout --foreground 25 ssh -S "$SOCKET" -o ConnectTimeout=3 \
    -o ServerAliveInterval=2 -o ServerAliveCountMax=2 "$ROBOT" 'docker exec -i ai_worker bash -lc '\''source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
source /workspace/contactgrove_sharpa/install/setup.bash
/usr/bin/python3 -'\''' < "$REPO_DIR/ffw_teleop/ffw_teleop/vr_processes.py" || ssh_status=$?
if [[ "$ssh_status" -ne 0 ]]; then
    echo '再開できません: AI Workerへの接続、または5番の腕IKを確認してください。' >&2
    exit "$ssh_status"
fi
/usr/bin/python3 - <<'PY'
import rclpy
import time
from std_srvs.srv import SetBool
rclpy.init(domain_id=0)
node = rclpy.create_node('resume_teleop_once')
client = node.create_client(SetBool, '/sharpa_vr_bridge/enable')
success = False
try:
    if not client.wait_for_service(timeout_sec=10):
        raise RuntimeError('腕ブリッジのサービスがありません。起動手順を確認してください')
    # Always discard the previous relative reference, including when already
    # following. A second press of Enter must mean "use this VR pose now".
    # A just-restarted DDS service may be discovered before its response path
    # is matched. Retrying the idempotent disabled request never starts motion.
    for attempt in range(3):
        stop_future = client.call_async(SetBool.Request(data=False))
        rclpy.spin_until_future_complete(node, stop_future, timeout_sec=3)
        if stop_future.done() and stop_future.result().success:
            break
        if not stop_future.done():
            stop_future.cancel()
        if attempt == 2:
            raise RuntimeError('腕ブリッジの保持応答を確認できません。追従は開始しません')
        print('腕ブリッジとの接続確認を再試行しています（追従停止のまま）。', flush=True)
        rclpy.spin_once(node, timeout_sec=.2)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
[[ "$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)" == "$AI_WORKER_OPERATION_TOKEN" ]] || exit 130
hand_status=0
timeout --foreground 85 ssh -S "$SOCKET" -o ConnectTimeout=3 \
    -o ServerAliveInterval=2 -o ServerAliveCountMax=2 "$ROBOT" 'docker exec -i ai_worker bash -lc '\''source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
exec /usr/bin/python3 - ai-worker-hand-recovery --recover'\''' < "$REPO_DIR/ffw_teleop/ffw_teleop/hand_recovery.py" || hand_status=$?
if [[ "$hand_status" -ne 0 ]]; then
    echo 'ハンドの復旧・開始確認に失敗しました。腕・指の追従は開始しません。' >&2
    exit "$hand_status"
fi
[[ "$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)" == "$AI_WORKER_OPERATION_TOKEN" ]] || exit 130
/usr/bin/python3 - <<'PY'
import json
import time
import rclpy
from std_srvs.srv import Trigger
rclpy.init(domain_id=0)
node = rclpy.create_node('check_vr_before_initial_pose')
client = node.create_client(Trigger, '/sharpa_vr_bridge/status')
try:
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('腕ブリッジの状態確認ができません。修正版を起動してください')
    end = time.monotonic()+3
    while True:
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise RuntimeError('Questの準備確認に応答がありません')
        result = future.result()
        if result.success:
            print('Questの現在のセッション・左右追跡を確認しました。', flush=True)
            break
        if time.monotonic() >= end:
            raise RuntimeError('追従は開始しません: '+json.loads(result.message)['reason'])
        rclpy.spin_once(node, timeout_sec=.1)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
[[ "$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)" == "$AI_WORKER_OPERATION_TOKEN" ]] || exit 130
if [[ "$KEEP_CURRENT_POSE" == true ]]; then
    echo '現在の腕姿勢を保持し、この姿勢でVR基準を登録します。'
else
    /usr/bin/python3 -m ffw_teleop.initialize_arms \
        --target-file "${AI_WORKER_START_POSE_FILE:-$REPO_DIR/ffw_teleop/config/teleop_start_pose.json}" \
        --minimum-duration 3 --maximum-speed 0.16 --head-down-deg 30
fi
/usr/bin/python3 - <<'PY'
import os
import json
from pathlib import Path
import rclpy
import time
from std_srvs.srv import SetBool, Trigger
rclpy.init(domain_id=0)
node = rclpy.create_node('start_vr_after_initial_pose')
client = node.create_client(SetBool, '/sharpa_vr_bridge/enable')
success = False
def check_cancelled():
    path = Path(os.environ['AI_WORKER_OPERATION_FILE'])
    token = path.read_text().strip() if path.exists() else ''
    if token != os.environ['AI_WORKER_OPERATION_TOKEN']:
        raise RuntimeError('8番で停止されました。追従は開始しません')
try:
    check_cancelled()
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('腕ブリッジが停止しています')
    # Give a restarted gate a short window to discover existing pose publishers.
    deadline = time.monotonic()+3.
    while True:
        check_cancelled()
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise RuntimeError('腕の開始応答がありません')
        result = future.result()
        if result.success or time.monotonic() >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=.1)
    print(result.message, flush=True)
    success = result.success
    if success:
        print('今のVRの位置・向きを、開始時のロボット姿勢へ合わせて登録しました。', flush=True)
        print('左右の腕IKの出力を待っています。開始完了まで両手を開始姿勢で保持してください。', flush=True)
        status = node.create_client(Trigger, '/sharpa_vr_bridge/status')
        if not status.wait_for_service(timeout_sec=3):
            raise RuntimeError('腕の出力状態を確認できません。指も開始しません')
        deadline = time.monotonic()+7
        while True:
            check_cancelled()
            future = status.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            if not future.done():
                raise RuntimeError('腕の出力確認に応答がありません')
            state = json.loads(future.result().message)
            if not state['active']:
                raise RuntimeError('腕が停止しました。指も開始しません: '+state['last_stop_reason'])
            if state.get('arm_output_ready'):
                print('左右の腕IKから実際の出力を確認しました。', flush=True)
                break
            if time.monotonic() > deadline:
                raise RuntimeError('左右の腕IK出力がありません。指も開始しません')
            rclpy.spin_once(node, timeout_sec=.1)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
raise SystemExit(0 if success else 1)
PY
[[ "$(cat "$AI_WORKER_OPERATION_FILE" 2>/dev/null || true)" == "$AI_WORKER_OPERATION_TOKEN" ]] || exit 130
systemctl --user start contactglove-sharpa.service
/usr/bin/python3 - <<'PY'
import os
from pathlib import Path
import rclpy
from std_srvs.srv import SetBool
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
rclpy.init(domain_id=0)
node = rclpy.create_node('resume_fingers_once')
client = node.create_client(SetBool, '/contactglove_sharpa/enable')
success = False
try:
    path = Path(os.environ['AI_WORKER_OPERATION_FILE'])
    if (path.read_text().strip() if path.exists() else '') != os.environ['AI_WORKER_OPERATION_TOKEN']:
        raise RuntimeError('8番で停止されました。指の追従は開始しません')
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('指ブリッジのサービスがありません')
    coupling = node.create_client(SetParameters, '/contactglove_sharpa/set_parameters')
    if not coupling.wait_for_service(timeout_sec=3):
        raise RuntimeError('腕停止時の指停止設定を確認できません')
    request = SetParameters.Request(parameters=[Parameter(name='require_arm_following',
        value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True))])
    future = coupling.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
    if not future.done() or not all(r.successful for r in future.result().results):
        raise RuntimeError('腕停止時の指停止設定に失敗しました')
    import time
    deadline = time.monotonic()+8.
    while True:
        if (path.read_text().strip() if path.exists() else '') != os.environ['AI_WORKER_OPERATION_TOKEN']:
            raise RuntimeError('8番で停止されました。指の追従は開始しません')
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise RuntimeError('指の開始応答がありません')
        result = future.result()
        if result.success or time.monotonic() >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=.1)
    print('指: '+result.message, flush=True)
    success = result.success
finally:
    node.destroy_node()
    rclpy.try_shutdown()
raise SystemExit(0 if success else 1)
PY
echo '腕・指の追従を有効にしました。停止: ./stop_teleop.sh'
