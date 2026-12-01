#!/usr/bin/env bash
set -eo pipefail
cd /home/koki/ai_worker
source ffw_teleop/scripts/session_log.sh
teleop_session_log "$@"
exec 8>/home/koki/.cache/ai_worker/resume.lock
flock -n 8 || { echo '他の開始・移動処理が実行中です'; exit 1; }
bash stop_teleop.sh
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="/home/koki/ai_worker/ffw_teleop${PYTHONPATH:+:$PYTHONPATH}"
export AI_WORKER_OPERATION_FILE=/home/koki/.cache/ai_worker/stop-generation
export AI_WORKER_OPERATION_TOKEN="$(cat "$AI_WORKER_OPERATION_FILE")"
/usr/bin/python3 -m ffw_teleop.initialize_arms --target-file /home/koki/.local/state/ai_worker/startup/1796088767380879402/teleop_start_pose.json --minimum-duration 3 --maximum-speed 0.16
[[ "$(cat "$AI_WORKER_OPERATION_FILE")" == "$AI_WORKER_OPERATION_TOKEN" ]] || exit 130
ssh -tt -S /tmp/contactglove-aiworker-ssh -o ConnectTimeout=3 -o ServerAliveInterval=2 -o ServerAliveCountMax=2 robotis@ffw-snpr48a1130.local "docker exec -it ai_worker bash -lc 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; source /workspace/contactgrove_sharpa/install/setup.bash; exec /usr/bin/python3 -m ffw_teleop.replay_rosbag --real --arms-and-fingers --rate 1 /workspace/contactgrove_sharpa/recordings/20261120-091543-1795166143401308016'"
flock -u 8
echo '再生処理が終了しました。テレオペは停止したままです。'
read -r -p 'Enterで閉じます。'
