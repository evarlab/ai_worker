#!/usr/bin/env bash
set -eo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
export PYTHONPATH="$REPO_DIR/ffw_teleop${PYTHONPATH:+:$PYTHONPATH}"
# GUI is the default; retain the numeric wizard for scripted/legacy use.
if [[ "${1:-}" == --terminal ]]; then
    shift
    exec /usr/bin/python3 -m ffw_teleop.pinch_calibration "$@"
fi
GUI_PYTHON="${AI_WORKER_PINCH_PYTHON:-$HOME/.local/share/ai_worker/human-demo-venv/bin/python}"
if [[ ! -x "$GUI_PYTHON" ]]; then GUI_PYTHON=/usr/bin/python3; fi
exec "$GUI_PYTHON" -m ffw_teleop.pinch_gui "$@"
