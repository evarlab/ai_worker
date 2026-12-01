#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$HERE/rosbag"
gh release download recording-20261201-091543 --repo evarlab/ai_worker --pattern 'rosbag_*.mcap' --dir "$HERE/rosbag" --skip-existing
cd "$HERE"
sha256sum -c SHA256SUMS
