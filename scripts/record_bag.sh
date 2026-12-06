#!/usr/bin/env bash
# Record all ROS 2 topics into a dedicated bags/ folder.
# Usage:
#   ./scripts/record_bag.sh                 # saves to bags/f1tenth_run_01
#   ./scripts/record_bag.sh my_run_name     # saves to bags/my_run_name

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS_DIR="${REPO_ROOT}/bags"
RUN_NAME="${1:-f1tenth_run_01}"
OUT_PATH="${BAGS_DIR}/${RUN_NAME}"

mkdir -p "${BAGS_DIR}"

echo "Recording all topics to: ${OUT_PATH}"
echo "Press Ctrl+C to stop recording."
echo ""
echo "After recording, inspect and replay with:"
echo "  ros2 bag info ${OUT_PATH}"
echo "  ros2 bag play ${OUT_PATH}"
echo "  ros2 bag play ${OUT_PATH} --rate 0.5"
echo ""

ros2 bag record -a -o "${OUT_PATH}"
