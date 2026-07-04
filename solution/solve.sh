#!/usr/bin/env bash
# Oracle solution. The reference paths were computed offline (no time limit) with
# multi-restart RRT-Connect + shortcutting and verified collision-free; they are
# the ground-truth human-expert solve. Emit them as the answer.
set -euo pipefail
mkdir -p /output
cp "$(dirname "$0")/oracle_paths.json" /output/paths.json
echo "wrote /output/paths.json (oracle)"
