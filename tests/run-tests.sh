#!/usr/bin/env bash
# Verifier entrypoint. Exits 0 iff ALL instances pass.
set -uo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$(pwd):${PYTHONPATH:-}"
export SOLUTION_PATH="${SOLUTION_PATH:-/output/paths.json}"
python3 verify_paths.py
