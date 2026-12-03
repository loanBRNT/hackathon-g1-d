#!/usr/bin/env bash
# Create the local venv (.venv) on our PC (Ubuntu, connected to the robot by Ethernet). Nothing is installed
# on the robot.
#   ./tools/setup_env.sh          # exact versions of requirements.txt, then this package
#   ./tools/setup_env.sh --sim    # + simulator dependencies (development only)
# Python 3.10: the SDK needs cyclonedds==0.10.2, which has pre-built wheels for it.
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ ! -d .venv ]]; then
    if command -v uv >/dev/null; then uv venv --seed --python 3.10 .venv; else python3.10 -m venv .venv; fi
fi
PIP=(.venv/bin/python -m pip install)
"${PIP[@]}" --src .venv/src -r requirements.txt
if [[ "${1:-}" == "--sim" ]]; then "${PIP[@]}" -e ".[sim]"; else "${PIP[@]}" --no-deps -e .; fi
echo "OK: source .venv/bin/activate"
