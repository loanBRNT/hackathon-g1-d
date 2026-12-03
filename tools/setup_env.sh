#!/usr/bin/env bash
# Create the local venv (.venv) on our PC (Ubuntu, connected to the robot by Ethernet). Nothing is
# installed on the robot.
#   ./tools/setup_env.sh --robot    # control code + RealSense
#   ./tools/setup_env.sh --sim      # + MuJoCo simulator and tests
# Python 3.10: the SDK needs cyclonedds==0.10.2, which has pre-built wheels for it; if pip tries to build
# it ("Could not locate cyclonedds"), see the SDK's README.
set -euo pipefail
cd "$(dirname "$0")/.."

SDK_URL=https://github.com/unitreerobotics/unitree_sdk2_python.git
SDK_COMMIT=814556d15970dd2ecf1c9984e845ca02ab07e206   # 2026-09-21
SDK_DIR=third_party/unitree_sdk2_python

case "${1:-}" in
    --sim) EXTRA="[sim]" ;;
    --robot) EXTRA="[robot]" ;;
    *) echo "usage: $0 --sim | --robot"; exit 1 ;;
esac

if command -v uv >/dev/null; then
    [[ -d .venv ]] || uv venv --python 3.10 .venv
    PIP="uv pip install --python .venv/bin/python"
else
    [[ -d .venv ]] || python3.10 -m venv .venv
    .venv/bin/python -m pip install --upgrade pip
    PIP=".venv/bin/python -m pip install"
fi

# Unitree SDK: editable install from a pinned clone (a plain "pip install git+..." drops the CRC .so files).
if [[ ! -d "$SDK_DIR/.git" ]]; then
    git clone "$SDK_URL" "$SDK_DIR"
fi
git -C "$SDK_DIR" fetch --depth 1 origin "$SDK_COMMIT" 2>/dev/null || true
git -C "$SDK_DIR" checkout -q "$SDK_COMMIT"
$PIP "cyclonedds==0.10.2"
$PIP -e "$SDK_DIR"

$PIP -e ".$EXTRA"
echo "OK: source .venv/bin/activate"
