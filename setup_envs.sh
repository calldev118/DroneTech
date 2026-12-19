#!/bin/bash
# setup_envs.sh - make the book's Python environments inside ~/DroneTech (Appendix I).
#
#   cd ~/DroneTech
#   bash labs/ch03/setup/install_tools.sh     # Chapter 3 first: compilers, Git, ~/dt-venv
#   bash setup_envs.sh                        # tools/venv and tools/sitl/venv
#   bash setup_envs.sh --ml                   # also tools/ml/venv for Chapter 33 (1.5 GB)
#
# tools/venv     the main environment. If Chapter 3's ~/dt-venv exists, tools/venv becomes a
#                link to it, so both names are one environment (Appendix I's bridge).
# tools/sitl/venv  for the labs that fly ArduPilot or PX4 in simulation.
# tools/ml/venv    PyTorch for the CPU, ONNX Runtime and OpenCV (Chapter 33).
#
# Safe to run again: it only adds what is missing. Set PYTHON to choose the interpreter
# (default python3; the book used 3.13, Ubuntu 24.04 has 3.12, both work).
set -euo pipefail
cd "$(dirname "$0")"
PY=${PYTHON:-python3}
ML=0
[ "${1:-}" = "--ml" ] && ML=1

"$PY" -c 'import sys; assert sys.version_info >= (3, 10), "Python 3.10 or later needed"'

# A ZIP unpacked on Windows, or files uploaded through a web page, lose the mark that
# lets a shell script run as a program: give it back.
find labs tools/freecad tools/kicad tools/dds -name '*.sh' -exec chmod +x {} + 2>/dev/null || true

make_venv() {                       # make_venv <folder>
    if [ ! -x "$1/bin/python" ]; then
        echo "== making $1"
        mkdir -p "$(dirname "$1")"
        "$PY" -m venv "$1"
    fi
    "$1/bin/python" -m pip install --quiet --upgrade pip
}

echo "== 1. tools/venv: the main environment (~/dt-venv)"
if [ ! -e tools/venv ] && [ -x "$HOME/dt-venv/bin/python" ]; then
    mkdir -p tools
    ln -s "$HOME/dt-venv" tools/venv
    echo "   tools/venv -> $HOME/dt-venv"
fi
make_venv tools/venv
tools/venv/bin/pip install -r requirements/venv.txt

echo "== 2. tools/sitl/venv: the simulation labs"
make_venv tools/sitl/venv
tools/sitl/venv/bin/pip install -r requirements/sitl-venv.txt
PX4_REQ=tools/sitl/PX4-Autopilot/Tools/setup/requirements.txt
if [ -f "$PX4_REQ" ]; then
    echo "   adding PX4's build requirements (Chapter 26 builds PX4 with this Python)"
    tools/sitl/venv/bin/pip install -r "$PX4_REQ"
fi

if [ "$ML" = 1 ]; then
    echo "== 3. tools/ml/venv: Chapter 33 (PyTorch for the CPU, about 1.5 GB)"
    make_venv tools/ml/venv
    tools/ml/venv/bin/pip install --index-url https://download.pytorch.org/whl/cpu \
        torch==2.16.0 torchvision==0.29.2
    tools/ml/venv/bin/pip install -r requirements/ml-venv.txt
fi

echo "Done. Check one chapter, for example:"
echo "   tools/sitl/venv/bin/python labs/ch25/check_tools.py"
