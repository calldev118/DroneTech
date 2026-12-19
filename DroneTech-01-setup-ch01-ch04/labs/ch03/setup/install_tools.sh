#!/bin/bash
# install_tools.sh - everything the book needs inside WSL2 Ubuntu 24.04 (Chapter 3).
# Run once:  bash labs/ch03/setup/install_tools.sh
# Safe to run again; it only adds what is missing.
set -e

echo "== 1. Ubuntu packages (compilers, Git, Python tools) =="
sudo apt update
sudo apt install -y build-essential gdb cmake ninja-build git git-lfs \
    python3 python3-venv python3-pip python3-dev \
    curl wget unzip htop tree usbutils

echo "== 2. The book's Python virtual environment: ~/dt-venv =="
if [ ! -d "$HOME/dt-venv" ]; then
    python3 -m venv "$HOME/dt-venv"
fi
"$HOME/dt-venv/bin/pip" install --upgrade pip
"$HOME/dt-venv/bin/pip" install numpy scipy matplotlib pandas pymavlink pyserial jupyterlab

echo "== 3. Activate it automatically in every new terminal =="
grep -q "dt-venv/bin/activate" "$HOME/.bashrc" || \
    echo 'source "$HOME/dt-venv/bin/activate"' >> "$HOME/.bashrc"

echo "Done. Open a new terminal, then run:  python3 labs/ch03/setup/check_setup.py"
