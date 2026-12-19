#!/bin/bash
# ardupilot_sitl.sh - install, build and start ArduCopter SITL in WSL2 Ubuntu (section 3.5).
# First time:  bash ardupilot_sitl.sh install     (about 30-60 minutes, needs internet)
# Every time:  bash ardupilot_sitl.sh run
set -e
case "$1" in
install)
    cd ~
    git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
    cd ardupilot
    git checkout Copter-4.7.3 && git submodule update --init --recursive   # the release used in this book
    Tools/environment_install/install-prereqs-ubuntu.sh -y
    echo "Now close this terminal, open a new one, and run:  bash ardupilot_sitl.sh run"
    ;;
run)
    . ~/.profile                                   # puts sim_vehicle.py and MAVProxy on the PATH
    cd ~/ardupilot/ArduCopter
    # -w wipes old parameters (first run only is enough); --console and --map open two windows (WSLg).
    # Under WSL2, sim_vehicle.py also sends MAVLink to Windows on UDP 14550 for QGroundControl
    # or Mission Planner.  Your own scripts can connect to tcp:127.0.0.1:5762.
    sim_vehicle.py -v ArduCopter --console --map -w
    ;;
*)
    echo "usage: bash ardupilot_sitl.sh install|run"
    ;;
esac
