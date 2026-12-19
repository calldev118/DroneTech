#!/bin/bash
# px4_sitl.sh - install, build and start PX4 SITL in WSL2 Ubuntu (section 3.5).
# First time:  bash px4_sitl.sh install      (about 30-60 minutes, needs internet)
# Every time:  bash px4_sitl.sh run          (Gazebo x500 quadcopter, opens a 3D window)
#              bash px4_sitl.sh light        (SIH: no 3D window, lighter on RAM)
set -e
case "$1" in
install)
    cd ~
    git clone https://github.com/PX4/PX4-Autopilot.git --recursive
    cd PX4-Autopilot
    git checkout v1.18.0 && git submodule update --init --recursive        # the release used in this book
    bash ./Tools/setup/ubuntu.sh
    echo "Now run in PowerShell:  wsl --shutdown   then open Ubuntu again and run:  bash px4_sitl.sh run"
    ;;
run)
    cd ~/PX4-Autopilot
    make px4_sitl gz_x500
    ;;
light)
    cd ~/PX4-Autopilot
    make px4_sitl_sih sihsim_quadx
    ;;
*)
    echo "usage: bash px4_sitl.sh install|run|light"
    ;;
esac
