#!/bin/bash
# Rebuild tools/dds (Chapter 30) without sudo: build the Micro XRCE-DDS Agent v3.0.2 into
# agent/, then run it with run_agent.sh. Needs git, cmake, ninja and g++.
#
# Debian 13 (the book's machine): unpack Debian's Fast DDS 3.1 packages into root/ (not
# installed) and build the agent against them.
# Ubuntu 24.04 has only Fast DDS 2.11 (libfastrtps), so there, or with SUPERBUILD=1, the
# agent's own "superbuild" downloads Fast DDS and Fast CDR and builds them too (about
# 20 minutes on two cores). It needs the asio and TinyXML-2 headers once:
#   sudo apt install -y libasio-dev libtinyxml2-dev   (OpenSSL optional)
set -euo pipefail
D=$(cd "$(dirname "$0")"; pwd)
cd "$D"
JOBS=${JOBS:-2}
[ -d src ] || git clone -q --depth 1 -b v3.0.2 \
    https://github.com/eProsima/Micro-XRCE-DDS-Agent.git src

debian_packages() {
    mkdir -p deb root
    (cd deb && apt-get download libfastdds-dev libfastdds3.1 libfastcdr-dev libfastcdr2 \
        libfoonathan-memory-dev libfoonathan-memory0.7.3t64 libasio-dev libtinyxml2-dev \
        libtinyxml2-11 libspdlog-dev libspdlog1.15 libfmt-dev libfmt10 libssl-dev) \
        >/dev/null 2>&1
}

if [ "${SUPERBUILD:-0}" != 1 ] && debian_packages; then
    for f in deb/*.deb; do dpkg -x "$f" root; done
    R="$D/root/usr"
    cmake -S src -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
        -DUAGENT_USE_SYSTEM_LOGGER=OFF -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF \
        -DUAGENT_CED_PROFILE=OFF -DUAGENT_BUILD_EXECUTABLE=ON \
        -DCMAKE_PREFIX_PATH="$R;$R/lib/x86_64-linux-gnu/cmake" \
        -DCMAKE_CXX_FLAGS="-isystem $R/include/x86_64-linux-gnu" \
        -DCMAKE_INSTALL_PREFIX="$D/agent"
    nice -n 10 cmake --build build -j "$JOBS"
    cmake --install build
else
    echo "Debian 13's Fast DDS packages are not available here: building Fast DDS from source"
    cmake -S src -B build-super -DCMAKE_BUILD_TYPE=Release \
        -DUAGENT_SUPERBUILD=ON -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF \
        -DUAGENT_BUILD_EXECUTABLE=ON -DCMAKE_INSTALL_PREFIX="$D/agent" \
        ${CMAKE_PREFIX_PATH:+-DCMAKE_PREFIX_PATH="$CMAKE_PREFIX_PATH"}
    nice -n 10 cmake --build build-super -j "$JOBS"
    cmake --install build-super          # the agent, Fast DDS and Fast CDR into agent/
fi
"$D/run_agent.sh" -h 2>&1 | head -3 || true     # the agent's -h exits with 1
echo "Built: $D/agent/bin/MicroXRCEAgent (run it with tools/dds/run_agent.sh)"
