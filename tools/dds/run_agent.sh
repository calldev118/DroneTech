#!/bin/bash
# Run the Micro XRCE-DDS Agent v3.0.2 built in this folder against Debian's Fast DDS 3.1
# (unpacked, not installed, into root/). Arguments go to the agent, e.g. udp4 -p 8888
D=$(cd "$(dirname "$0")"; pwd)
export LD_LIBRARY_PATH="$D/agent/lib:$D/root/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$D/agent/bin/MicroXRCEAgent" "$@"
