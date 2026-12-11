#!/usr/bin/env bash
set -euo pipefail
# The world already contains x500_0; PX4 attaches without spawning a second drone.
export GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:${GZ_CONFIG_PATH}}"
gz sim -r -s --headless-rendering /workspace/simulation/q2/generated/worlds/q2_balloons.sdf &
MicroXRCEAgent udp4 -p 8888 &
sleep 3
exec px4-gazebo
