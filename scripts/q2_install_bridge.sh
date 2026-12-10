#!/usr/bin/env bash
set -euo pipefail
# Run in the Q2 container only. No host package changes, sudo or image rebuild.
test -f /.dockerenv
df -h /
apt-get update
apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge
