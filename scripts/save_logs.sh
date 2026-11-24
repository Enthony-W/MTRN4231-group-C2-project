#!/bin/bash
# Copies the logs of the latest ros2 launch run (c2_bringup lab / sim) into
# logs/ in the repo, so they can be read outside the container / lab PC.
#   bash scripts/save_logs.sh
# ROS writes them to ~/.ros/log/<date-time-host-pid>/ (launch.log = everything
# the launch printed, plus one file per process).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LATEST=$(ls -td ~/.ros/log/*/ 2>/dev/null | head -1)
[ -n "$LATEST" ] || { echo "no logs in ~/.ros/log"; exit 1; }
rm -rf "$ROOT/logs"; mkdir -p "$ROOT/logs"
cp -r "$LATEST"* "$ROOT/logs/"
echo "copied $LATEST -> logs/ ($(ls "$ROOT/logs" | wc -l) files, main one: logs/launch.log)"
