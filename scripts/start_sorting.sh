#!/bin/bash
# Same as the Start button in the C2 Control panel (ros2 launch c2_bringup lab.launch.py must be running).
ROOT="${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
source /opt/ros/humble/setup.bash; source $ROOT/install/setup.bash
echo "Sorting starts. Hand on the E-stop."
ros2 service call /task_manager/command custom_interfaces/srv/TaskCommand "{command: start}"
echo "Stop after this fastener:  ros2 service call /task_manager/command custom_interfaces/srv/TaskCommand \"{command: stop}\""
