#!/bin/bash
# IN THE LAB (Linux PC on the robot network): real UR5e + real magnet + cameras,
# controlled from the C2 control panel in RViz.
#   PICK_Z=0.015 bash scripts/run_lab.sh [ROBOT_IP] [ARDUINO_PORT]
# Defaults: 192.168.0.100  /dev/ttyACM0
# PICK_Z   = magnet face height above the table when picking (tray floor + part), m
# OVERHEAD = overhead camera source if not camera:1, e.g. OVERHEAD=camera:/dev/video4
# GUARD    = false to run without the workspace guard (overhead camera watching
#            for a person's arm). With it on, the arm will not move until the
#            guard has seen table markers 7-10
# Nothing moves until you press a button in the panel (or run lab_checks.sh).
ROBOT_IP=${1:-192.168.0.100}
PORT=${2:-/dev/ttyACM0}
PICK_Z=${PICK_Z:-0.015}
OVERHEAD=${OVERHEAD:-camera:1}
GUARD=${GUARD:-true}
# the repo root = the colcon workspace (scripts/ is inside it); override with WS=...
ROOT="${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
WS=$ROOT
SRC="source /opt/ros/humble/setup.bash; source $WS/install/setup.bash"

(cd $WS && source /opt/ros/humble/setup.bash && colcon build 2>&1 | grep -E "Finished|Failed|Summary")
[ -e "$PORT" ] || echo "WARNING: $PORT not found - is the Arduino plugged in? (ls /dev/ttyACM* /dev/ttyUSB*)"
ping -c1 -W2 $ROBOT_IP >/dev/null || echo "WARNING: cannot ping the robot at $ROBOT_IP"
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null

tmux kill-session -t c2 2>/dev/null
# RViz + the control panel first, then everything else at once: nothing waits
# for anything else. The panel's device table (top left) turns green as each
# part connects: Robot when the UR driver talks to the robot, End Effector when
# the Arduino answers, the cameras when they publish. Restart one part on its
# own from its tmux window (Ctrl+C, Up, Enter) without touching the others
tmux new-session -d -s c2 -n gui "bash -c '$SRC; ros2 launch c2_control_panel control_gui.launch.py; exec bash'"
tmux new-window -t c2 -n robot    "bash -c '$SRC; ros2 launch actuation actuation.launch.py robot_ip:=$ROBOT_IP gripper_port:=$PORT rviz:=false workspace_guard:=$GUARD; exec bash'"
tmux new-window -t c2 -n camera   "bash -c '$SRC; ros2 launch fastener_detector fastener_detector.launch.py; exec bash'"
tmux new-window -t c2 -n bins     "bash -c '$SRC; ros2 launch fastener_detector bin_tags.launch.py; exec bash'"
tmux new-window -t c2 -n overhead "bash -c '$SRC; ros2 launch fastener_detector overhead_camera.launch.py source:=$OVERHEAD; exec bash'"
[ "$GUARD" = true ] && tmux new-window -t c2 -n guard "bash -c '$SRC; ros2 launch fastener_detector workspace_guard.launch.py image_topic:=/overhead_camera/image_raw; exec bash'"
tmux new-window -t c2 -n visual   "bash -c '$SRC; ros2 launch visualisation visualisation.launch.py; exec bash'"
tmux new-window -t c2 -n task     "bash -c '$SRC; ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false pick_z:=$PICK_Z; exec bash'"
echo "Started everything. RViz opens with the C2 Control panel."
echo ">>> When the robot window says it is waiting for the robot (about 20 s),"
echo ">>> press Play on the pendant (program with the External Control URCap) <<<"
echo "    Robot turns green in the panel's device table once the driver is connected."
echo
echo "Started (pick_z = $PICK_Z m). In the C2 Control panel:"
echo "  0. Bins tab: the marker (20-28) each type goes to - Start reads the bins first"
echo "  1. Test parts tab: magnet, Locate tray + rack, Home, Above tray, bins, Sort ONE"
echo "  2. Start to sort the whole tray (hand on the E-stop)"
echo "Terminal checks instead:  bash scripts/lab_checks.sh"
echo "Stop everything:  tmux kill-session -t c2   (E-stop on the pendant first if moving)"
