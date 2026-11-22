#!/bin/bash
# AT HOME: fake UR5e + simulated magnet + simulated cameras, controlled from the
# C2 control panel in RViz (Start / Stop / ABORT, counts, both cameras, part tests).
# Run from a terminal INSIDE the desktop (./4231.sh desktop) so RViz can open.
#   bash scripts/run_home_sim.sh
# The simulated cameras (tests/fake_cams.py) give the overhead photo (tray +
# rack markers), camera 1's pieces and its picture - the same topics as the lab.
# Logs:  tmux attach -t c2   (Ctrl+b n = next window, Ctrl+b d to leave)
# Stop:  tmux kill-session -t c2
# the repo root = the colcon workspace (scripts/ is inside it); override with WS=...
ROOT="${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
WS=$ROOT
SRC="source /opt/ros/humble/setup.bash; source $WS/install/setup.bash"
P=$WS/install/fastener_detector/share/fastener_detector/config/detector_params.yaml

(cd $WS && source /opt/ros/humble/setup.bash && colcon build 2>&1 | grep -E "Finished|Failed|Summary")
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null

tmux kill-session -t c2 2>/dev/null
# RViz + the control panel first, then everything else at once: nothing waits
# for anything else, and the panel's device table (top left) turns green as
# each part comes up (robot ~30 s for MoveIt)
tmux new-session -d -s c2 -n gui "bash -c '$SRC; ros2 launch c2_control_panel control_gui.launch.py; exec bash'"
tmux new-window -t c2 -n robot  "bash -c '$SRC; ros2 launch actuation actuation.launch.py rviz:=false; exec bash'"
tmux new-window -t c2 -n visual "bash -c '$SRC; ros2 launch visualisation visualisation.launch.py; exec bash'"
tmux new-window -t c2 -n cams   "bash -c '$SRC; python3 $WS/tests/fake_cams.py $WS/src/CameraPerception/test; exec bash'"
tmux new-window -t c2 -n bins   "bash -c '$SRC; ros2 launch fastener_detector bin_tags.launch.py use_sim:=true; exec bash'"
tmux new-window -t c2 -n tray   "bash -c '$SRC; ros2 run fastener_detector tray_localiser --ros-args --params-file $P; exec bash'"
tmux new-window -t c2 -n task   "bash -c '$SRC; ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false; exec bash'"
echo
echo "RViz opens with the C2 Control panel on the left. The device table (top left)"
echo "turns green as the robot, cameras and magnet come up (the robot takes ~30 s)."
echo "  Start = sort the tray, Stop = after this fastener, ABORT = cancel the move now"
echo "  Test parts tab = magnet, locate tray + rack, home, above tray, each bin, sort one"
echo "Stop everything:  tmux kill-session -t c2"
