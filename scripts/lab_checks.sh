#!/bin/bash
# Lab checks, one at a time from a terminal (the control panel's Test parts
# tab does the same). Each one waits for Enter. Run while c2_bringup lab.launch.py is up.
#   bash scripts/lab_checks.sh
ROOT="${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
source /opt/ros/humble/setup.bash; source $ROOT/install/setup.bash
step() { echo; echo "=== $1"; read -p "Press Enter to run (Ctrl+C to stop)... "; }

step "1. Magnet: 100% for 2 s, then off (hold a screw under it)"
ros2 service call /set_magnet custom_interfaces/srv/SetMagnet "{strength_percent: 100.0}"
sleep 2
ros2 service call /set_magnet custom_interfaces/srv/SetMagnet "{strength_percent: 0.0}"

step "2. Tray AND rack seen by the overhead camera? (/locate_tray: success, tray pose x,y negative, and the message says 'rack at ...' - not 'rack not seen')"
timeout 10 ros2 service call /locate_tray custom_interfaces/srv/LocateTray "{}" | tail -4
echo "tray_markers frame (marker 0, where camera 1's pieces are measured from):"
timeout 5 ros2 run tf2_ros tf2_echo base tray_markers 2>/dev/null | grep -m1 Translation

step "3. Pieces seen by camera 1 (fastener detector GUI)? (class_id and positions, frame tray_markers)"
timeout 5 ros2 topic echo --once /fastener_detector/pieces | grep -E "class_id|x:|y:" | head -12

step "4. Slow test move: magnet face 30 cm above the tray centre (hand on E-stop)"
P=$(timeout 10 ros2 service call /locate_tray custom_interfaces/srv/LocateTray "{}" | grep -o "position=geometry_msgs.msg.Point(x=[^)]*)")
X=$(echo "$P" | sed -n 's/.*x=\([-0-9.e]*\).*/\1/p'); Y=$(echo "$P" | sed -n 's/.*y=\([-0-9.e]*\).*/\1/p'); Z=$(echo "$P" | sed -n 's/.*z=\([-0-9.e]*\).*/\1/p')
if [ -z "$X" ]; then echo "No tray pose - fix check 2 first"; exit 1; fi
Z=$(python3 -c "print($Z + 0.30)")
echo "Target: x=$X y=$Y z=$Z"
ros2 action send_goal /manipulate custom_interfaces/action/Manipulate \
  "{operation: 0, retract_dist: 0.0, strength_percent: 0.0, target_pose: {header: {frame_id: base}, pose: {position: {x: $X, y: $Y, z: $Z}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"

echo; echo "All checks done. If they looked right: Start in the control panel, or  bash scripts/start_sorting.sh"
