#!/bin/bash
# MTRN4231 group C2 - automated tests (fake UR5e + simulated gripper, no hardware needed)
# Run inside the container:   bash tests/run_all_tests.sh   (from the repo root)
# Takes about 12 min. Results: tests/results/
T="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R=$T/results
# the workspace = the repo root (tests/ is inside it); override with WS=...
WS="${WS:-$(cd "$T/.." && pwd)}"
mkdir -p $R; rm -f $R/*.log
# stale Fast DDS shared-memory files from killed runs break discovery
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

stop_all() {
  [ -n "$VIS_PID" ] && kill -INT -- -$VIS_PID 2>/dev/null; VIS_PID=""
  [ -n "$TAGS_PID" ] && kill -INT -- -$TAGS_PID 2>/dev/null; TAGS_PID=""
  [ -n "$LAUNCH_PID" ] && kill -INT -- -$LAUNCH_PID 2>/dev/null
  sleep 5
  [ -n "$LAUNCH_PID" ] && kill -KILL -- -$LAUNCH_PID 2>/dev/null
  LAUNCH_PID=""
}
trap stop_all EXIT

echo "=== 0. Build workspace ==="
(cd $WS && colcon build 2>&1 | grep -E "Finished|Failed|Summary")
source $WS/install/setup.bash

echo "=== 1. Perception unit tests (pytest) ==="
(cd $WS/src/CameraPerception && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test 2>&1 | tail -3)

echo; echo "=== 2. Gripper bridge on its own (simulate mode) ==="
# own process group: killing just `ros2 run` leaves the bridge running, and a
# second /set_magnet server then answers the later steps' calls
setsid ros2 run actuation gripper_bridge --ros-args -p simulate:=true > $R/bridge_only.log 2>&1 &
GB=$!; sleep 3
timeout 15 ros2 service call /set_magnet custom_interfaces/srv/SetMagnet "{strength_percent: 65.0}" | grep -o "success=[A-Za-z]*.*"
timeout 15 ros2 service call /set_magnet custom_interfaces/srv/SetMagnet "{strength_percent: 150.0}" | grep -o "success=[A-Za-z]*.*"
kill -INT -- -$GB 2>/dev/null; sleep 2; kill -KILL -- -$GB 2>/dev/null

echo; echo "=== 3. Starting fake UR5e + MoveIt + manipulator + gripper bridge (about 30 s) ==="
setsid ros2 launch actuation actuation.launch.py > $R/actuation.log 2>&1 &
LAUNCH_PID=$!
for i in $(seq 1 60); do grep -q "Manipulator ready" $R/actuation.log && break; sleep 3; done
grep -q "Manipulator ready" $R/actuation.log || { echo "Manipulator did not start - see $R/actuation.log"; exit 1; }
echo "ready"
# rack drawing + bin TF frames (task_manager places into bin_0..2)
setsid ros2 launch visualisation visualisation.launch.py > $R/visualisation.log 2>&1 &
VIS_PID=$!
# (MVP: no bin ArUco tags - bins hold what cell_layout.yaml says)

echo; echo "=== 4. Manipulator checks: magnet sequencing + bad goals ==="
echo "Expect: PICK magnet [0,60]; PLACE [60,0]; base_link, 150%, retract 0, x=+0.4, z<0, 1.2 m all fail"
python3 $T/action_test.py $T/plan_checks.json 2>/dev/null | grep "^{" | python3 $T/summ.py | tee $R/checks.txt

echo; echo "=== 5. 10 pick/place cycles at 5 poses (planning reliability) ==="
python3 $T/action_test.py $T/plan_pick_place.json 2>/dev/null | grep "^{" | python3 $T/summ.py | tee $R/pick_place.txt
echo "passed: $(grep -c 'ok=True' $R/pick_place.txt)/20"

echo; echo "=== 6. Cancel and busy handling ==="
python3 $T/cancel_test.py 2>/dev/null | grep "^{" | tee $R/cancel.txt

echo; echo "=== 6b. Bin rack: TF, labels, collision object ==="
timeout 5 ros2 run tf2_ros tf2_echo base bin_1 2>/dev/null | grep -m1 Translation
timeout 12 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /cell/bin_labels 2>/dev/null | head -1
grep -o "Added bin rack collision object.*" $R/actuation.log | head -1

echo; echo "=== 7. TCP check: magnet face should be at the last target (-0.40, -0.20, 0.40) ==="
timeout 4 ros2 run tf2_ros tf2_echo base magnet_tip 2>/dev/null | grep -m1 -A0 "Translation"

echo; echo "=== 8. task_manager full sim loop (cameras faked inside task_manager), sort 3 fasteners (expect DONE) ==="
N=$(wc -l < $R/actuation.log)
setsid ros2 launch task_manager task_manager.launch.py > $R/task_manager.log 2>&1 &
TM=$!
for i in $(seq 1 160); do grep -qE "\-> (DONE|ERROR)" $R/task_manager.log && break; sleep 3; done
kill -INT -- -$TM 2>/dev/null; sleep 2; kill -KILL -- -$TM 2>/dev/null
grep -E " -> bin|Placing|fasteners on tray|Pick verified|Retrying|-> DONE|-> ERROR|failed" $R/task_manager.log | sed 's/.*\]: //'
echo "(expect cell_layout.yaml bins: hex_screw -> bin_0, hex_bolt -> bin_1, washer -> bin_2)"
echo "magnet strengths requested (expect 0% and 100% - per-type overrides default to -1 = magnet_strength):"
tail -n +$N $R/actuation.log | grep "Magnet set to" | sed 's/.*Magnet set to/  /' | sort | uniq -c
python3 - $R/task_manager.log <<'PY'
import re, sys
t = [float(m.group(1)) for l in open(sys.argv[1])
     for m in [re.search(r"\[(\d+\.\d+)\].*(IDLE -> LOCATING|DETECTING -> (PICKING|DONE))", l)] if m]
if len(t) > 2:
    print("seconds per fastener:", [round(b - a) for a, b in zip(t[1:-1], t[2:])])
PY

echo; echo "=== 9. MVP pipeline: overhead photo -> /locate_tray (tray + rack markers), Tony's pieces -> picks (expect DONE) ==="
echo "A synthetic overhead photo (reference markers 7-10, tray 0-3, rack 4-5) and Tony's GUI output"
echo "(/fastener_detector/pieces in tray_markers) - picks must land on the expected base positions"
P=$WS/install/fastener_detector/share/fastener_detector/config/detector_params.yaml
setsid python3 $T/fake_cams.py $WS/src/CameraPerception/test > $R/fake_cams.log 2>&1 &
FC=$!
setsid ros2 run fastener_detector tray_localiser --ros-args --params-file $P > $R/tray_localiser.log 2>&1 &
TL=$!
sleep 5
setsid ros2 launch task_manager task_manager.launch.py use_sim:=false > $R/task_manager_mvp.log 2>&1 &
TM=$!
for i in $(seq 1 160); do grep -qE "\-> (DONE|ERROR)" $R/task_manager_mvp.log && break; sleep 3; done
kill -INT -- -$TM 2>/dev/null; sleep 2; kill -KILL -- -$TM 2>/dev/null
grep -E "EXPECT|lifted" $R/fake_cams.log | sed 's/.*\]: //'
grep -E "Tray located|Picking|Placing|Pick verified|Retrying|-> DONE|-> ERROR|failed" $R/task_manager_mvp.log | sed 's/.*\]: //'
grep -h "Rack located" $R/visualisation.log | sed 's/.*\]: /RViz: /'
kill -INT -- -$TL -$FC 2>/dev/null; sleep 1; kill -KILL -- -$TL -$FC 2>/dev/null

echo; echo "=== 10. Control panel commands (start/stop/abort/tests via /task_manager/command) ==="
setsid python3 $T/fake_cams.py $WS/src/CameraPerception/test > $R/fake_cams2.log 2>&1 &
FC=$!
setsid ros2 run fastener_detector tray_localiser --ros-args --params-file $P > $R/tray_localiser2.log 2>&1 &
TL=$!
setsid ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false > $R/task_manager_cmd.log 2>&1 &
TM=$!
sleep 4
timeout 1500 python3 $T/command_test.py 2>/dev/null | grep -E "^(PASS|FAIL)|command tests" | tee $R/commands.txt
kill -INT -- -$TM -$TL -$FC 2>/dev/null; sleep 2; kill -KILL -- -$TM -$TL -$FC 2>/dev/null

echo; echo "=== 11. Every bin (0-8): a type sent to that bin (Bins tab), sort one, placed there ==="
setsid env FC_N=9 python3 $T/fake_cams.py $WS/src/CameraPerception/test > $R/fake_cams3.log 2>&1 &
FC=$!
setsid ros2 run fastener_detector tray_localiser --ros-args --params-file $P > $R/tray_localiser3.log 2>&1 &
TL=$!
setsid ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false > $R/task_manager_bins.log 2>&1 &
TM=$!
sleep 4
timeout 3600 python3 $T/bin_test.py 2>/dev/null | grep -E "^(PASS|FAIL)|bin tests" | tee $R/bins.txt
kill -INT -- -$TM -$TL -$FC 2>/dev/null; sleep 2; kill -KILL -- -$TM -$TL -$FC 2>/dev/null

stop_all

echo; echo "=== 12. Place whose retract fails (part already released): counted once, not placed again, out via home with the magnet off ==="
# a fake manipulate server replaces the real manipulator (stopped above)
setsid ros2 launch visualisation visualisation.launch.py > $R/visualisation2.log 2>&1 &
VIS2=$!
sleep 4
python3 $T/retract_fail_test.py 2>/dev/null > $R/retract_fail.txt &
RF=$!
sleep 2
setsid ros2 launch task_manager task_manager.launch.py > $R/task_manager_retract.log 2>&1 &
TM=$!
wait $RF; grep -E "^(PASS|FAIL)|retract-fail tests" $R/retract_fail.txt
kill -INT -- -$TM -$VIS2 2>/dev/null; sleep 2; kill -KILL -- -$TM -$VIS2 2>/dev/null

echo; echo "=== done - logs in $R ==="
