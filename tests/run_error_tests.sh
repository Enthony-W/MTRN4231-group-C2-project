#!/bin/bash
# MTRN4231 C2 - fault / error-path tests (fake UR5e, no hardware). ~70 min.
#   bash tests/run_error_tests.sh   (from the repo root)
#   ONLY="rack found" bash tests/run_error_tests.sh   (just the matching cases)
# A: real firmware + real gripper_bridge on a fake serial port
# B: whole system (overhead photo -> tray + rack, Tony-format pieces -> picks)
#    with one fault per case; each case must end the way it says.
T="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R=$T/results_errors
# the workspace = the repo root (tests/ is inside it); override with WS=...
WS="${WS:-$(cd "$T/.." && pwd)}"
mkdir -p $R; rm -f $R/*.log
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
source /opt/ros/humble/setup.bash 2>/dev/null
source $WS/install/setup.bash
P=$WS/install/fastener_detector/share/fastener_detector/config/detector_params.yaml
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }

# ONLY="regex" runs just the system cases whose name matches (and skips part A)
if [ -z "$ONLY" ]; then
echo "=== A. Gripper: real firmware (compiled for Linux) + real bridge over a fake serial port ==="
# the real firmware, compiled for Linux against a stub Arduino API
g++ -std=c++17 -O1 -w -I$T/arduino_emu -I$WS/firmware/gripper_driver -o $R/fake_arduino $T/arduino_emu/main.cpp
python3 $T/gripper_hw_test.py $R/fake_arduino 2>/dev/null | tee $R/gripper.txt
PASS=$((PASS + $(grep -c "^PASS" $R/gripper.txt))); FAIL=$((FAIL + $(grep -c "^FAIL" $R/gripper.txt)))
fi

echo; echo "=== B. System faults (fake UR5e + MoveIt + simulated magnet) ==="
setsid ros2 launch actuation actuation.launch.py > $R/actuation.log 2>&1 &
A=$!
for i in $(seq 1 60); do grep -q "Manipulator ready" $R/actuation.log && break; sleep 3; done
grep -q "Manipulator ready" $R/actuation.log || { echo "manipulator did not start"; kill -INT -- -$A; exit 1; }

# case NAME "ENV=.. ENV=.." MAX_SECONDS EXPECT_END(DONE|ERROR) [regex that must appear]
case_run() {
  local name=$1 envs=$2 max=$3 want=$4 must=$5 tag=$(echo "$1" | tr -c 'a-zA-Z0-9' _)
  if [ -n "$ONLY" ] && ! echo "$name" | grep -qE "$ONLY"; then return; fi
  setsid ros2 launch visualisation visualisation.launch.py > $R/$tag.vis.log 2>&1 & local V=$!
  setsid env $envs python3 $T/fake_cams.py $WS/src/CameraPerception/test > $R/$tag.cams.log 2>&1 & local C=$!
  setsid ros2 run fastener_detector tray_localiser --ros-args --params-file $P > $R/$tag.tray.log 2>&1 & local L=$!
  sleep 4
  local t0=$(date +%s)
  setsid ros2 launch task_manager task_manager.launch.py use_sim:=false > $R/$tag.tm.log 2>&1 & local M=$!
  for i in $(seq 1 $max); do grep -qE "\-> (DONE|ERROR)" $R/$tag.tm.log && break; sleep 1; done
  local dt=$(( $(date +%s) - t0 ))
  timeout 5 ros2 topic echo --once /joint_states 2>/dev/null | sed -n '/position:/,/velocity:/p' | tr -d '\n' > $R/$tag.joints.txt
  # home the arm while this case's scene (rack where this case put it) still
  # exists, as an operator would, so the next case starts from home
  timeout 10 ros2 service call /task_manager/command custom_interfaces/srv/TaskCommand "{command: home}" > /dev/null 2>&1
  for i in $(seq 1 90); do grep -qE "Test 'home' (done|failed)" $R/$tag.tm.log && break; sleep 1; done
  kill -INT -- -$M -$L -$C -$V 2>/dev/null; sleep 3; kill -KILL -- -$M -$L -$C -$V 2>/dev/null
  # cancel any arm move the killed task_manager left running, so the next case starts idle
  timeout 10 ros2 service call /manipulate/_action/cancel_goal action_msgs/srv/CancelGoal "{}" > /dev/null 2>&1
  sleep 2
  local end=$(grep -oE "\-> (DONE|ERROR)" $R/$tag.tm.log | tail -1 | tr -d '> -')
  local why=$(grep -E "ERROR\]|giving up|No detections|not found|Placing|Retrying|still on tray" $R/$tag.tm.log | sed 's/.*\]: //' | tail -1)
  if [ "$end" = "$want" ] && { [ -z "$must" ] || cat $R/$tag.*.log | grep -qE "$must"; }; then
    ok "$name -> $end in ${dt}s  ($why)"
  else
    bad "$name -> got '${end:-nothing}' in ${dt}s, wanted $want${must:+ + /$must/}  ($why)"
  fi
}

case_run "normal: 3 pieces, picks where the pieces are" "" 600 DONE "Picking hex_bolt at \(-0.490, -0.432"
case_run "rack found + bins moved to it"    "FC_RACK=-0.60,-0.12,-1.45" 600 DONE "Rack located by the overhead camera: \(-0.600, -0.120\)"
case_run "rack markers hidden"              "FC_HIDE=rack"           600 DONE  "rack not seen"
case_run "no overhead camera image"         "FC_NO_IMAGE=1"          60  ERROR "Tray not found by the overhead camera"
case_run "tray markers hidden"              "FC_HIDE=tray"           60  ERROR "tray markers not found"
case_run "tray markers in the wrong order"  "FC_SWAP_TRAY=1"         600 DONE  "not stuck as the detector expects"
case_run "camera 1 (GUI) not publishing"    "FC_NO_PIECES=1"         90  ERROR "No detections"
case_run "empty tray"                       "FC_N=0"                 90  DONE  "0 fasteners on tray"
case_run "every 2nd pick drops the part"    "FC_DROP_EVERY=2"        900 DONE  "retrying pick"
case_run "magnet never picks anything"      "FC_NEVER_LIFT=1"        600 ERROR "giving up"
case_run "long run: 9 pieces"               "FC_N=9"                 1800 DONE  "0 fasteners on tray"

T9=$(ls $R/long_run*.tm.log 2>/dev/null | head -1)
[ -n "$T9" ] && python3 - $T9 <<'PY'
import re, sys
t = [float(m.group(1)) for l in open(sys.argv[1])
     for m in [re.search(r"\[(\d+\.\d+)\].*Picking ", l)] if m]
d = [round(b - a) for a, b in zip(t, t[1:])]
if d:
    print(f"long run: seconds per fastener {d}, mean {sum(d)/len(d):.0f} s ({60*len(d)/sum(d):.1f}/min)")
PY

kill -INT -- -$A 2>/dev/null; sleep 5; kill -KILL -- -$A 2>/dev/null
echo; echo "=== error tests: $PASS passed, $FAIL failed - logs in $R ==="
