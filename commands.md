# Commands

## Fastener detection on the RealSense (fastener camera)

This is the setup that last displayed the detected fasteners.

```bash
# 1. stream the RealSense from Windows -> http://localhost:8082/video
fastenercam

# 2. run the fastener detector on that stream
ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=camera:http://localhost:8082/video

# 3. view the result
ros2 run rqt_image_view rqt_image_view /fastener_detector/annotated_image
```

### Washer or hex bolt? Checked by thickness (RealSense depth)

`fastener_localiser` measures every washer / hex bolt in the D435's depth:
up to 5 mm thick = washer, 6 mm or more = hex bolt, whatever the colour
classifier said (in between, or no depth: the colour label is kept). For
that, the Windows stream must also serve depth - start the RealSense with
`--realsense` (pyrealsense2 instead of DirectShow; same `/video`, plus
`/depth` aligned to it):

```bash
# Windows (once): pip install pyrealsense2
# scripts/start_detector.sh (run by lab.launch.py) starts the wrist stream
# with --realsense itself (colour only if that fails). By hand / the
# fastenercam alias:
python webcam_http_server.py --realsense --port 8082

# check it: depth served?
curl -s -o /dev/null -w "%{http_code}\n" http://localhost:8082/depth   # 200

# watch the checks (each washer / hex bolt: colour label, height, result)
ros2 topic echo /fastener_detector/thickness     # headless / GUI detector (lab)
ros2 topic echo /fastener_localiser/thickness    # mode:=nodes
```

Settings: `fastener_localiser:` in `config/detector_params.yaml`
(`depth_source`, `washer_max_mm`, `bolt_min_mm`, ...). `depth_source: ""`
switches the check off; `topic` uses the realsense2_camera ROS driver
(`align_depth.enable:=true`) instead of the Windows stream.

## Tray localisation on the overhead LifeCam

The overhead camera does not run the fastener detector (it is too far away
for good detections; that is the RealSense's job). It runs the tray
localiser: reference markers 7-10 + tray markers 0-3 -> tray centre and yaw
in the `base` frame, served on `/locate_tray`. The launch file starts both
the camera reader (`video_source`) and `tray_localiser`.

```bash
# 1. stream the LifeCam from Windows -> http://localhost:8081/video
overheadcam

# 2. camera reader + tray localiser (/locate_tray service)
ros2 launch fastener_detector overhead_camera.launch.py source:=camera:http://localhost:8081/video

# 3. ask for the tray pose (the task manager does this itself when use_sim:=false)
ros2 service call /locate_tray custom_interfaces/srv/LocateTray "{}"

# optional: save the top-down image of each result, to check it
ros2 param set /tray_localiser debug_image /tmp/tray_topdown.png
```

Use the iPhone (DroidCam) as the overhead camera instead of the LifeCam
(no `overheadcam` needed). The address is the one shown in the DroidCam app:
`172.20.10.1` when the laptop is on the phone's hotspot; on other Wi-Fi it
is a different IP, port 4747.

```bash
# check the stream first
python3 -c "import cv2; c=cv2.VideoCapture('http://172.20.10.1:4747/video'); print('captured', c.read()[0])"

# camera reader + tray localiser on the DroidCam stream
ros2 launch fastener_detector overhead_camera.launch.py source:=camera:http://172.20.10.1:4747/video

# small tray markers missed? use the full 1280 px frame
ros2 launch fastener_detector overhead_camera.launch.py source:=camera:http://172.20.10.1:4747/video max_width:=1280
```

Test on a saved photo instead of the live camera:

```bash
python3 -c "import cv2; c=cv2.VideoCapture('http://localhost:8081/video'); ok,f=c.read(); print('captured', ok); cv2.imwrite('lab_scene.png', f)"
ros2 run fastener_detector locate_tray lab_scene.png --params src/CameraPerception/config/detector_params.yaml
```

## Fastener detection on the iPhone (DroidCam)

```bash
ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=camera:http://172.20.10.1:4747/video
ros2 run rqt_image_view rqt_image_view /fastener_detector/annotated_image
```

## Detector GUI on the live cameras

One command starts both camera streams (unless they are already running),
waits until they answer, then opens the GUI:

```bash
bash ~/group-C2-project/scripts/start_detector.sh
```

In the GUI choose **Webcam**: Fastener RealSense is camera 1 and Overhead
LifeCam is camera 2 (tick **2nd webcam** to use it). Then press **Start**.

Ctrl+C or closing the GUI stops the streams the script started, so keep it
open while the overhead camera launch or the control panel need the cameras.
Streams already running from `overheadcam` / `fastenercam` are left alone.
Extra arguments go to the launch, e.g. `mode:=nodes`. Stream output:
`~/.ros/log/camstream_8081.log` and `camstream_8082.log`.

Run this or `mode:=nodes`, not both: they share a node name and both publish
`/fastener_detector/pieces`.

The part counts can be wrong. The GUI looks for parts inside the white rectangle
it finds, and on the wooden bench it took almost the whole frame as that
rectangle: it reported 17 parts on the bare bench and 2-7 around an empty
notebook tray, all on wood grain. It only publishes parts while tray markers 0-3
are seen.

## Zack's control panel with the live cameras

Keep the detector terminal above running, with **Start** pressed in the detector
GUI: it supplies the panel's Robot Cam view and the parts. No `robot_ip` means a
fake robot and simulated magnet.

```bash
# Terminal 4
ros2 launch actuation actuation.launch.py rviz:=false

# Terminal 5
ros2 launch visualisation visualisation.launch.py

# Terminal 6
ros2 launch fastener_detector overhead_camera.launch.py

# Terminal 7
ros2 launch c2_control_panel control_gui.launch.py

# Terminal 8, last: it needs the overhead camera already running
ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false
```

Until the rack is set up, **Start** ends in ERROR at PLACING because there are
no `bin_N_place` frames. **Reset** clears it.

## Running on the physical hardware

Every terminal must use CycloneDDS (in `~/.bashrc`: `export
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`); with the default Fast DDS the big
camera frames are dropped and the wrist detections arrive too slowly. Check
with `echo $RMW_IMPLEMENTATION`. Start each terminal with
`cd ~/group-C2-project`. Do not also run `setupRealur5e.sh`:
`actuation.launch.py` already starts the UR driver and MoveIt.

### Lab session that worked (2026-11-04)

The sequence that got the real arm moving: pick approach test, magnet
simulated, magnet stopping 5 cm above the parts. One terminal each, in order.

```bash
# 0. stop everything left over (wait for "all stopped")
pkill -f "group-C2-project/install/" ; pkill -f "ros2 launch" ; pkill -f "ros2 run"
pkill -f move_group ; pkill -f ros2_control_node ; pkill -f rviz2 ; pkill -f robot_state_publisher
sleep 3; pgrep -af "group-C2-project/install|move_group|rviz2" || echo "all stopped"

# 1. camera streams (picked by name, so Windows' camera numbers don't matter)
overheadcam        # terminal A -> :8081
fastenercam        # terminal B -> :8082

# 2. robot, simulated magnet (terminal C)
ros2 launch actuation actuation.launch.py robot_ip:=192.168.0.100 gripper_sim:=true
#    wait for "Electromagnet initialised to 0% strength", THEN on the pendant:
#    robot on + brakes released (Normal), External Control program -> play
#    terminal C must then show "Robot connected to reverse interface"
ros2 control list_controllers | grep trajectory   # scaled_joint_trajectory_controller active

# 3. scene, no rack (publish_rack_pose: false in cell_layout.yaml) (terminal D)
ros2 launch visualisation visualisation.launch.py

# 4. overhead camera, live tray every 0.5 s (terminal E), then check it
ros2 launch fastener_detector overhead_camera.launch.py
ros2 service call /locate_tray custom_interfaces/srv/LocateTray "{}"   # success=True

# 5. wrist camera (terminal F) and its image (terminal H)
ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes
ros2 run rqt_image_view rqt_image_view /fastener_detector/annotated_image

# 6. task manager, magnet stops 5 cm above the part (terminal G, hand on the e-stop)
ros2 launch task_manager task_manager.launch.py use_sim:=false pick_z:=0.05
#    Ctrl+C before PLACING while the rack / bins are not set up
```

What went wrong on the way, and the fix:

| Symptom | Cause | Fix |
|---|---|---|
| task_manager: `the manipulator (manipulate action) is not running` | manipulator died at start-up (`Failed to initialise electromagnet`): a second actuation launch (old tmux session `c2`) had a real-Arduino `/set_magnet` | `tmux kill-session -t c2`, step 0, start ONE actuation |
| `Tray not found by the overhead camera` with no retry lines | overhead launch not running | start step 4, check with the service call |
| `No detections from the wrist camera` | wrist launch not running | start step 5 |
| home: `MoveIt failed to plan to the pose`; move_group log: `Start state appears to be in collision`, `storage_bin_rack` | placeholder rack (cell_layout.yaml, rack not seen by the camera) on top of the real arm | `publish_rack_pose: false`; remove it from a running MoveIt: `ros2 topic pub --once /planning_scene moveit_msgs/msg/PlanningScene "{is_diff: true, world: {collision_objects: [{id: storage_bin_rack, operation: 1}]}}"` |
| home: `MoveIt failed to execute the pose plan`; driver log: `Can't accept new action goals. Controller is not running` | External Control program not playing / not connected | pendant: play External Control (host 192.168.0.77) AFTER actuation is up; stop + play again after every actuation restart |

Next tests: lower `pick_z` (0.03, 0.02, ...) until the magnet just touches a
part; then the real magnet (Arduino attached to WSL, `ls /dev/ttyACM*`,
actuation without `gripper_sim:=true`).

### Robot with Zack's control panel, magnet simulated (2026-11-11)

The same cell run from the control panel, with the magnet simulated
(`gripper_sim:=true`). One terminal each, in order. Restart actuation after
any change to the actuation package (manipulator, launch files).

```bash
# 0. stop everything left over (wait for "all stopped")
pkill -f "group-C2-project/install/" ; pkill -f "ros2 launch" ; pkill -f "ros2 run"
pkill -f move_group ; pkill -f ros2_control_node ; pkill -f rviz2 ; pkill -f robot_state_publisher
sleep 3; pgrep -af "group-C2-project/install|move_group|rviz2" || echo "all stopped"

# 1. camera streams + the part detector (no window: the panel's Detector tab
#    runs it; mode:=gui for Tony's window). Keep it open: it supplies the
#    parts and the panel's Robot Cam view. (lab.launch.py does all of this
#    itself.)
bash ~/group-C2-project/scripts/start_detector.sh mode:=headless

# 2. robot, simulated magnet
ros2 launch actuation actuation.launch.py robot_ip:=192.168.0.100 gripper_sim:=true rviz:=false
#    wait for "Electromagnet initialised to 0% strength", THEN on the pendant:
#    External Control program -> play; this terminal must show
#    "Robot connected to reverse interface"
ros2 control list_controllers | grep trajectory   # scaled_joint_trajectory_controller active

# 3. scene
ros2 launch visualisation visualisation.launch.py

# 4. overhead camera, then check it
ros2 launch fastener_detector overhead_camera.launch.py
ros2 service call /locate_tray custom_interfaces/srv/LocateTray "{}"   # success=True

# 5. Zack's control panel
ros2 launch c2_control_panel control_gui.launch.py

# 6. task manager, last (it needs the overhead camera running)
ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false pick_z:=0.05

# optional: record the run (Ctrl+C to stop); replay on another domain:
#   ROS_DOMAIN_ID=77 ros2 bag play <bag> --clock
mkdir -p ~/bags && cd ~/bags && ros2 bag record -o run_$(date +%H%M) /task_manager/state /rosout /joint_states /tf /tf_static /fastener_detector/pieces /speed_scaling_state_broadcaster/speed_scaling /io_and_status_controller/robot_program_running
```

In the panel: **Locate**, then **Observe**, then **Sort one** or **Start**,
hand on the e-stop. Each cycle ends in ERROR at PLACING until the rack is set
up; **Reset** clears it.

Do not also run `gripper.launch.py`: its real `/gripper_bridge` answers
`/set_magnet` too, so the real magnet would switch on during the run.

| Message | Meaning | What to do |
|---|---|---|
| pendant: `External Control speed limit` | ROS commanded a joint jump the robot refused | pendant: **Stop Program** (not Continue), then play; panel: **Reset** |
| manipulator: `Nearest arm configuration touches an obstacle; finishing up to 0.040 rad per joint from it` | normal on home moves (upper arm at the edge of a safety box) | nothing |
| manipulator: `Nearest arm configuration blocked; using the next nearest` | the arm is changing configuration for this move | watch that move, hand on the e-stop |

### Saved table calibration (accessories can cover markers 7-10)

The overhead camera is fixed, so markers 7-10 only all need to be seen once.
Start step 4 with all four in view: `tray_localiser` logs `Table calibration
saved to ~/.ros/overhead_calibration.yaml`. After that accessories can cover
them, as long as **one stays visible**: that is how the node knows the camera
has not moved. The `/locate_tray` reply says `table calibration: live` (all
four seen) or `saved` (using the file).

| Message | Meaning | Fix |
|---|---|---|
| `the overhead camera has moved: marker N is X px from ...` | camera bumped since the calibration | uncover all four once: it recalibrates by itself |
| `only 0 reference marker(s) in view` | none left to check the camera with | uncover one |
| `no saved calibration exists yet` | never calibrated, or the file was removed | show all four once |
| `the saved table calibration was made on WxH images` | `max_width` changed | show all four once, or go back to the same `max_width` |

### Before the first run

1. **Rack position.** Stick rack markers 4 and 5 on the rack
   (`markers/rack_markers_ids_4-5_50mm.pdf`) and measure them into
   `rack_marker_xy` (`detector_params.yaml`), or measure the rack in `base`
   and set `rack_x`, `rack_y`, `rack_yaw` in `cell_layout.yaml`. A wrong rack
   blocks every move near the tray and places parts beside the bins.
2. **Wrist camera view.** At the observe pose the RealSense must see all four
   tray markers 0-3 (check in `rqt_image_view`). If one is cut off, raise
   `observe_height` or set `marker_size_m: 0.07` (`fastener_localiser`).
3. **`pick_z`.** 0.017 m (the default, measured on the real robot with the
   magnet): the magnet just touches a part. Tray surface + part height.
4. **Tray distance.** Keep the tray centre about 0.5 m from the base.

### Commands

```bash
# 0. robot reachable? (UR5e = 192.168.0.100, laptop = 192.168.0.77)
ping -c 3 192.168.0.100

# camera streams from Windows
overheadcam      # overhead LifeCam -> http://localhost:8081/video
fastenercam      # RealSense (wrist) -> http://localhost:8082/video

# 1. actuation: UR driver + MoveIt + RViz + manipulator + gripper bridge
ros2 launch actuation actuation.launch.py robot_ip:=192.168.0.100
#    no Arduino / dry run without the magnet? add gripper_sim:=true
#    then press play on the External Control program on the teach pendant
#    check: scaled_joint_trajectory_controller active (no manual switching
#    needed; it slows down and pauses with the robot, MoveIt sends to it)
ros2 control list_controllers | grep trajectory

# 2. scene: tray + rack meshes, bin frames PLACING drops into (required)
ros2 launch visualisation visualisation.launch.py

# 3. overhead camera -> /locate_tray, TF base -> tray_markers
ros2 launch fastener_detector overhead_camera.launch.py source:=camera:http://localhost:8081/video

# 4. wrist camera -> /fastener_detector/pieces (frame tray_markers)
ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=camera:http://localhost:8082/video
#    optional: see what it detects
ros2 run rqt_image_view rqt_image_view /fastener_detector/annotated_image

# 5. task manager (last: it waits only 10 s for /locate_tray)
ros2 launch task_manager task_manager.launch.py use_sim:=false
```

### First run: in stages (hand on the e-stop, Ctrl+C between stages)

1. **Cameras only** (3, 4): `ros2 service call /locate_tray
   custom_interfaces/srv/LocateTray "{}"` - tray centre right? Wrist
   detections sensible in `rqt_image_view`?
2. **Robot only** (1, 2): controllers as above; RViz tray, rack and safety
   planes match the real cell?
3. **No magnet** (1 with `gripper_sim:=true`, then 2-5): watch home -> above
   the tray -> down to the first (closest) part. Stop if the approach looks
   wrong.
4. **Full run**: real magnet. VERIFYING now works for real: a dropped part is
   still seen on the tray and the pick is retried; a picked one goes to
   PLACING.

What the task manager does: picks the part closest to the base first; skips
a part it can't plan to after `max_goal_retries` and picks the next;
publishes `/tray_pose` so the tray is drawn in RViz and is a MoveIt obstacle.

### Clean stop (between runs)

Ctrl+C every terminal, then make sure no old nodes are left (a leftover
`use_sim:=true` task manager publishes a fake tray):

```bash
pkill -f "group-C2-project/install/" ; pkill -f "ros2 launch" ; pkill -f "ros2 run"
pkill -f move_group ; pkill -f ros2_control_node ; pkill -f rviz2 ; pkill -f robot_state_publisher
sleep 3; pgrep -af "group-C2-project/install|move_group|rviz2" || echo "all stopped"
```

## Simulation test with saved photos

Fake robot, the overhead and close-up photos looped as the two cameras. Make
the videos once (in `~/group-C2-project`):

```bash
python3 -c "
import cv2
for img, out in [('droid_003342.png', 'overhead_loop.avi'), ('fast_003455.png', 'wrist_loop.avi')]:
    f = cv2.imread(img); h, w = f.shape[:2]
    v = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'MJPG'), 15, (w, h))
    [v.write(f) for _ in range(15*600)]; v.release(); print('made', out)"
```

```bash
ros2 launch actuation actuation.launch.py
# the dummy layout has no rack markers: move the virtual rack off the tray
ros2 run visualisation scene_visualiser --ros-args --params-file ~/group-C2-project/install/visualisation/share/visualisation/config/cell_layout.yaml -p rack_x:=-0.25 -p rack_y:=-0.60 -p rack_yaw:=0.0
ros2 launch fastener_detector overhead_camera.launch.py source:=$HOME/group-C2-project/overhead_loop.avi max_width:=1280
ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=$HOME/group-C2-project/wrist_loop.avi
ros2 launch task_manager task_manager.launch.py use_sim:=false
```

It picks the closest part, then VERIFYING retries and ends in ERROR: the
"camera" is a still photo, so the part never disappears.

## Simulation (no robot, no cameras)

```bash
ros2 launch actuation actuation.launch.py
ros2 launch visualisation visualisation.launch.py
ros2 launch task_manager task_manager.launch.py use_sim:=true
```
