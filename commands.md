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

## Running on the physical hardware

Every terminal must use CycloneDDS (in `~/.bashrc`: `export
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`); with the default Fast DDS the big
camera frames are dropped and the wrist detections arrive too slowly. Check
with `echo $RMW_IMPLEMENTATION`. Start each terminal with
`cd ~/group-C2-project`. Do not also run `setupRealur5e.sh`:
`actuation.launch.py` already starts the UR driver and MoveIt.

### Before the first run

1. **Rack position.** Stick rack markers 4 and 5 on the rack
   (`markers/rack_markers_ids_4-5_50mm.pdf`) and measure them into
   `rack_marker_xy` (`detector_params.yaml`), or measure the rack in `base`
   and set `rack_x`, `rack_y`, `rack_yaw` in `cell_layout.yaml`. A wrong rack
   blocks every move near the tray and places parts beside the bins.
2. **Wrist camera view.** At the observe pose the RealSense must see all four
   tray markers 0-3 (check in `rqt_image_view`). If one is cut off, raise
   `observe_height` or set `marker_size_m: 0.07` (`fastener_localiser`).
3. **`pick_z`.** 0.015 m is a test value. Set it so the magnet just touches a
   part: tray surface + part height.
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
#    check: joint_trajectory_controller active (no manual switching needed)
ros2 control list_controllers | grep joint_trajectory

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
