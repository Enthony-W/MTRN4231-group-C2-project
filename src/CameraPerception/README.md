### pip3 install --user opencv-python-headless PyQt5 "numpy<2"
### colcon build --packages-select fastener_detector
### source install/setup.bash
### ros2 launch fastener_detector fastener_detector.launch.py
## Settings: one file

**Every** camera-perception setting is in `config/camera_perception.yaml` -
cameras, ArUco, the classifier, the workspace guard, GUI timing and drawing
colours. The GUI, the headless nodes, both launch files and the tests all
take their defaults from it (through `fastener_detector/settings.py`), and
there are no other copies of the numbers in the code, so a change there
changes it everywhere.

* `camera:` and `aruco:` are shared by every node. To give one node a
  different value, add the same key to that node's section (e.g. `width:
  1280` under `workspace_guard:`).
* Build with `colcon build --symlink-install` and an edit only needs a node
  restart; otherwise run `colcon build` again after editing.
* Launch arguments (`source:=...`) and `ros2 param set` still override the
  file for one run.
* Try settings without touching the file:
  `export CAMERA_PERCEPTION_CONFIG=/path/to/my_settings.yaml`
* Check what each node will get:
  `python3 -m fastener_detector.settings` (run from this folder)

## Workspace guard (stops the arm when a person reaches in)

Webcam 2 looks down on the cell. The area inside the global ArUco markers is
the guarded zone; if a human arm (skin-coloured and not part of the learned
background) is seen inside it, the robot arm stops. It may move again 1 s
after the area is clear.

    ros2 launch fastener_detector workspace_guard.launch.py                     # opens camera:2
    ros2 launch fastener_detector workspace_guard.launch.py source:=camera:/dev/video2
    ros2 launch fastener_detector workspace_guard.launch.py zone_marker_ids:="'0 1 2 3'"
    ros2 launch fastener_detector workspace_guard.launch.py image_topic:=/overhead_camera/image_raw  # webcam 2 already open elsewhere

    ros2 topic echo /workspace_guard/stop             # true = arm must not move
    ros2 run rqt_image_view rqt_image_view /workspace_guard/annotated_image/compressed
    ros2 service call /workspace_guard/reset std_srvs/srv/Trigger            # relearn background / clear latch
    ros2 service call /workspace_guard/reset_learn_now std_srvs/srv/Trigger  # background = next frame

* Start it with the work area clear: it learns the background for the first
  ~15 frames. It reports STOP until it has seen the zone markers.
* `manipulator` (actuation) halts the current motion as soon as the flag goes
  true and refuses to start new ones. If the guard's 10 Hz heartbeat stops
  for 0.5 s, that counts as STOP too. On the real robot the arm will not move
  at all until the guard is running (`require_workspace_guard:=auto`; set
  `workspace_guard:=false` on the actuation launch to switch it off).
* `task_manager` pauses while stopped and resends the interrupted goal when
  the area is clear, instead of going to ERROR.
* Settings: the `workspace_guard:` section of `config/camera_perception.yaml`
  (skin colour range, blob size, debounce, latch, zone margin).
* Tests: `python3 -m pytest test/test_workspace_guard.py -q`

This is a vision aid, not a certified safety device: gloves, long sleeves or
odd lighting can hide skin. Keep the UR's protective stop / e-stop in use.
