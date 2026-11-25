# c2_control_panel

RViz panel to run and test the C2 fastener sorter.

```
ros2 launch actuation actuation.launch.py rviz:=false            # robot without MoveIt's RViz
ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false
ros2 launch c2_control_panel control_gui.launch.py                # RViz + this panel
```
(`ros2 launch c2_bringup sim.launch.py` / `lab.launch.py` start all of it.)

| Part | What it does |
|---|---|
| Devices (top left) | Robot Cam / Overhead Cam / Robot / End Effector: green "Connected" if a message came in the last 3 s (camera 1 image, overhead image, `/joint_states`, `/gripper/state` heartbeat) |
| State bar | task_manager state (`/task_manager/state`), last log line |
| Start / Stop / ABORT / Reset | `/task_manager/command`: sort the tray / finish the fastener in hand then wait / cancel the arm's move now, magnet off / clear ERROR or DONE |
| Fasteners | screws, bolts, washers **on the tray** (camera 1, `/fastener_detector/pieces`) and **sorted** (`/task_manager/sorted`) |
| Magnet | `/gripper/state` |
| Show TF frames / TF tree window | tick box turns RViz's TF display on/off (axes + names of every frame); the button opens `rqt_tf_tree` in its own window |
| Cameras tab | camera 1 = `/fastener_detector/annotated_image/compressed` (detector GUI), overhead = `/overhead_camera/image_raw`; topics editable (ending in `/compressed` = JPEG) |
| Test parts tab | magnet set / on / off (`/set_magnet`), locate tray + rack, scan bins (bin scan pose + read the markers, result in the Bins tab), home, above tray, go to any bin's approach pose (0-8), insert into a bin (full place move in and out, magnet off), pick + put back (pick one part, verify, put it back where it was), sort one fastener. Only when the task is READY, DONE or ERROR |
| Device table | Robot Cam, Overhead Cam, Robot, End Effector (connected = a message in the last 3 s), and Workspace guard: Clear / STOP (hover for the reason) / Not running, with a Reset button for a latched stop and an On switch (off = the arm ignores the guard; asks to confirm; the manipulator keeps the setting until restarted, start-up value: `workspace_guard:=` on lab.launch.py). While it says STOP or Not running the real arm will not move |
| Cameras tab | each pane has a view list: wrist = camera 1 pieces or bin markers (`/bin_tag_detector/annotated_image`), overhead = tray + rack or the workspace guard picture; or type any topic |
| Bins tab | which bin ArUco marker (ids 20-28) each type follows, and the bin it was found in at the last scan. Apply publishes `/cell/set_bin_markers`; scene_visualiser saves it to `~/.ros/c2_bin_markers.yaml`. Start-up values: `marker_*` in `visualisation/config/cell_layout.yaml` |
| Log tab | `/rosout` from task_manager, manipulator, gripper_bridge, tray_localiser, scene_visualiser, fastener_detector |

ABORT cancels the current MoveIt goal and switches the magnet off (the panel and
the task manager both send `/set_magnet 0`); the pendant E-stop is the real stop.
Commands from a terminal: `ros2 service call /task_manager/command custom_interfaces/srv/TaskCommand "{command: start}"`
(start, stop, abort, reset, reset_counts, home, locate, observe, sort_one, bin:<n>).
