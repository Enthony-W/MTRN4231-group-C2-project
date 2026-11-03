# c2_control_panel

RViz panel to run and test the C2 fastener sorter.

```
ros2 launch actuation actuation.launch.py rviz:=false            # robot without MoveIt's RViz
ros2 launch task_manager task_manager.launch.py use_sim:=false auto_start:=false
ros2 launch c2_control_panel control_gui.launch.py                # RViz + this panel
```
(`run_home_sim.sh` / `run_lab.sh` start all of it.)

| Part | What it does |
|---|---|
| State bar | task_manager state (`/task_manager/state`), last log line |
| Start / Stop / ABORT / Reset | `/task_manager/command`: sort the tray / finish the fastener in hand then wait / cancel the arm's move now / clear ERROR or DONE |
| Fasteners | screws, bolts, washers **on the tray** (camera 1, `/fastener_detector/pieces`) and **sorted** (`/task_manager/sorted`) |
| Magnet | `/gripper/state` |
| Cameras tab | camera 1 = `/fastener_detector/annotated_image/compressed` (detector GUI), overhead = `/overhead_camera/image_raw`; topics editable (ending in `/compressed` = JPEG) |
| Test parts tab | magnet set / on / off (`/set_magnet`), locate tray + rack, home, above tray, bin 0/1/2, sort one fastener. Only when the task is READY, DONE or ERROR |
| Log tab | `/rosout` from task_manager, manipulator, gripper_bridge, tray_localiser, scene_visualiser, fastener_detector |

ABORT only cancels the current MoveIt goal; the pendant E-stop is the real stop.
Commands from a terminal: `ros2 service call /task_manager/command custom_interfaces/srv/TaskCommand "{command: start}"`
(start, stop, abort, reset, reset_counts, home, locate, observe, sort_one, bin:<n>).
