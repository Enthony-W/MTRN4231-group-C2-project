# Diagrams (Gateway 2 technical artefacts)

Mermaid sources are in `diagrams/*.mmd` (GitHub renders them); the PNGs next to
them are for slides. Re-render after a change:

```
cd docs/diagrams && for f in *.mmd; do mmdc -i $f -o ${f%.mmd}.png -w 1600 -b white; done
```

## 1. ROS 2 node diagram

Thick arrows are services and actions (client to server), thin arrows are topics,
dotted arrows are TF frames. Blue = our nodes, grey = existing packages, yellow = hardware.

![ROS node diagram](diagrams/ros_nodes.png)

| Interface | Type | From → to | What |
|---|---|---|---|
| `/fastener_detector/pieces` | `vision_msgs/Detection3DArray` | gui_node → task_manager, scene_visualiser, panel | every part camera 1 sees, tray frame, type + score |
| `/locate_tray` | `custom_interfaces/LocateTray` | task_manager → tray_localiser | tray centre from the overhead camera; also sets TF `tray` and `/bin_rack_pose` |
| `manipulate` | `custom_interfaces/Manipulate` action | task_manager → manipulator | PURE_MOVE, MOVE_PICK, MOVE_PLACE (approach, straight line in, magnet, straight line out) |
| `/set_magnet` | `custom_interfaces/SetMagnet` | manipulator, panel → gripper_bridge | strength 0-100 % |
| `/gripper/state` | `std_msgs/Float32` | gripper_bridge → panel | strength confirmed by the Arduino, 1 Hz heartbeat |
| `/cell/bin_labels` | `std_msgs/String` JSON, latched | scene_visualiser → task_manager, panel | which type goes in which bin |
| `/cell/set_bin_markers` | `std_msgs/String` JSON | panel → scene_visualiser | operator picks the bin ArUco marker each type follows (saved to `~/.ros/c2_bin_markers.yaml`) |
| `/cell/bin_marker_types` | `std_msgs/String` JSON, latched | scene_visualiser → task_manager, panel | marker id per type |
| `/bin_tags/scan` | `std_srvs/Trigger` | task_manager → bin_tag_detector | at the bin scan pose: which marker is in each bin slot (also latched on `/cell/bin_markers`) |
| `/workspace_guard/stop` | `std_msgs/Bool`, latched, 10 Hz | workspace_guard → manipulator, task_manager | person's arm in the work area: arm halts, task pauses |
| `/task_manager/command` | `custom_interfaces/TaskCommand` | panel → task_manager | start, stop, abort, reset, home, locate, observe, sort_one, bin:N |
| `/task_manager/state`, `/sorted`, `/held` | `std_msgs/String`, latched | task_manager → panel, scene_visualiser | state, sorted counts, part on the magnet |
| `/tray_pose`, `/storage_bin_rack_pose` | `geometry_msgs/PoseStamped` | task_manager / scene_visualiser → manipulator | tray and rack collision meshes in MoveIt |
| TF `bin_N`, `bin_N_place` | TF | scene_visualiser → task_manager | slot insertion target per bin, 10° down, tool rolled 90° |

## 2. task_manager state machine

![task_manager states](diagrams/task_states.png)

Start: IDLE (home) → LOCATING_TRAY → SCANNING_BINS (wrist camera reads the
bins' ArUco markers from in front of the rack; a type whose marker is not seen
→ ERROR) → MOVING_TO_TRAY. Tests (locate, observe, sort one) skip the scan.
The diagram below predates the bin scan.

Closed loop: VERIFYING compares the part count camera 1 sees before and after
the pick, so a dropped part is re-picked (re-detected first, in case it moved),
and LOCATING_TRAY re-finds the tray and rack, so a moved rack still gets the
right parts.

## 3. End effector: electrical and serial interface

![End effector circuit](diagrams/end_effector_circuit.png)

- Firmware: `firmware/gripper_driver/gripper_driver.ino`. `M<0-100>` sets the
  strength, `?` reports it. Magnet off at boot, and off if no command for 3 s
  (the bridge sends `?` every second, so the magnet drops if ROS dies).
- Bridge: `src/actuation/src/gripper_bridge.cpp`. Ctrl+C or a crash with the
  magnet on switches it off; a hung or unplugged Arduino is reported, not a crash.

## 4. CAD

| Part | Files |
|---|---|
| End effector | `images/end_effector_cad.png`; meshes in `src/visualisation/meshes/` (`custom_attachment.stl`, `universal_attachment.stl`, `tool_attachment.stl`). Full assembly (Fusion / STEP): Nextcloud `Group Assignment/End Effector CAD/` |
| Bin rack | `src/bin_rack_description/` (URDF + slot frames), `src/visualisation/meshes/storage_bin_assembly.obj` |
| Rack ArUco markers | `images/rack_marker_placement.png` |
| Tray | `src/visualisation/meshes/unsorted_tray.obj` |

![End effector CAD](images/end_effector_cad.png)

## 5. RViz: the parts the arm handles

Parts camera 1 sees are drawn on the tray floor (blue bar = screw, orange =
hex_bolt/nut, green disc = washer; gone 3 s after camera 1 stops), and the part
on the magnet is drawn on the magnet face from the pick until it is placed
(`/task_manager/held`). The tool turns yellow while the magnet is on.

| On the tray | On the magnet |
|---|---|
| ![parts on the tray](images/rviz_fasteners_on_tray.png) | ![part on the magnet](images/rviz_part_on_magnet.png) |
