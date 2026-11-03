# Integration notes - what came from whose code

## Base: madhav_branch, everyone's work merged on top

**Madhav (kept as the base):** manipulator - magnet-face targets (EE_OFFSET_Z 0.1),
IK-seeded planning with retries, RRTConnect, 0.10 m margin inside the safety
planes, rack / tray collision meshes from `/storage_bin_rack_pose` and
`/tray_pose`, `/set_magnet`; tool collision = `tool_attachment.stl`;
task_manager state machine and `/locate_tray` (overhead camera tray localiser).

**Anthony:** scene_visualiser (end effector, magnet colour + strength, tray and
rack meshes, safety-plane boxes), tool attachment geometry and its 90 deg z turn.

**Tony:** fastener detector GUI (camera 1): classifier, coordinates, the pieces
in the tray-marker frame (`/fastener_detector/pieces`) that drive the picks.

**Zack:** end effector + Arduino firmware, gripper_bridge (serial / tcp / simulate,
reply matching, heartbeat + firmware watchdog), bin rack package and bin frames,
rack located from markers 4, 5, 14, 15 with the tray, `tray_markers` frame,
task_manager additions (bins by label, empty-bin fallback, retries via home,
per-type magnet strength, operator commands), the C2 Control RViz panel,
see-through safety walls, tests.

## Changes made to others' code while merging

- manipulator: an unchanged rack / tray pose is not re-sent to MoveIt (re-sending
  the big mesh every second sometimes hung it); the start-up magnet-off call is
  retried (the bridge may still be opening the Arduino).
- Tony's GUI: pieces on `/fastener_detector/pieces` in frame `tray_markers`;
  camera 2 tray finding off (the overhead camera does it).

## Placement

Every bin, every row, through its front slot at the same angle (tool along the
bin axis, 10 deg below horizontal), coming in `place_retract_dist` along that
axis. `place_roll` / `top_row_from_above` in `visualisation/config/cell_layout.yaml`.

## Layout values to measure in the lab

`PICK_Z`, `rack_marker_xy` and `reference_xy` (`detector_params.yaml`), rack
centre at y <= -0.08 in base (bins at +y get too close to the safety margin),
about 10 cm between the rack and the tray.
