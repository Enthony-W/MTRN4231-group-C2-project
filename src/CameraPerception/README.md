### pip3 install --user opencv-python-headless PyQt5 "numpy<2"
### colcon build --packages-select fastener_detector
### source install/setup.bash
### ros2 launch fastener_detector fastener_detector.launch.py

## Coordinates (camera 2 = where the tablet is, camera 1 = where the parts are)

All in millimetres. Robot base = (0, 0); the tablet sits in the x < 0, y < 0 area.

1. **Tablet markers 0-3** (ArUco 4x4_50) on the tablet's corners:
   0 bottom-left, 1 top-left, 2 top-right, 3 bottom-right, stuck on upright.
   Tray (0, 0) = **centre of marker 0**; x towards marker 3, y towards 1.
   **Camera 2 measures the global (x, y) of each marker's centre** (the
   picture shows them as a perspective-warped rectangle; the base-marker
   calibration turns it into true mm) and from those the spacing
   0 -> 3 and 0 -> 1. The config has the hand-measured spacing
   (`tray_marker_spacing_x_mm: 270.0`, `_y_mm: 180.0`); set them to `0.0`
   to use camera 2's measurement instead. The GUI shows both, as a check.
   `tray_marker_size_mm` (black square side) lets camera 1 keep working
   when a part covers a marker.
2. **Robot-base marker for camera 2** (default `base_marker_id: 10`):
   put ArUco marker 10 (4x4_50) flat at the base of the robot where camera 2
   can see it, and set `ref_marker_size_mm` (black square side). Its
   **centre is global (0, 0)**, and the axes follow camera 2's picture:
   **up = +x, down = -x, left = +y, right = -y**. The marker can be stuck
   down any way round. Camera 2's picture shows red `+x` / green `+y`
   arrows from it so you can check.
   *Alternative* (`base_marker_id: -1`): tape 2+ markers (ids 10, 11, ...
   never 0-3) on the table, measure each CENTRE in the robot frame and set
   `ref_markers: "10,-100,-100,0; 11,-800,-600,0"` (id, x, y, yaw).
   yaw = which way the marker's top edge faces: 0 = towards +y, 90 =
   towards -x.
3. **Camera 1** ~330 mm above the tablet, marker 0 at the bottom-left of its
   picture.
4. Run both webcams. Two windows open ("Coordinate windows" re-opens them):
   the next piece in tray mm, and in robot mm with a map. One piece at a
   time: screws, then bolts (nuts), then washers; nearest the robot first.
   Camera 2 also reports the white area's centre and the tablet angle.
   The main window's right-hand panel has a **Target** box: the next piece
   (screw -> bolt -> washer), its tray-local mm, its **global mm**, what's
   left, and camera 2's measured centres of markers 0-3.

### Saved files (and what happens when things move)

While running, two text files are kept up to date in `coord_output_dir`
(default `~/ws` = the repo folder):

* `tray_global_coord.txt` - middle of the tray (`centre_x_mm`,
  `centre_y_mm`) and its orientation (`angle_deg` = tray x axis, marker
  0 -> 3, from global +x), plus marker 0's position and the tray size.
* `piece_global_coord.txt` - the ONE piece to pick (screw -> bolt ->
  washer): `type`, global `x_mm`, `y_mm`, `angle_deg`, its tray-local
  position and a `piece_id`.

Plain `key: value` lines. **Only use the numbers when `valid: true`.**
A file is only rewritten when something changes, and is replaced in one
go so a reader never sees half a file.

| What happens | tray file | piece file |
|---|---|---|
| Tray moved (> `tray_move_mm` / `tray_move_deg`) | `MOVING`, not valid, old numbers kept | `WAITING_FOR_TRAY`, not valid |
| Tray still again for `settle_checks` checks | new pose saved, `revision` + 1 | global position recalculated from its tray position (same `piece_id`) |
| Piece moved on the tray (> `piece_move_mm`) | - | `PIECE_MOVING`, not valid, then the new position once still |
| Piece picked / gone for `lost_checks` checks | - | `NONE`; the next piece settles and gets a new `piece_id` |
| Different piece chosen | - | `NEW_PIECE_SETTLING`, then the new piece |
| Camera 2 loses the tray for `lost_checks` checks | `NOT_SEEN`, last position kept | `WAITING_FOR_TRAY` |
| Short dropouts (arm passes over a marker) | ignored | ignored |

`/fastener_detector/target_pose` is only published while the piece file
is valid, with the same numbers.

Topics: `/fastener_detector/target_pose` (PoseStamped, metres, frame
`global_frame`, tool pointing down - ready for the Manipulate action),
`/fastener_detector/target_json`, `/fastener_detector/tray_pose`.

### TF tree

The GUI node broadcasts (metres, ROS standard):

```
base (global_frame - the UR "base" frame the manipulator uses)
 └─ tray              marker 0's centre on the tray surface (z = pick_z_mm),
     │                x -> marker 3, y -> marker 1, z up   [from camera 2]
     ├─ pick_target   the ONE piece to pick next (yaw = screw direction)
     └─ camera1_optical  camera 1, cam1_height_mm (330) above the tray,
                         z looking down, x = picture right   [from camera 1]
```

Check it: `ros2 run tf2_tools view_frames` (writes frames.pdf),
`ros2 run tf2_ros tf2_echo base pick_target`, or rviz2 -> Add -> TF.
The robot side can just look up `base -> pick_target`.
If camera 1 is on the robot, the URDF already knows where it is; then treat
`camera1_optical` here as a check (rename it, e.g. camera1_estimated, so it
doesn't clash with a URDF frame - a TF frame can only have one parent).

### Integration with task_manager (added)

* `/fastener_detector/pieces` (vision_msgs/Detection3DArray, frame `tray`,
  metres): every piece camera 1 sees, published only while the tray markers
  are seen (`localiser_topic`). task_manager reads `/fastener_localiser/detections`
  from fastener_localiser (localiser_node.py); remap this onto it to use the
  GUI's positions instead.
* `global_frame` is `base`: the manipulator only accepts goals in that frame.

## Bin ArUco tags (wrist camera)

Each storage bin has a tag (DICT_4X4_50, 20 mm black square) centred on its
front face 30 mm below the slot. The tag ID is what the bin holds:
20 = hex_screw, 21 = hex_bolt, 22 = washer (`tag_types`).

```
ros2 launch fastener_detector bin_tags.launch.py               # real wrist camera
ros2 launch fastener_detector bin_tags.launch.py use_sim:=true # simulated camera
ros2 topic echo /cell/bin_tags                                  # {"bin_0": "washer", ...}
ros2 run rqt_image_view rqt_image_view /bin_tag_detector/annotated_image
```

`bin_tag_detector` turns each tag into a position in `base` (TF of
`wrist_camera_optical`, from the URDF) and gives it to the bin whose tag spot
(`tag_offset_m` in the `bin_<n>` frame) is closest. It only uses images taken
while the camera is still, needs a clear match and the same bin 3 times in a
row. scene_visualiser shows the result (green labels) and task_manager places
each type in its tagged bin, after reading them from the scan pose.

## MVP pipeline: overhead camera + camera 1 -> task_manager

* **Tray and rack** - `tray_localiser` (overhead camera, `overhead_camera.launch.py`).
  On every `/locate_tray` call it warps one photo top-down with the table's
  reference markers (7-10) and finds:
  * the tray centre + yaw (returned to task_manager, frame `tray`),
  * `base -> tray_markers` (static TF): marker 0's centre, x towards marker 3,
    y towards marker 1 - the frame camera 1's pieces are in,
  * the storage bin rack from markers 4, 5 (behind the bin panel) and 14, 15
    (in front of the bins) on its base plate - any 2 seen are enough
    (`rack_ids`, `rack_marker_xy` = their centres in the `bin_rack` frame;
    print `markers/rack_markers_ids_4-5-14-15.pdf`, page 2 = where) -> `/bin_rack_pose`
    (latched). scene_visualiser moves the bin frames and the manipulator's
    collision mesh to it. Not seen = the rack stays at `cell_layout.yaml`'s pose.
* **Pieces** - the GUI (camera 1) publishes every piece on
  `/fastener_detector/pieces` (vision_msgs/Detection3DArray, frame
  `tray_markers`). task_manager picks the most confident one (TF to `base`,
  tool straight down, `pick_z` above the table) and counts them to check the pick.
* `cam2_find_tray` is off: the overhead camera does that job, and the GUI's
  camera 2 would publish `tray_markers` a second time.
* Tray markers must be stuck as the GUI expects: 0 bottom-left, 1 top-left,
  2 top-right, 3 bottom-right, seen from above (tray_localiser warns if not).

Check a photo offline: `ros2 run fastener_detector locate_tray photo.jpg --params config/detector_params.yaml`
(prints tray, tray_markers frame and rack).
