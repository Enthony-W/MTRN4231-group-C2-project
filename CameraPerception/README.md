### pip3 install --user opencv-python-headless PyQt5 "numpy<2"
### pip3 install --user torch transformers pillow   # optional: CLIP labels
### colcon build --packages-select fastener_detector
### source install/setup.bash
### ros2 launch fastener_detector fastener_detector.launch.py

The launch runs the detector **headless** by default: the same one-process
detector as the GUI, no window, reading `source` (default the wrist stream
`camera:http://localhost:8082/video`) straight away. The C2 control panel's
**Detector** tab runs it: status, Start / Stop, camera or video file,
detection switches and tuning (live parameters on `/fastener_detector`).
Without the panel: `ros2 topic echo /fastener_detector/status`,
`ros2 service call /fastener_detector/command custom_interfaces/srv/TaskCommand "{command: stop}"`
(`start`, `source:camera:0`, `source:/path/video.mp4`),
`ros2 param set /fastener_detector detect_every 5`.
Camera 2 at the same time (Tony's "2nd webcam"): `source2:=camera:http://localhost:8081/video`
or `cam2:source:...` / `cam2:start` / `cam2:stop` on the command service; its
topics and status are under `/fastener_detector/cam2/`. In headless mode
camera 2 never publishes the tray TF (`cam2_find_tray: false`): the overhead
tray localiser owns `base -> tray_markers`.

Unplugged cameras: `tools/webcam_http_server.py` reopens a camera that stops
delivering (by name, every 2 s) and no longer resends a frozen last frame;
`scripts/start_detector.sh` (run by `lab.launch.py`) restarts a stream that
stopped and restarts both on SIGUSR1 (panel: Detector tab -> Restart
cameras); `video_source` (wrist / overhead readers) retries a missing stream
every 3 s and has `~/reopen` (std_srvs/Trigger); the detector retries every
5 s and takes `restart` on `/fastener_detector/command`.
The window (tuning, two cameras, coordinate windows): `mode:=gui`
(`lab.launch.py detector_gui:=true`).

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

## Bin ArUco markers (wrist camera)

Each storage bin carries one marker - DICT_4X4_50, ids 20-28, 25 mm black
square - on a 46 x 33 mm card with a 15 mm flap
(`markers/bin_markers_ids_20-28_25mm.pdf`). The flap hooks over the bottom
lip of the bin's slot, so the card hangs flat on the front face and the
marker centre is 34.2 mm below the slot centre (17.7 mm half-slot + 16.5 mm
half-card). The control panel's Bins tab
says which marker each fastener type follows, so bins can be swapped around
the rack and the parts still go to the right bin.

On every Start, after the overhead camera has located the tray and rack,
task_manager moves the wrist camera in front of the rack, 45 deg down,
0.37 m from the middle marker (the same camera distance as above the tray)
and calls `/bin_tags/scan`. `bin_tag_detector` looks for `scan_time_s`
(2 s) at pictures taken while the camera is still, turns each marker into a
point in `base` (TF of `wrist_camera_optical`) and gives it to the bin slot
whose marker spot (`tag_offset_m` in the `bin_<n>` frame) is nearest. The
wrist camera's focal length is not needed: one depth scale is fitted per
picture so the markers land on the rack face (and logged, as a check). If a
type's marker is not found, task_manager stops in ERROR.

```
ros2 launch fastener_detector bin_tags.launch.py               # real wrist camera (fastenercam :8082)
ros2 launch fastener_detector bin_tags.launch.py use_sim:=true # simulated camera
ros2 service call /bin_tags/scan std_srvs/srv/Trigger           # scan by hand: {"bin_0": 22, ...}
ros2 topic echo /cell/bin_markers                               # last scan
ros2 run rqt_image_view rqt_image_view /bin_tag_detector/annotated_image
```

Tests: `python3 -m pytest test/test_bin_tags.py -q`

## Settings: two files

* `config/camera_perception.yaml` (Tony): the shared camera and ArUco
  defaults, the classifier, the workspace guard, GUI timing and drawing
  colours. Read through `fastener_detector/settings.py`.
* `config/detector_params.yaml`: the lab setup on top of that - camera
  resolution and stream URLs for the GUI, its coordinates/TF settings, the
  overhead `tray_localiser`, the wrist `fastener_localiser` and the bin tag
  reader. The launch files load it, so its values win for those nodes.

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

## Screw, nut or washer? CLIP second opinion

The classical classifier (`classifier.py`) still finds and measures every
part. CLIP (OpenAI's image/text model, `clip_labeller.py`) then looks at a
small square picture of each part and says screw, nut or washer. No
training is needed: CLIP compares each picture with a few written
descriptions of each type (`PROMPTS` in `clip_labeller.py`).

**CLIP only changes the label, never the geometry.** Each part's outline
and centre, and a screw's rotated box (its direction, so the pick yaw) and
head, always come from the edge-based measurements in `classifier.py`. If
CLIP turns a part into a screw, its box and head are measured from its
edges the same way (`minAreaRect` of the outline, `_screw_head`). If CLIP
turns a screw into something else, it loses them.

How each label is decided:

| CLIP says | Result |
|---|---|
| a type, at least `clip_min_conf` (0.6) sure | CLIP's label (`info.reason` says so) |
| a type, less sure | the classical label stands |
| "not a fastener", sure | kept, or dropped with `clip_drop_non_fasteners: true` |
| a type, for a blob the rules threw away | kept only at `clip_rescue_min_conf` (0.8) or more |

Every detection's `info` (in `detections_json`) has `clip_label`,
`clip_conf` and `classical_label`, so you can see where they disagree.
The thickness check (below) runs after CLIP and still has the last word on
washer vs hex bolt when the depth gives an answer.

* Install: `pip3 install torch transformers pillow` (the Docker image does
  this, with CPU-only torch, and pre-downloads the model;
  `--build-arg INSTALL_CLIP=0` skips it). The first run downloads the model
  (~600 MB) into `~/.cache/huggingface`. If anything is missing, the
  detector prints one warning and uses the classical labels.
* Settings: `clip_*` in the `classifier:` section of
  `config/camera_perception.yaml`. They are live ROS parameters too:
  `ros2 param set /fastener_detector clip_enabled false`,
  `ros2 param set /fastener_detector clip_min_conf 0.7`.
* Speed: ViT-B/32 on a CPU takes ~30-60 ms per part, and only runs on
  checks (`detect_every`), not on every frame. `clip_model:
  openai/clip-vit-large-patch14` is more accurate but ~5x slower; use it
  with a GPU (`clip_device: "0"`).
* Off everywhere for one run: `FASTENER_DISABLE_CLIP=1`.
* Tests: `python3 -m pytest test/test_clip_labeller.py -q` (stand-in model,
  no torch needed). The other classifier tests run with CLIP off.
* Not used by the `yolo` backend (a trained YOLO already gives labels).

## Washer or hex bolt? Checked by thickness (wrist RealSense D435)

From above, a washer and a hex bolt / nut can look alike. `fastener_localiser`
measures each one's height above the tray in the D435's depth image
(aligned to the colour picture): a plane is fitted to the tray in a ring
around the part, and the part's height is taken from that plane (allows for
a tilted camera; the washer's hole is ignored). Up to `washer_max_mm` (5) =
washer, from `bolt_min_mm` (6) = hex bolt, and that label goes to
task_manager. Between the two, or with no usable depth (shiny metal, no
depth image), the colour label stands - a part that shows no depth is never
called a washer just because the tray around it is flat.

* Depth from Windows: `python tools/webcam_http_server.py --realsense
  --port 8082` (needs `pip install pyrealsense2`): `/video` as before plus
  `/depth`. `scripts/start_detector.sh` (and so `lab.launch.py`) starts the
  wrist stream like that, falling back to colour only (no thickness check)
  if pyrealsense2 / the RealSense isn't there. Or the ROS driver:
  `depth_source: topic` (fastener_localiser only).
* The headless / GUI detector (`fastener_detector`, the lab setup) publishes
  the pieces itself, so it runs the same check on camera 1
  (`depth_source` in its section of `detector_params.yaml`; results on
  `/fastener_detector/thickness`). `fastener_localiser` does it in
  `mode:=nodes`.
* Each check: `ros2 topic echo /fastener_localiser/thickness`; a changed
  label is also logged.
* Code: `fastener_detector/thickness.py` (measuring, no ROS),
  `depth_source.py`; tests: `test/test_thickness.py` (synthetic D435 depth:
  noise, missing pixels, tilted camera).
* The camera must be at least ~0.2 m from the tray (D435 at 848x480 depth);
  at the observe pose it is ~0.37 m.

## Workspace guard (stops the arm when a person reaches in)

Webcam 2 looks down on the cell. The area inside the global ArUco markers is
the guarded zone; if a human arm (skin-coloured, not a colour of the table,
not part of the learned background and not just a shadow) is seen inside
it, the robot arm stops. It may move again 1 s after the area is clear.

The lab bench is wood, which is skin coloured: the guard learns which
skin-like colours the empty table has and ignores them (skin is pinker than
wood). These "table colours" are saved to
`~/.cache/fastener_detector/guard_table_colours.npy` and keep adapting to the
light. With the saved file, an arm in the zone while the guard is learning
its background is still spotted. Delete the file (or call
`reset_learn_now` with the area clear) after changing the table or lights.

    ros2 launch fastener_detector workspace_guard.launch.py                     # opens camera:2
    ros2 launch fastener_detector workspace_guard.launch.py source:=camera:/dev/video2
    ros2 launch fastener_detector workspace_guard.launch.py zone_marker_ids:="'0 1 2 3'"
    ros2 launch fastener_detector workspace_guard.launch.py image_topic:=/overhead_camera/image_raw  # webcam 2 already open elsewhere

    ros2 topic echo /workspace_guard/stop             # true = arm must not move
    ros2 run rqt_image_view rqt_image_view /workspace_guard/annotated_image/compressed
    ros2 service call /workspace_guard/reset std_srvs/srv/Trigger            # relearn background / clear latch
    ros2 service call /workspace_guard/reset_learn_now std_srvs/srv/Trigger  # background = next frame

* Start it with the work area clear: it learns the background from the
  first ~15 still frames, and reports STOP until it has, and until it has
  seen the zone markers. An arm in the zone restarts the learning.
* Debugging false stops: `debug_overlay: true` (default) tints every stage
  on `~/annotated_image`: blue = skin coloured but a table colour (ignored),
  yellow = skin coloured but still or a shadow, red = arm pixels, orange
  outline = an arm blob that stops the robot, grey outline = too small to
  count; the legend gives each stage's share of the zone. The fastener GUI
  draws the same overlay on camera 2's picture ("Arm guard overlay: Cam 2",
  on by default; Cam 1 for replaying a recording as source 1). That is a
  preview run in the GUI - the robot listens to the guard node.
* Replay a recording of webcam 2 (no ROS needed), e.g. after changing a
  setting: `python3 tools/guard_replay.py recording.mp4 [--set k=v]`.
  Writes `recording_guard.mp4` with the overlay and prints when it stopped.
* `manipulator` (actuation) halts the current motion as soon as the flag goes
  true and refuses to start new ones. If the guard's 10 Hz heartbeat stops
  for 0.5 s, that counts as STOP too. On the real robot the arm will not move
  at all until the guard is running (`require_workspace_guard:=auto`; set
  `workspace_guard:=false` on the actuation launch to switch it off).
* `task_manager` pauses while stopped and resends the interrupted goal when
  the area is clear, instead of going to ERROR.
* Settings: the `workspace_guard:` section of `config/camera_perception.yaml`
  (skin colour range, table colours, shadows, blob size, debounce, latch,
  zone margin). `zone_extend_right_mm: 100` pushes the zone's right edge
  (in webcam 2's picture) 100 mm past markers 9/10 so the front of the bin
  rack is guarded too; the 70 mm marker squares (`zone_marker_size_mm`) are
  the ruler. Left/top/bottom work the same way.
* Tests: `python3 -m pytest test/test_workspace_guard.py -q`

This is a vision aid, not a certified safety device: gloves, long sleeves or
odd lighting can hide skin. Keep the UR's protective stop / e-stop in use.
