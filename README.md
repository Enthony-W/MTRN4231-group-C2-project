# MTRN4231 Group C2 - "The Screw Ups": fastener sorter

UR5e + custom electromagnet end effector. An overhead camera finds the tray and
the bin rack (ArUco markers), camera 1 (fastener detector GUI) finds the screws,
bolts and washers on the tray, and the arm picks each one with the magnet and
places it into its bin through the bin's front slot. Run and test it from the
**C2 Control** panel in RViz.

## Quick start

1. **Container** (Mac or Linux): `cd docker && ./4231.sh up` (first time ~30 min),
   then on a Mac `./4231.sh desktop` and open a terminal in the browser desktop.
   This repo is mounted at `~/4231` in the container. Details: `docker/README.md`.
2. **Build:** `cd ~/4231 && colcon build`
3. **At home (everything simulated):** `bash scripts/run_home_sim.sh`
4. **In the lab:** `PICK_Z=0.015 bash scripts/run_lab.sh 192.168.0.100 /dev/ttyACM0`,
   press Play on the pendant when it says so. Then in the panel:
   Test parts tab (magnet, locate tray + rack, home, above tray, bin approach,
   sort one), then **Start**. Stop everything: `tmux kill-session -t c2`.
5. **Tests:** `bash tests/run_all_tests.sh`, `bash tests/run_error_tests.sh` (see `tests/README.md`).

Diagrams (ROS nodes, state machine, end-effector circuit, CAD): `docs/DIAGRAMS.md`.
What is left before the final demo: `docs/FINISHING_PLAN.md`.

## Before the lab

- Arduino: flash `firmware/gripper_driver/gripper_driver.ino`; magnet on the MOS
  board with a 1N4004 across it (stripe to V+).
- Markers (print at 100 %): table reference 7-10 (`src/CameraPerception/markers/aruco_ids_7-9_70mm.pdf`
  + 10), tray 0-3 (0 bottom-left, 1 top-left, 2 top-right, 3 bottom-right, seen
  from above), rack 4, 5, 14, 15 (`src/CameraPerception/markers/rack_markers_ids_4-5-14-15.pdf`,
  page 2 shows where).
- Measure: `PICK_Z` (magnet height above the table when picking),
  `rack_marker_xy` / `reference_xy` in `src/CameraPerception/config/detector_params.yaml`.
- Bins: `bin_labels` in `src/visualisation/config/cell_layout.yaml` (or the panel's
  **Bins** tab while running). How parts go in: `place_roll`, `place_pullback`, `top_row_from_above`
  in the same file.

## Packages (`src/`)

| Package | Role |
|---|---|
| `actuation` | manipulator (MoveIt, `manipulate` action), gripper_bridge (ROS <-> Arduino serial, `/set_magnet`) |
| `task_manager` | the sorting state machine; `/task_manager/command` for the panel |
| `CameraPerception` (`fastener_detector`) | detector GUI (camera 1), tray + rack localiser (overhead camera), bin tags |
| `visualisation` | URDF with the end effector, scene markers (tool, tray, rack, safety walls), bin frames |
| `bin_rack_description` | bin rack geometry and bin target poses |
| `c2_control_panel` | the RViz control panel |
| `custom_interfaces` | Manipulate.action, SetMagnet, LocateTray, TaskCommand |

Other folders: `scripts/` (run / lab helpers), `tests/`, `firmware/`, `tools/`
(USB relay for a Mac host), `docker/` (container setup), `docs/`.
