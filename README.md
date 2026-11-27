# The Screw Ups: Autonomous Fastener Sorter (MTRN4231 Group C2)

> **DRAFT.** Lines starting with **TODO** need the team: video, photos, lab
> results, roles. Everything else is taken from the code on this branch;
> check it against the final branch before submission.

A UR5e arm with a custom variable-strength electromagnet sorts a mixed tray of
hex screws, hex nuts ("bolts") and washers into a rack of storage bins. Two
cameras close the loop: an overhead camera keeps track of the tray and the bin
rack, and a wrist camera classifies the parts, checks every pick and reads an
ArUco marker on each bin, so the bins can be rearranged and parts still go to
the right place. The whole cell is run and tested from a custom RViz panel.

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [System Architecture](#2-system-architecture)
3. [Technical Components](#3-technical-components)
4. [Installation and Setup](#4-installation-and-setup)
5. [Running the System](#5-running-the-system)
6. [Results and Demonstration](#6-results-and-demonstration)
7. [Discussion and Future Work](#7-discussion-and-future-work)
8. [Contributors and Roles](#8-contributors-and-roles)
9. [Repository Structure](#9-repository-structure)
10. [References and Acknowledgements](#10-references-and-acknowledgements)

---

## 1. Project Overview

### Problem and customer

Workshops and fastener distributors sort mixed screws, nuts and washers by
hand for stocktakes, kitting and order picking. The job is repetitive, slow
and error-prone. Our customer is a small manufacturing workshop that wants a
cell an operator can load with a tray of mixed ferrous fasteners, press
**Start**, and come back to sorted bins.

### What the robot does

1. **Locates** the tray and the bin rack anywhere on the table with the
   overhead camera (ArUco markers on the tray, the rack and the table).
2. **Reads the bins**: the wrist camera looks at the front of the rack and
   reads the ArUco marker on each bin. The operator has told the system which
   marker each fastener type belongs to, so bins can be swapped freely.
3. **Classifies** the parts on the tray with the wrist camera (classical
   OpenCV shape analysis finds and measures each part from its edges, and
   OpenAI's CLIP gives a second opinion on whether it is a screw, nut or
   washer) and chooses the next one to pick.
4. **Picks** it with the electromagnet, returns above the tray and
   **verifies** the part really left the tray (re-picks if it was dropped).
5. **Places** it through the front slot of the bin for its type, then repeats
   until the tray is empty.
6. A **workspace guard** on the overhead camera pauses the arm whenever a
   person's hand enters the work area and resumes once it is clear.

Every moving element (arm, held part, tray, rack, bins and their contents) is
shown live in RViz.

### Demonstration video

> **TODO:** 10-30 s video of one full cycle (Start, bin scan, pick, verify,
> place) with RViz beside the real robot. Link (YouTube / OneDrive) or embed:
>
> `[![Demo video](docs/images/video_thumbnail.png)](https://LINK)`

---

## 2. System Architecture

### 2.1 ROS 2 nodes, topics, services and actions

```mermaid
flowchart LR
  classDef cam fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef ctl fill:#fff3e0,stroke:#ef6c00,color:#000
  classDef act fill:#e8f5e9,stroke:#2e7d32,color:#000
  classDef vis fill:#f3e5f5,stroke:#6a1b9a,color:#000
  classDef hw  fill:#eeeeee,stroke:#616161,color:#000

  OVH[(Overhead camera)]:::hw
  WR[(Wrist camera)]:::hw
  ARD[(Arduino + magnet)]:::hw
  UR[(UR5e)]:::hw

  GUI["fastener_detector<br/>(part detector, headless)"]:::cam
  TL[tray_localiser]:::cam
  BT[bin_tag_detector]:::cam
  WG[workspace_guard]:::cam
  TM[task_manager]:::ctl
  PANEL["C2 control panel<br/>(RViz plugin)"]:::ctl
  MAN[manipulator]:::act
  GB[gripper_bridge]:::act
  MG[move_group]:::act
  DRV[ur_robot_driver]:::act
  SV[scene_visualiser]:::vis

  WR --> GUI
  WR --> BT
  OVH -- /overhead_camera/image_raw --> TL
  OVH -- /overhead_camera/image_raw --> WG

  GUI -- "/fastener_detector/pieces<br/>(Detection3DArray)" --> TM
  TL -- "/locate_tray (srv LocateTray)" --> TM
  TL -- /bin_rack_pose --> SV
  TM -- "/tray_pose" --> SV
  TM -- "/tray_pose (collision object)" --> MAN
  BT -- "/bin_tags/scan (srv Trigger)" --> TM
  BT -- /cell/bin_markers --> SV
  WG -- "/workspace_guard/stop (Bool, 10 Hz)" --> MAN
  WG -- /workspace_guard/stop --> TM

  PANEL -- "/task_manager/command (srv TaskCommand)" --> TM
  PANEL -- /cell/set_bin_markers --> SV
  PANEL -- /workspace_guard/enable --> MAN
  SV -- "/cell/bin_labels, /cell/bin_marker_types" --> TM
  TM -- "/task_manager/state, /sorted, /held" --> PANEL
  TM -- "manipulate (action Manipulate)" --> MAN

  MAN -- "/set_magnet (srv SetMagnet)" --> GB
  GB -- "USB serial" --> ARD
  MAN -- "MoveGroup / ApplyPlanningScene" --> MG
  MG -- trajectories --> DRV --> UR
  SV -- "/scene_visualiser/markers, TF" --> RVIZ[RViz]:::vis
```

> **TODO:** add an `rqt_graph` screenshot from a running system
> (`docs/images/rqt_graph.png`) as a check against this hand-drawn graph.

### 2.2 Packages

```mermaid
flowchart TB
  subgraph perception["fastener_detector (src/CameraPerception)"]
    gui[part detector] --- tl[tray_localiser] --- bt[bin_tag_detector] --- wg[workspace_guard]
  end
  subgraph control["task_manager"]
    tm[task_manager state machine]
  end
  subgraph actuation["actuation"]
    man[manipulator] --- gb[gripper_bridge]
  end
  subgraph viz["visualisation + bin_rack_description"]
    sv[scene_visualiser] --- urdf[URDF: UR5e + end effector, rack, bins]
  end
  subgraph ui["c2_control_panel"]
    panel[RViz panel]
  end
  ifc["custom_interfaces<br/>Manipulate.action, SetMagnet, LocateTray, TaskCommand"]
  perception -->|parts, tray pose, bin markers, guard| control
  ui -->|commands| control
  control -->|Manipulate goals| actuation
  perception -->|tray / rack poses| viz
  viz -->|bin frames + labels| control
  ifc -.-> control & actuation & perception & ui
```

| Package | Contents |
|---|---|
| `task_manager` | The sorting state machine; the only node that decides what happens next. |
| `actuation` | `manipulator` (MoveIt 2 motion planning, `manipulate` action server, collision scene, safety stop) and `gripper_bridge` (ROS ↔ Arduino serial). Launches the UR driver and MoveIt. |
| `fastener_detector` (`src/CameraPerception`) | All vision: part detector (wrist camera; runs headless, controlled from the panel's Detector tab, or with its own window via `detector_gui:=true`), tray + rack localiser (overhead), bin marker reader (wrist), workspace guard (overhead), camera stream sources. |
| `visualisation` | URDF of the UR5e with our end effector; `scene_visualiser` (tray, rack, bins, held part, bin labels in RViz; bin TF frames). |
| `bin_rack_description` | Bin rack geometry and the slot/place pose of each of the 9 bins. |
| `c2_control_panel` | RViz panel: start/stop, per-part tests, bin marker assignment, part detector (start/stop, camera, settings, status), camera views, device status. |
| `c2_bringup` | Launch files that start the whole cell in one command: `lab.launch.py` (real robot) and `sim.launch.py` (everything simulated). |
| `custom_interfaces` | Our action and service definitions (below). |

### 2.3 Node functions

| Node | Function |
|---|---|
| `task_manager` | Runs the state machine (2.4), sends `Manipulate` goals, checks every pick, handles operator commands and retries. |
| `manipulator` | Turns a goal into motion: plans with MoveIt (cost terms that avoid big wrist rotations and awkward elbow configurations, hard height limit, safety-plane collision boxes), linear approach/retract for picks and places, switches the magnet, and halts at once on a workspace-guard stop. |
| `gripper_bridge` | `/set_magnet` service → `M<0-100>` serial commands; 1 Hz heartbeat; magnet off on exit or Arduino loss. |
| `fastener_detector` (GUI) | Wrist camera: finds the tray markers, segments and classifies every part, publishes them as `/fastener_detector/pieces` in the tray frame. |
| `tray_localiser` | Overhead camera: tray pose (markers 0-3) and rack pose (markers 4, 5, 14, 15) relative to table markers 7-10; `/locate_tray` service and a live update every 0.5 s. |
| `bin_tag_detector` | Wrist camera at the bin scan pose: which bin marker (IDs 20-28) is in which rack slot; `/bin_tags/scan`. |
| `workspace_guard` | Overhead camera: skin-coloured, non-background blobs inside the table-marker zone → `/workspace_guard/stop`. |
| `scene_visualiser` | RViz markers and TF for tray, rack and bins; keeps the type → marker assignment and turns each bin scan into `/cell/bin_labels`. |
| `video_source` | Publishes a camera or HTTP stream (Windows webcam server) as an image topic. |

### 2.4 State machine (closed-loop behaviour)

```mermaid
stateDiagram-v2
  [*] --> READY
  READY --> IDLE: Start
  IDLE --> LOCATING_TRAY: at home
  LOCATING_TRAY --> SCANNING_BINS: tray + rack found (Start only)
  SCANNING_BINS --> MOVING_TO_TRAY: every type's marker found
  SCANNING_BINS --> ERROR: marker missing
  MOVING_TO_TRAY --> DETECTING
  DETECTING --> PICKING: part chosen
  DETECTING --> DONE: tray empty
  PICKING --> RETURNING
  RETURNING --> VERIFYING
  VERIFYING --> PLACING: part left the tray
  VERIFYING --> DETECTING: dropped, re-detect and re-pick
  PLACING --> MOVING_TO_TRAY: next part
  PLACING --> READY: Stop requested / one-part test
  DONE --> READY: reset
  ERROR --> READY: reset
  READY --> TESTING: test button
  TESTING --> READY
  note right of PICKING
    Any state pauses while the workspace guard
    reports STOP and resumes, re-sending the
    interrupted goal, once the area is clear.
  end note
```

Failed moves are retried (via home) up to two times before `ERROR`; picks
up to `max_pick_attempts` (3).

### 2.5 Custom interfaces (`custom_interfaces`)

| Interface | Request / goal | Response / result / feedback | Used for |
|---|---|---|---|
| `action/Manipulate` | `operation` (`PURE_MOVE`, `MOVE_PICK`, `MOVE_PLACE`), `target_pose` (PoseStamped), `retract_dist` (m), `strength_percent` | result `success`, `message`; feedback `current_stage`, `progress` | task_manager → manipulator. Pick and place approach and leave along the tool axis by `retract_dist`; the magnet is switched at the target. |
| `srv/SetMagnet` | `strength_percent` (0-100) | `success`, `message` | manipulator / panel → gripper_bridge |
| `srv/LocateTray` | (empty: take a fresh overhead picture) | `success`, `message`, `tray_pose` (base frame) | task_manager → tray_localiser |
| `srv/TaskCommand` | `command`: `start`, `stop`, `abort`, `reset`, `home`, `locate`, `scan_bins`, `observe`, `sort_one`, `pick_return`, `bin:<n>`, `insert:<n>` | `success`, `message` | control panel → task_manager |

JSON over `std_msgs/String` is used for the small, human-readable cell tables
(`/cell/bin_labels`, `/cell/bin_markers`, `/cell/bin_marker_types`).

---

## 3. Technical Components

### 3.1 Computer vision

Two physical cameras do all the sensing:

| Stage | Camera | Method | Output |
|---|---|---|---|
| Table frame | overhead | ArUco markers 7-10 (DICT_4X4_50) at known positions in the robot base frame act as a ruler | pixel → base-frame mapping |
| Tray + rack | overhead | Tray corner markers 0-3, rack markers 4, 5, 14, 15; re-located every 0.5 s | `tray` and `bin_rack` TF frames |
| Parts | wrist | Tray markers give a pixel → tray mapping; parts segmented against the tray floor (local brightness, line removal); contours classified by elongation (screw), hexagonal outline (nut) and see-through centre (washer); a screw's centre, direction and head come from its edges. CLIP (zero-shot, no training) then checks each part's picture and overrides the label when it is confident, without moving any part | `/fastener_detector/pieces` |
| Bins | wrist | 25 mm bin markers (IDs 20-28) solved with `solvePnP`; each marker matched to the nearest bin slot in 3D. One depth scale is fitted per picture so an uncalibrated focal length doesn't matter | bin → marker table |
| Safety | overhead | Background model + skin-colour mask inside the zone bounded by markers 7-10, debounced and latched | `/workspace_guard/stop` |

The lab PC runs ROS in WSL, which cannot open USB webcams, so a small Windows
HTTP server (`src/CameraPerception/tools/webcam_http_server.py`) streams both
cameras and `video_source` republishes them as ROS images. Settings live in
`src/CameraPerception/config/` (`camera_perception.yaml`,
`detector_params.yaml`).

> **TODO:** example pictures: annotated wrist image with classified parts,
> overhead image with tray/rack frames, bin-marker scan image.

### 3.2 Custom end effector

A DC electromagnet in a 3D-printed housing on the UR5e tool flange, with the
wrist camera mounted beside it. Strength is set in software (0-100 % PWM), so
the magnet can grip firmly while moving and release cleanly into the bin; the
strength can be tuned per fastener type (`magnet_strength_<type>` in
`task_manager.launch.py`).

![End effector CAD](docs/images/end_effector_cad.png)

```mermaid
flowchart LR
  PC["Lab PC: gripper_bridge"] -- "USB serial 115200<br/>M65 → OK M65, ? → STATE (1 Hz)" --- UNO["Arduino Uno<br/>gripper_driver.ino<br/>3 s watchdog"]
  UNO -- "D9 PWM" --> MOS["MOSFET driver module"]
  PSU["12 V supply"] --> MOS --> MAG["Electromagnet"]
  D["1N4004 flyback diode"] --- MAG
```

- **Firmware** (`firmware/gripper_driver/gripper_driver.ino`): `M<0-100>` sets
  the strength, `?` reports it. Magnet off at boot and whenever no command
  arrives for 3 s, so a crashed PC can never leave a part clamped.
- **Integration**: the URDF (`src/visualisation/urdf/ur_with_attachment.urdf.xacro`)
  adds the housing, the wrist camera frame and the `magnet_tip` TCP, so MoveIt
  plans for the real tool and checks it for collisions.

> **TODO:** photos of the assembled tool, engineering drawing(s), bill of
> materials, magnet holding force vs strength (`magnet_strength_test`).

### 3.3 System visualisation

RViz (launched with the control panel) shows the robot model with the end
effector, the tray and the parts the camera sees on it, the part currently on
the magnet, the bin rack and the labelled bins (green labels = read from the
bin markers), the TF frames and the safety boxes. The C2 control
panel adds live device status (cameras, robot, end effector, workspace guard),
the task state and counts, camera views, a log, bin marker assignment and a
**Test parts** tab that exercises each subsystem on its own (magnet, locate,
bin scan, home, above tray, bin approach, insert into a bin, pick and put back,
sort one).

![RViz: parts on the tray](docs/images/rviz_fasteners_on_tray.png)
![RViz: part on the magnet](docs/images/rviz_part_on_magnet.png)

> **TODO:** screenshot of the whole RViz window with the control panel.

### 3.4 Closed-loop operation

Feedback is used at four levels:

1. **Every pick is verified.** After a pick the arm returns above the tray and
   the wrist camera counts the parts again; if the part is still there it was
   dropped, so the system re-detects (it may have moved) and picks again.
2. **The tray and rack are tracked.** The overhead camera re-locates them every
   0.5 s; moving the tray or rack between picks is followed automatically.
3. **Bins are found by marker, not by position.** Each Start reads the bin
   markers, so bins can be swapped between runs; a missing marker stops the
   run with a clear error instead of sorting into the wrong bin.
4. **People are detected.** The workspace guard halts the current motion
   immediately; the task manager pauses and re-sends the interrupted goal
   when the area is clear, rather than failing.

---

## 4. Installation and Setup

### 4.1 Software

Tested on Ubuntu 22.04 with ROS 2 Humble (native on the lab PCs, or the
course `4231` Docker container).

```bash
# 1. ROS 2 Humble + MoveIt 2 + UR driver (if not already installed)
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-ur \
                 ros-humble-vision-msgs python3-opencv python3-pyqt5 python3-yaml

# 2. Workspace: this repository is the colcon workspace
git clone https://github.com/UNSW-MTRN4231/group-C2-project.git
cd group-C2-project
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

> **TODO:** confirm the dependency list on a clean machine (`rosdep install
> --from-paths src -y --ignore-src` should cover the ROS packages).

### 4.2 Hardware

| Item | Connection / setup |
|---|---|
| UR5e | Ethernet, robot IP `192.168.0.100` (default); External Control URCap program on the pendant |
| Arduino Uno + magnet | USB (`/dev/ttyACM0`), flash `firmware/gripper_driver/gripper_driver.ino`; 12 V supply to the MOSFET module |
| Overhead camera | USB on the Windows host, streamed on `http://localhost:8081/video` (`scripts/start_detector.sh`) |
| Wrist camera | USB on the Windows host, streamed on `http://localhost:8082/video` |

### 4.3 Markers and calibration

Print at 100 % from `src/CameraPerception/markers/`:

| Markers | Where |
|---|---|
| 7-10 (70 mm) | Table, at measured positions in the robot base frame (`detector_params.yaml`) |
| 0-3 | Tray corners (0 bottom-left, 1 top-left, 2 top-right, 3 bottom-right, seen from above) |
| 4, 5, 14, 15 | Bin rack (placement: `rack_marker_placement.png`) |
| 20-28 (25 mm) | One card per bin, flap hooked over the bottom lip of the slot (`bin_markers_ids_20-28_25mm.pdf`) |

Measure `PICK_Z` (magnet height above the table when picking) on the robot.
Hand-eye calibration of the wrist camera comes from the URDF mount; the bin
scan does not need the camera's intrinsics.

---

## 5. Running the System

### 5.1 One command

```bash
colcon build && source install/setup.bash
# Real robot (lab); it also starts the Windows camera streams (scripts/start_detector.sh):
ros2 launch c2_bringup lab.launch.py robot_ip:=192.168.0.100 gripper_port:=/dev/ttyACM0 pick_z:=0.013
# Washers are picked 8 mm lower than pick_z (thinner than bolts / nuts:
# pick_z_change_washer in task_manager.launch.py). A type's height outright:
#   ... pick_z_washer:=0.008 pick_z_hex_bolt:=0.016 (m; -1 = the default)
# Everything simulated (no robot, cameras or Arduino):
ros2 launch c2_bringup sim.launch.py
```

One launch file (`src/c2_bringup/launch/`) starts every part at once (UR driver
+ MoveIt + manipulator + gripper bridge, cameras, bin marker reader, workspace
guard, visualisation, task manager) with RViz and the control panel. Nothing
waits on anything else; the panel's device table turns green as each part
connects. On the real robot, press **Play** on the pendant when asked. Other
arguments: `workspace_guard:=false`, `overhead_source:=`, `wrist_source:=`,
`detector_gui:=true` (the part detector with its own window instead of the
panel's Detector tab), `detector_source2:=camera:http://localhost:8081/video`
(part detector on a second camera at the same time; also from the Detector
tab), `camera_streams:=false` (streams started by hand)
(`ros2 launch c2_bringup lab.launch.py --show-args`).

### 5.2 Operating

1. **Bins tab**: choose the marker (20-28) for each fastener type (saved
   between runs).
2. **Detector tab**: the part detector starts on the wrist stream by itself
   (it keeps retrying until the camera streams are up); check camera 1 says
   *Running* and counts the parts on the tray (picture: Cameras tab, *Camera 1
   - pieces*). Camera 2 can run at the same time (choose a camera, Start).
   Switches and tuning change live. **Restart cameras** there after a camera
   was unplugged or a picture froze. The streams also recover by themselves:
   a lost camera is reopened every 2 s, and a stream that stopped is started
   again.
3. **Test parts tab** (optional): magnet, locate tray + rack, scan bins, a pick
   and put back.
4. **Run tab → Start**. Expected sequence in the log: `IDLE → LOCATING_TRAY →
   SCANNING_BINS` (`hex_screw -> bin_2 (marker 20)` ...) `→ MOVING_TO_TRAY →
   DETECTING → PICKING → RETURNING → VERIFYING → PLACING`, repeated until
   `DONE`. The sorted counts update per type.
5. **Stop** finishes the current part; **Abort** cancels the current move and switches the magnet off (a held part drops).
   Shut down with Ctrl+C in the launch terminal.

### 5.3 Troubleshooting

| Symptom | Check |
|---|---|
| Robot never turns green | Robot IP / network, External Control program playing on the pendant |
| Arm does not move on the real robot | Workspace guard row: `STOP` (clear the area, Reset) or `Not running`; or switch it off in the panel |
| `Bin scan: no bin found for washer (marker 22)` | Card missing or hidden; Bins tab assignment; Cameras tab → *Wrist – bin markers* |
| `no answer from the manipulator` | Wait for MoveIt to start; copy the logs with `bash scripts/save_logs.sh` (latest `~/.ros/log` run → `logs/`) |
| Tray not found | Overhead stream running (`scripts/start_detector.sh`), markers 0-3 and 7-10 visible |

Automated tests (no hardware): `bash tests/run_all_tests.sh` and
`python3 -m pytest src/CameraPerception/test -q`.

---

## 6. Results and Demonstration

Design goals from Gateway 1 and measured performance:

| Metric | Target | Result |
|---|---|---|
| Classification accuracy (per part) | ≥ 95 % | **TODO** |
| Pick success (first attempt) | ≥ 95 % | **TODO** |
| Correct bin | ≥ 95 % | **TODO** |
| Throughput | ≥ 20 parts/min | **TODO** (s per part) |
| Bin scan after rearranging bins | correct every time | **TODO** (n / n) |
| Recovery from a dropped part | detected and re-picked | **TODO** |
| Workspace guard stop | arm halts, resumes when clear | **TODO** |

> **TODO:** run the trial in `docs/LAB_TRIAL.md` (20 mixed parts × 3 runs,
> bins rearranged between runs), fill the table, add photos/video stills. Be honest about any
> target not met and why (e.g. throughput limited by safe arm speed).

---

## 7. Discussion and Future Work

### Engineering challenges

- **Placing through narrow front slots.** Bins are stacked, so parts go in
  through a 35 mm slot. Each bin has a place frame tilted 10° into the slot,
  and pick/place use straight-line approach and retract along the tool axis.
- **Motion quality.** Default planning produced large wrist rotations and
  elbow flips near the base; the manipulator scores IK solutions with cost
  terms and a height limit, and safety planes are modelled as collision boxes.
- **Cameras on the lab PC.** WSL cannot open USB webcams; a Windows streaming
  server plus a ROS `video_source` node solved this and lets several nodes
  share one camera.
- **Uncalibrated wrist camera.** The bin scan fits one depth scale per image,
  so it works with the camera's focal length unknown (simulated tests with the
  focal length off by up to 80 %).
- **Lost MoveIt replies.** A per-call planning-scene client occasionally hung
  the manipulator at start-up; one long-lived client with retries fixed it.

### Version 2.0

- Fastener **size** classification (M2-M6) and the per-bin **quantity caps**
  from the original requirements.
- Dispersing overlapping parts (a sweep move) instead of skipping them.
- Faster cycles: pre-planned paths between fixed waypoints, and verifying the
  pick from the place approach instead of a separate stop.
- Calibrated wrist camera and depth for 3D part poses.
- A certified safety layer (light curtain / safety-rated scanner) in place of
  the vision guard, which is a demonstration aid only.

### What makes it effective

Markers on everything the robot interacts with (table, tray, rack, bins)
make the cell reconfigurable without re-teaching; every action is checked by
a camera; and the control panel lets each subsystem be tested on its own,
which made lab time far more productive.

---

## 8. Contributors and Roles

> **TODO:** confirm names and roles.

| Member | Primary responsibilities |
|---|---|
| Zack Edelman | End effector (electromagnet, firmware, CAD), visualisation, integration |
| Anthony W | Actuation: MoveIt motion planning, manipulator node |
| Madhav Diwan | Task manager, lab integration and testing, camera streaming |
| Tony (To-To-22) | Computer vision: detector GUI, classifier, workspace guard |

---

## 9. Repository Structure

```
.
├── src/
│   ├── actuation/             manipulator + gripper_bridge, UR driver / MoveIt launch
│   ├── task_manager/          sorting state machine
│   ├── CameraPerception/      fastener_detector: all vision nodes, configs, markers, tests
│   ├── visualisation/         URDF with end effector, scene_visualiser, cell layout
│   ├── bin_rack_description/  rack geometry and bin place poses
│   ├── c2_control_panel/      RViz control panel plugin
│   ├── c2_bringup/            one-command launch: lab.launch.py, sim.launch.py
│   └── custom_interfaces/     Manipulate.action, SetMagnet, LocateTray, TaskCommand
├── firmware/gripper_driver/   Arduino electromagnet firmware
├── scripts/                   lab helpers (camera streams, checks, log copy)
├── tests/                     system and fault tests with simulated hardware
├── tools/                     USB relay for running the gripper from a Mac host
└── docs/                      diagrams and images used in this README
```

---

## 10. References and Acknowledgements

- [ROS 2 Humble](https://docs.ros.org/en/humble/), [MoveIt 2](https://moveit.picknik.ai/humble/),
  [Universal Robots ROS 2 driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)
- [OpenCV](https://opencv.org/) (ArUco, contour analysis), [vision_msgs](https://github.com/ros-perception/vision_msgs),
  Qt 5 / RViz plugin API
- MTRN4231 course material and demonstrators. **TODO:** name demonstrators /
  other groups who helped.
- **TODO:** state use of AI assistance as required by the course.
