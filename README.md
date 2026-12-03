# The Screw Ups: Autonomous Fastener Sorter (MTRN4231 Group C2)
![Logo](docs/images/Logo.png)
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

**Problem:**
Fasteners are everywhere: the global industrial fastener market was about
US$93 billion in 2025 and is forecast to reach about US$137 billion by 2034 [1].
Small manufacturers sort mixed fasteners by hand, a process that is slow,
error-prone and causes injuries.

- **Injuries:** Body-stressing injuries caused about 50,000 serious workers'
  compensation claims in Australia in 2023 [2].
- **Errors:** Manual sorting is estimated to have a 0.7-4 % error rate based
  on the HEART framework [3]; one wrong kit means a customer returning the order.
- **Time:** Staff spend time on unskilled work they were not hired to do.

**Customer:**
A small workshop owner who wants fasteners sorted accurately, safely and as
hands-off as possible.

**Solution:**
An autonomous sorting system that uses a UR5e arm with an electromagnet end
effector. It uses an overhead and wrist camera, a backlit tray and a rack of
bins tagged with ArUco markers. 

It has been designed so that the customer can tips the fasteners onto the tray, press Start and walk away. 
The UR5e arm then:

1. Locates the tray and bin rack with the overhead camera and ArUco markers.
2. Reads the ArUco marker on each bin with the wrist camera.
3. Identifies each part as a bolt, nut or washer.
4. Picks the part closest to the arm, verifies it has left the tray, and
   picks it again if it was dropped.
5. Inserts the part into the correct bin, and repeats
   until the tray is empty.

As a safety feature, if a hand enters the workspace the robot freezes. Once
the workspace is clear, the robot re-locates everything and
continues sorting. The whole process is visualised live in RViz.

### Demonstration video

One full cycle on the real robot (26 s, 1.25x): the lab, RViz, both camera
views and the control panel side by side, recorded in the same run and
synchronised. Click for the MP4.

<a href="docs/videos/one_cycle.mp4"><img src="docs/videos/one_cycle.gif" width="100%" alt="One full cycle: locate, detect, pick, verify, place"></a>

Closed loop in the same run (23 s, 3x), [`docs/videos/closed_loop.mp4`](docs/videos/closed_loop.mp4):
a person reaches in and moves a bin, the workspace guard stops the arm while
it holds a part, then the robot goes home and re-reads every bin marker before
carrying on to the next part.

The whole run (3 min 40 s, real time, with sound):
[`docs/videos/full_run.mp4`](docs/videos/full_run.mp4). Each clip shows the lab
camera, RViz, the wrist camera's part detection, the overhead camera's
workspace guard and the control panel's state and counts, with captions for
each step.

Refer to [Results and Demonstration](#6-results-and-demonstration) for further details, and an unedited full sorting operation video (6 min 47 s, real time, with sound).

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
  WR -. "depth (HTTP /depth, off by default)" .-> GUI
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
  TM -- "/task_manager/state, /sorted, /held,<br/>/tray_count, /events" --> PANEL
  TM -- /task_manager/tray_pieces --> SV
  MAN -- /manipulator/plan_status --> PANEL
  PANEL -- "parameters (Tuning tab)" --> TM
  PANEL -- "place_pullback (Tuning tab)" --> SV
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
| `actuation` | `manipulator` (MoveIt 2 [12] motion planning, `manipulate` action server, collision scene, safety stop) and `gripper_bridge` (ROS ↔ Arduino serial). Launches the UR driver and MoveIt. |
| `fastener_detector` (`src/CameraPerception`) | All vision: part detector (wrist camera; runs headless, controlled from the panel's Detector tab, or with its own window via `detector_gui:=true`), tray + rack localiser (overhead), bin marker reader (wrist), workspace guard (overhead), camera stream sources. |
| `visualisation` | URDF of the UR5e with our end effector (visual and collision meshes, wrist camera and `magnet_tip` frames); `scene_visualiser` (tray, rack, bins, the parts on the tray, the held part and bin labels in RViz; the bin TF frames the arm places into). |
| `bin_rack_description` | Bin rack geometry and the slot/place pose of each of the 9 bins. |
| `c2_control_panel` | RViz panel: start/stop/abort, live counts, device status, and tabs for camera views, per-part tests, bin marker assignment, live tuning (pick heights, magnet, approach distances, bin drop-off depth), the part detector, the workspace guard's view, system health, run stats and motion planning (see 3.3). |
| `c2_bringup` | Launch files that start the whole cell in one command: `lab.launch.py` (real robot) and `sim.launch.py` (everything simulated). |
| `custom_interfaces` | Our action and service definitions (below). |

### 2.3 Node functions

| Node | Function |
|---|---|
| `task_manager` | Runs the state machine (2.4): chooses the part nearest the robot, sends `Manipulate` goals, checks every pick, handles operator commands and retries. Pick height per type (`pick_z` + `pick_z_change_<type>`, washers 8 mm lower by default, or `pick_z_<type>` outright) and magnet strength per type, all changeable live. After a workspace-guard stop it goes home and locates the tray, rack and bins again before carrying on. A part the arm cannot reach is skipped (the list is cleared at every Start), but a pick that was planned and never carried out (pendant program stopped, protective stop) is an `ERROR`, not a skip. Publishes the counts it actually picked from (`/task_manager/tray_count`, `/tray_pieces`, only updated in DETECTING / VERIFYING, so they don't flicker) and one event per step (`/task_manager/events`). |
| `manipulator` | Turns a goal into motion: a fixed home joint configuration, IK solutions ranked and planned with MoveIt (the two best are compared and the lower-cost one is used: cost terms avoid big wrist rotations and elbows below the wrist; hard arm height limit; safety planes and the floor as collision boxes; tray and rack as live collision meshes), straight-line approach and retract for picks and places, switches the magnet, and halts at once on a workspace-guard stop or ABORT (magnet off). Reports every plan on `/manipulator/plan_status`, and when a straight move is blocked, which bodies collide. |
| `gripper_bridge` | `/set_magnet` service → `M<0-100>` serial commands; 1 Hz heartbeat (`?` → `STATE M<n>`, `/gripper/state`); magnet off on exit or Arduino loss. |
| `fastener_detector` | Wrist camera, headless (run from the panel's Detector tab) or with its own window: finds the tray markers, segments and classifies every part (shapes + CLIP with our trained head), optionally checks each washer / nut's thickness against the RealSense depth (≤ 3 mm washer, ≥ 5 mm nut; `depth_source`, off by default) and publishes the parts as `/fastener_detector/pieces` in the tray frame. Can run a second camera at the same time. |
| `tray_localiser` | Overhead camera: tray pose (markers 0-3) and rack pose (markers 4, 5, 14, 15) relative to table markers 7-10; `/locate_tray` service and a live update every 0.5 s. Only square, same-size markers count, so the tray's black border can't be read as marker 0. |
| `bin_tag_detector` | Wrist camera at the bin scan pose: which bin marker (IDs 20-28) is in which rack slot; `/bin_tags/scan`. |
| `workspace_guard` | Overhead camera: skin-coloured, moving, non-background blobs inside the zone of table markers 7-10 (pushed 100 mm out over the front of the bin rack) → `/workspace_guard/stop`. Learns which skin-like colours the wooden bench has and ignores them; relearns them by itself if the light changed. Annotated debug picture for the panel's Guard tab. |
| `scene_visualiser` | RViz markers and TF for tray, rack and bins; keeps the type → marker assignment and turns each bin scan into `/cell/bin_labels`. `place_pullback` (how deep parts go into a bin) can be changed live. |
| `video_source` | Publishes a camera or HTTP stream (Windows webcam server) as an image topic; reopens a lost stream. |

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
    reports STOP. When clear: home (part held),
    locate tray + rack, read the bin markers,
    then continue where it was.
  end note
```

Failed moves are retried (via home) up to `max_goal_retries` times before
`ERROR`; a part that cannot be reached is skipped (skips are forgotten at
every Start), but a move that never happened (pendant program stopped,
protective stop) is an `ERROR`; picks up to `max_pick_attempts` (3).

### 2.5 Custom interfaces (`custom_interfaces`)

| Interface | Request / goal | Response / result / feedback | Used for |
|---|---|---|---|
| `action/Manipulate` | `operation` (`PURE_MOVE`, `MOVE_PICK`, `MOVE_PLACE`), `target_pose` (PoseStamped), `retract_dist` (m), `strength_percent` | result `success`, `message`; feedback `current_stage`, `progress` | task_manager → manipulator. Pick and place approach and leave along the tool axis by `retract_dist`; the magnet is switched at the target. |
| `srv/SetMagnet` | `strength_percent` (0-100) | `success`, `message` | manipulator / panel → gripper_bridge |
| `srv/LocateTray` | (empty: take a fresh overhead picture) | `success`, `message`, `tray_pose` (base frame) | task_manager → tray_localiser |
| `srv/TaskCommand` | `command`: `start`, `stop`, `abort`, `reset`, `reset_counts`, `home`, `locate`, `scan_bins`, `observe`, `sort_one`, `pick_return`, `bin:<n>`, `insert:<n>` | `success`, `message` | control panel → task_manager; the headless part detector takes the same service type (`start`, `stop`, `source:<src>`, `restart`, `cam2:` prefix) |
| `msg/PickupStatus` | `is_fastener_gripped`, `fastener_type` | - | defined for pick feedback (not used by the current nodes) |

JSON over `std_msgs/String` is used for the small, human-readable tables and
status lines (`/cell/bin_labels`, `/cell/bin_markers`, `/cell/bin_marker_types`,
`/task_manager/tray_count`, `/manipulator/plan_status`,
`/fastener_detector/status`, `/fastener_detector/thickness`,
`/workspace_guard/status`).

---

## 3. Technical Components

### 3.1 Computer vision

Two cameras are used.
Overhead Camera: Microsoft LifeCam Studio
Wrist Camera: Intel RealSense D435

| Stage | Camera | Method |
|---|---|---|
| Table frame | Overhead | ArUco markers 7-10 at known positions allowing for pixel to base mapping.|
| Tray + Rack | Overhead | Tray markers 0-3, rack markers 4, 5, 14, 15. These are updated every 0.5 s.|
| Parts | Wrist | Determined whether something was the white surface of the tray or a fastener. Bolt as classified as an elongated bit. A nut was hexagonal. A washer was circular.|
| Type Check | Wrist | Uses CLIP ViT-B/32 trained on 146 labelled parts. Overrides the label when mnore than 60% confident.|
| Bins | Wrist | `solvePnP` used for 25 mm markers (IDs 20-28); markers are matched to the nearest bin slot.|
| Safety | Overhead | Skin tone pixels that are different from the background is masked. |

WSL was used for this project. As it cannot open the cameras, `webcam_http_server.py` streams them from Windows and `video_source` publishes this into ROS.

| Fastener Scan (Wrist) | Overhead Scan | Bin Scan (Wrist) |
|---|---|---|
| ![Fastener scan](docs/images/FastenerScan.png) | ![Overhead scan](docs/images/OverheadScan.png) | ![Bin scan](docs/images/WristBinScan.png) |
| Parts labelled with type and confidence| Displays tray markers and workspace guard zone| Bin tag (20–28) detected |

### 3.2 Custom end effector

A DC electromagnet in a 3D-printed, spring-loaded (foam) holder on the UR5e
tool flange, with the Intel RealSense D435 wrist camera mounted beside it.
Strength is set in software (0-100 % PWM), so the magnet can grip firmly while
moving and release cleanly into the bin.

![End effector on the UR5e flange](docs/images/end_effector_tool.png)

![End effector: magnet assembly](docs/images/end_effector_cad.png)

![End effector: section through the magnet holder](docs/images/end_effector_section.png)

**Mechanical design**

| Part | Purpose |
|---|---|
| Flange plate + camera mount | Bolts to the UR5e tool flange (`tool0`); carries the RealSense about 100 mm to the side of the magnet, looking along the tool axis, 70 mm above the magnet face |
| Housing + side cover | Dovetails onto the flange plate; holds the magnet holder and, in its own pocket on the side, the MOSFET driver board; the side cover closes it |
| Foam spring | A 12 mm foam block between the housing and the top of the magnet holder |
| Magnet holder | Carries the electromagnet and slides in the housing: when the magnet touches a part or the tray it can move up about 8 mm, squashing the foam, instead of the arm pressing the part into the tray. This makes picks tolerant of a few mm error in the pick height. The housing leaves clearance for the holder at full travel |
| Electromagnet | 20 x 15 mm, 12 V DC holding magnet; its face is the tool centre point (`magnet_tip`, 130 mm from the flange) |
| Wiring | The magnet lead leaves the holder on the side opposite the MOSFET board and crosses the open space to it, so it cannot catch on the holder as it moves |

**Electronics and firmware**

```mermaid
flowchart LR
  PC["Lab PC: gripper_bridge"] -- "USB serial 115200<br/>M65 → OK M65, ? → STATE M65 (1 Hz)" --- UNO["Arduino Uno<br/>gripper_driver.ino<br/>3 s watchdog"]
  UNO -- "D9 PWM" --> MOS["MOSFET driver module<br/>(in the housing)"]
  PSU["12 V supply"] --> MOS --> MAG["Electromagnet"]
  D["1N4004 flyback diode"] --- MAG
```

- **Firmware** (`firmware/gripper_driver/gripper_driver.ino`): `M<0-100>` sets
  the strength, `?` reports it. Magnet off at boot and whenever no command
  arrives for 3 s, so a crashed PC can never leave a part clamped.
- **Strength per fastener type**: `magnet_strength` and `magnet_strength_<type>`
  (task manager), changeable live in the panel's Tuning tab. ABORT switches
  the magnet off straight away (task manager, manipulator and panel).
- **Pick height per type**: the magnet stops `pick_z` above the tray (13-15 mm
  measured on the robot); washers 8 mm lower, as they are thinner.

**In ROS** (`src/visualisation/urdf/ur_with_attachment.urdf.xacro`)

- `meshes/tool_attachment.stl` is the **collision** model MoveIt checks:
  flange plate, camera mount and the spring-loaded magnet assembly, in the
  `tool0` frame. It decides how deep a part can go into a bin slot (about
  33 mm past the slot target with the current design).
- `meshes/custom_attachment.stl` is the **visual** model of the magnet
  assembly in RViz, drawn yellow while the magnet is on.
- Frames: `magnet_tip` (TCP, the manipulator uses the same offset,
  `EE_OFFSET_Z = 0.13`) and `wrist_camera_optical` (`-47, -100, 30` mm from
  `tool0`).

> **TODO:** photos of the assembled tool, engineering drawing(s), bill of
> materials, magnet holding force vs strength.

### 3.3 System visualisation

**Main window**

RViz2 visualises the system in real time and provides a control panel interface for control, configuration and troubleshooting. The main window features three elements: system status, workspace overview and camera feeds.

The system status, located in the top-left, provides a high-level overview of key information useful during runtime. This includes hardware connectivity, workspace guard activity, fastener counts, and a green box showing the system state, or a red box if the state is ERROR. The interface also allows the user to start, stop, abort or reset the system.

The workspace overview visualises the real-time geometries of the UR5e robot, end-effector, tray and storage bin rack. It also displays the rear and right safety planes as red translucent planes; these are all reflective of collision objects within the motion planning space. Once the wrist camera has performed its first tray scan, fasteners will be displayed on the tablet, with orange, green and blue cylinders denoting nuts, washers and screws, respectively. The orientation of these cylinders is accurate to the real-life orientation of the fasteners. When the gripper is activated, it lights up yellow with a corresponding magnet-strength percentage annotation and shows a fastener attached if the closed-loop system has verified a fastener pick-up. Additionally, the storage bins are labelled with their fastener type assignments.

The camera feeds display the live annotated wrist and overhead camera views. Annotations include fastener and ArUco marker detections, as well as human arm detections if a workspace incursion is detected by the guard.

![Visualisation main window](docs/images/cp_main.png)

**Additional Tabs**

Additional tabs on the right side of the control panel allow the user to toggle out of the camera feeds and into specific debugging areas.

| Tab | What it is for |
|---|---|
| Test parts | Each functionality can be independently operated: activate magnet, locate fasteners, scan bins, home, go above tray, go to bin approach, insert into a bin, perform one sorting cycle, etc. |
| Bins | Allows allocation of storage bin markers to fastener types. |
| Tuning | General settings such as magnet strength per fastener type and linear retraction distances are exposed to the user, allowing adjustments. |
| Detector | Camera settings such as start/stop, source, switches, tuning and status are exposed to the user. |
| Guard | The workspace guard's picture with its debug overlay, including table colour, skin, arm pixels and blobs. |
| Health | Displays node health status on a node-by-node basis. |
| Stats | Task manager event logging. |
| Planner | Logging for every UR5e move: planning time, IK solutions, candidate costs and any errors. |
| Log | Displays all logs, streamed from `/rosout`. |

<table>
  <tr>
    <td width="33.33%" align="center"><strong>Test Parts</strong></td>
    <td width="33.33%" align="center"><strong>Bins</strong></td>
    <td width="33.33%" align="center"><strong>Tuning</strong></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/cp_test_parts.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_bins.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_tuning.png" width="100%"></td>
  </tr>
  <tr>
    <td align="center"><strong>Detector</strong></td>
    <td align="center"><strong>Guard</strong></td>
    <td align="center"><strong>Health</strong></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/cp_detector.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_guard.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_health.png" width="100%"></td>
  </tr>
  <tr>
    <td align="center"><strong>Stats</strong></td>
    <td align="center"><strong>Planner</strong></td>
    <td align="center"><strong>Log</strong></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/cp_stats.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_planner.png" width="100%"></td>
    <td align="center"><img src="docs/images/cp_log.png" width="100%"></td>
  </tr>
</table>

### 3.4 Closed-loop operation

Feedback is used at five levels:

1. **Every pick is verified.** After a pick the arm returns above the tray and
   the wrist camera counts the parts again; if the part is still there it was
   dropped, so the system re-detects (it may have moved) and picks again.
2. **Labels can be checked with depth** (when switched on). A washer and a
   nut can look alike from above; the RealSense measures their thickness and
   corrects the label.
3. **The tray and rack are tracked.** The overhead camera re-locates them every
   0.5 s; moving the tray or rack between picks is followed automatically.
4. **Bins are found by marker, not by position.** Each Start reads the bin
   markers, so bins can be swapped between runs; a missing marker stops the
   run with a clear error instead of sorting into the wrong bin.
5. **People are detected.** The workspace guard halts the current motion
   immediately. When the area is clear the robot goes home (keeping hold of
   a part), locates the tray and rack and reads the bins again, then carries
   on, rather than failing.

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
| Arduino Uno + magnet | USB; on the lab PC (WSL) `scripts/run_lab.sh` attaches it with `usbipd` (USB id `2341:0043`, shared once with `usbipd bind`) and finds its port; flash `firmware/gripper_driver/gripper_driver.ino`; 12 V supply to the MOSFET module |
| Overhead camera | USB on the Windows host, streamed on `http://localhost:8081/video` (`scripts/start_detector.sh`) |
| Wrist camera (Intel RealSense D435) | USB on the Windows host, streamed on `http://localhost:8082/video` (colour). With depth on (`REALSENSE_PORT=8082`, needs `pip install pyrealsense2` on Windows) it also serves the aligned depth on `/depth` |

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
# Real robot (lab PC, WSL): attaches the magnet Arduino to WSL, finds its port,
# then runs lab.launch.py (extra arguments are passed on). This is how the demo was run:
bash scripts/run_lab.sh                      # (alias c2lab)
# The same by hand; lab.launch.py also starts the Windows camera streams (scripts/start_detector.sh):
ros2 launch c2_bringup lab.launch.py robot_ip:=192.168.0.100 gripper_port:=/dev/ttyACM0 pick_z:=0.015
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

Settings saved from the panel's Tuning tab (`~/.ros/c2_tuning.yaml`) are
loaded after the launch files' own values, so they win, also over
`pick_z:=`; delete the file (or **Forget saved**) to go back to the launch
files. Logs the panel writes for debugging go to `logs/` in the workspace
(`planner.txt`: every arm move and task event).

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
3. **Health tab**: every node running once, streams up.
4. **Test parts tab** (optional): magnet, locate tray + rack, scan bins, a pick
   and put back. **Tuning tab**: adjust pick heights / magnet / bin depth
   live and **Save**.
5. **Start**. Expected sequence in the log: `IDLE → LOCATING_TRAY →
   SCANNING_BINS` (`bolt (hex_screw) -> bin_2 (marker 20)` ...) `→ MOVING_TO_TRAY →
   DETECTING → PICKING → RETURNING → VERIFYING → PLACING`, repeated until
   `DONE`. The sorted counts update per type.
6. **Stop** finishes the current part; **Abort** cancels the current move and switches the magnet off (a held part drops).
   Shut down with Ctrl+C in the launch terminal.

### 5.3 Troubleshooting

| Symptom | Check |
|---|---|
| Robot never turns green | Robot IP / network, External Control program playing on the pendant |
| Arm does not move on the real robot | Workspace guard row: `STOP` (clear the area, Reset) or `Not running`; or switch it off in the panel |
| `Bin scan: no bin found for washer (marker 22)` | Card missing or hidden; Bins tab assignment; Cameras tab → *Wrist – bin markers* |
| `no answer from the manipulator` | Wait for MoveIt to start; copy the logs with `bash scripts/save_logs.sh` (latest `~/.ros/log` run → `logs/`) |
| Tray not found | Overhead stream running (`scripts/start_detector.sh`), markers 0-3 and 7-10 visible |
| Workspace guard says STOP with nobody there | Guard tab: red over the bench = table colours stale (new light); clear the area and **Learn background now** (it also relearns them by itself after 5 s) |
| A move fails (`Cartesian path incomplete`, `execution failed`) | Planner tab / `logs/planner.txt`: which move, and which bodies collide |
| Washers / nuts get no thickness | Depth is off by default (`depth_source ""`). With it on: stream started with `REALSENSE_PORT=8082`; `/fastener_detector/thickness` says why |
| Pendant program drops with a `reverse_socket` timeout | `keep_alive_count` (default 5 = 100 ms the program waits for a command), passed to the UR driver by the robot description; raise it if the PC is slow to answer |
| `ERROR` after a pick with the arm not moving | The pendant program stopped or a protective stop: clear it on the pendant, press Play, Reset, Start (the part is not skipped) |
| `The Arduino could not be attached` (`run_lab.sh`) | Plugged in? Shared once from an admin PowerShell: `usbipd bind --hardware-id 2341:0043`. To flash it from Windows, detach it first. Bench test of the magnet alone: `bash scripts/start_magnet.sh bridge` |
| Tray pose jumps, arm stops | Overhead camera's view of markers 0-3: they must be visible and flat; look-alikes are already ignored |
| Something not running | Health tab: missing nodes and where they are started; nodes running twice |

Automated tests (no hardware): `bash tests/run_all_tests.sh` and
`python3 -m pytest src/CameraPerception/test -q`.

---

## 6. Results and Demonstration

The design goals spanning speed, accuracy, robustness and repeatability were defined in Gateway 1. With the repository version dated 27 November, 5 full tests were conducted to assess performance against the goals. Each test involved a full sorting operation with 11 fasteners placed randomly on the backlit tray for a total of 55 fasteners sorted. The following fasteners were used, spanning a range of sizes, colours and shapes to demonstrate classification robustness.

+ M8x40 zinc-coated Phillips head screw, QTY 2
+ M6x50 black oxide-coated socket head screw, QTY 1
+ M8 zinc-coated hex nut, QTY 3
+ M10 brass-plated hex nut, QTY 2
+ M10 brass-plated washer, QTY 1
+ M7 stainless steel nyloc hex nut, QTY 1
+ M6 uncoated washer, QTY 1

The design goals, metrics and results are shown below.

<table width="100%">
  <colgroup>
    <col width="15%">
    <col width="30%">
    <col width="20%">
    <col width="15%">
    <col width="20%">
  </colgroup>
  <thead>
    <tr>
      <th align="center">Category</th>
      <th align="center">Metric</th>
      <th align="center">Design Goal</th>
      <th align="center">Result</th>
      <th align="center">Sample Size</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td align="center"><strong>Speed</strong></td>
      <td align="center">Sorting throughput</td>
      <td align="center">≥ 5 parts/min</td>
      <td align="center">1.5 parts/min</td>
      <td align="center">55 fasteners</td>
    </tr>
    <tr>
      <td align="center" rowspan="4"><strong>Accuracy</strong></td>
      <td align="center">Classification success</td>
      <td align="center">≥ 95%</td>
      <td align="center">100%</td>
      <td align="center">55 fasteners</td>
    </tr>
    <tr>
      <td align="center">First-attempt pick-up success</td>
      <td align="center">≥ 95%</td>
      <td align="center">95.56%</td>
      <td align="center">55 fasteners</td>
    </tr>
    <tr>
      <td align="center">First-attempt place-down success</td>
      <td align="center">≥ 95%</td>
      <td align="center">100%</td>
      <td align="center">55 fasteners</td>
    </tr>
    <tr>
      <td align="center">Workspace guard arm detection</td>
      <td align="center">≥ 95%</td>
      <td align="center">100%</td>
      <td align="center">20 trials, 4 people</td>
    </tr>
    <tr>
      <td align="center" rowspan="2"><strong>Robustness</strong></td>
      <td align="center">Recovery from failed pick-up</td>
      <td align="center">≥ 95%</td>
      <td align="center">100%</td>
      <td align="center">55 fasteners</td>
    </tr>
    <tr>
      <td align="center">Recovery from bin swap</td>
      <td align="center">≥ 95%</td>
      <td align="center">60%</td>
      <td align="center">5 trials</td>
    </tr>
    <tr>
      <td align="center"><strong>Repeatability</strong></td>
      <td align="center">All design goals met for 50+ fasteners sorted</td>
      <td align="center">See above</td>
      <td align="center">No</td>
      <td align="center">See above</td>
    </tr>
  </tbody>
</table>

From testing, the system excels in the accuracy category, meeting all associated design goals across the classification, pick-up, place-down and safety functionalities. However, the system is 3.33 times slower than the target sorting throughput. Its recovery from a human reaching into the workspace and swapping two bins is another key area for improvement, with poor performance due to its susceptibility to erroring when met with edge cases such as an arm obstructed by the UR5e or multiple workspace incursions in quick succession. These issues will guide [future development](#72-future-versions-of-the-autonomous-sorting-system).

Ultimately, the central sorting functionality of the system is robust and adaptable. The test results show perfect operation of fastener classification and a near-perfect first-try fastener pick-up rate. If the gripper fails to pick up a fastener on the first go, it simply rescans the tray, adapts, and retries the pick-up with a 100% tested success rate. A 100% place-down success rate was also observed. This is an excellent result, given the precision required for insertion into the tightly clustered, angled bin openings, and the adaptability needed to orient the long axes of screws parallel to bin lips so as to avoid collision. Innovation and adaptability are evident in the system's ability to recover if the user swaps two bins during operation, showcasing the solution's applicability in real-world workspaces.

[Watch the demonstration videos](#demonstration-video) for instances of each of the stated functionalities. These videos were edited to include accompanying visualisation.

[Watch an unedited video](https://unsw-my.sharepoint.com/:v:/g/personal/z5482093_ad_unsw_edu_au/IQCb8E49n3pER5ca3am4v9hiAX8LwjhW8JwW8rnrKEAP7PA?e=1GwyXk) of a full sorting operation for 11 fasteners, taken during the testing process. This video also includes bin swapping and autonomous recovery from 2:09 to 3:15.

---

## 7. Discussion and Future Work

### 7.1 Engineering challenges
| Challenge | Why it was a challenge? |Our solution|
|---|---|---|
| Accurate fastener placement | The bins are stacked on top of one another. Fasteners go through a 35mm slot that is tilted 10° against the horizontal. | A straight-line approach and retraction cycle along the tool axis is used at the pick-up or place-down pose. |
| Unpredictable arm motion | Default planning resulted in the arm doing large wrist rotations and elbow flips, often tangling the cables on the arm. | Cost functions and hard constraints were applied to the final pose IK and trajectory planning stages, optimising for efficient movement. |
| Camera access in WSL | WSL cannot open USB cameras. | Added a Windows streaming server and a ROS `video_source` node, allowing several nodes to share a camera. |
| Uncalibrated wrist camera| The wrong focal length misplaces the bin markers | Pick the tag that fits best on the bins and adjust the rest relative to that. Simulated testing was done with the focal length off by up to 80%. |
| Confusion between nuts and washers| The light emitted from the tray softens the nut's edges making it look rounded, similar to a washer.|A classifier trained on CLIP features of parts that were checked and verified by hand.|
| False ArUco marker detection| The tray's black border would be seen as marker 0. This caused the system to be confused about the location of the tray, which stopped the arm. |A specification was added that the markers were always square.|
|Lost MoveIt replies| When a new client is created and sends a request, in ROS2 the client may not always receive it within the expected time. Meaning that when MoveIt replied before it knew there was a new client, the reply was lost. |Instead of creating new clients, it is made once and is reused. If there is no response within 3s, the code sends it again.|

### 7.2 Future versions of the autonomous sorting system

- **Fewer markers:** The table, tray, rack and every bin carry an ArUco
  marker. Although this is common, smaller manufacturing facilities may not want that aesthetic.
  Having more markers also made getting cables away from them more difficult. In future versions, 
  the table markers will be replaced by a one-off calibration set
  of the workspace. Using ArUco markers for the bins will also be iterated on by having our 
  system run text detection. Allowing customers to use printed labels that people can read.
- **Increasing sorting speed:** The arm speed is capped, meaning that each cycle is slow. The next version will pick up several parts of the same type per cycle.
- **Fastener sizing:** To be more useful in a workspace environment, newer versions will verify the different sizes of the fasteners and deposit them in the appropriate bins. This would mean removing the necessity for the illuminated tray to use the depth camera to identify the fastener's thickness.
- **Connected fasteners:** As of now, fasteners that are too close together are skipped as the camera perception struggles to identify them. An extension would be training the CLIP system more and manually drawing the mask around each fastener when next to each other.
- **Smoothing out logic:** Some sections of logic are unintuitive. Some flaws were only identified by rigorous in-lab testing. Once this is worked on in later versions, there will be a noticeable increase in speed and effectiveness of the UR5e.
- **Improving bin swap recovery robustness:** Edge cases such as multiple workspace incursions in quick succession tend to cause the system to crash and fail to recover from a bin swap. Future iterations will prioritise addressing this, both in the task manager node and as a multi-node integration approach.
- **Light Curtains:** The current safety system identifies a hand/arm based on the skin tone. This is flawed, as if customers wear long-sleeved clothing or have any other part of their body enter the space, the system will not recognise it. A light curtain will identify all foreign objects entering the area around the arm, making it more secure and safe.

### 7.3 What makes it effective

The first reason as to why this solution is effective is that it mimics how fastener bins are typically organised in workshops. This means that the robot arm can slip into the workshop without much reorganisation. The closed loop allows for the robot to adapt and interact with changes to its environment. To do so, our product is designed to require no human interaction once it has been activated. This can be seen in how it checks that a piece has actually been picked. It can also be seen in the double layer of fastener detection to ensure that there are no mistakes that require human intervention.

---

## 8. Contributors and Roles

| Member | Primary responsibilities | Also |
|---|---|---|
| **Zack Edelman** | Custom end effector (CAD, spring-loaded magnet holder, electromagnet driver and firmware); C2 control panel (all tabs, device status, live tuning); system integration (MVP and branch merges) | Workspace guard method, pick heights per type, one-command start (`c2_bringup` launch files), demo videos |
| **Anthony Wang** | Actuation: ROS 2 workspace set-up, `manipulator` node (MoveIt 2 planning with cost functions, posture constraints, safety planes, linear approach/retract), first `gripper_bridge` | Visualisation package: `scene_visualiser`, end effector in the URDF, live tray and rack as RViz models and collision objects |
| **Madhav Diwan** | Task manager: the sorting state machine (closest part first, skips, verify, rescan after a guard stop); lab integration and testing on the real robot | Camera streaming from Windows, tray localiser updates, `run_lab.sh` (built on the one-command start), `commands.md` |
| **Tony Pham** | Computer vision: fastener detector (segmentation, shape classifier, CLIP labelling, trained CLIP type classifier, part sizes) and its settings | Workspace guard set-up and logging, camera and marker configuration |

All four members wrote this README. Tony, Madhav and Anthony gave the final presentation.

---

## 9. Repository Structure

The repository is the colcon workspace: clone it, `colcon build`, and every
package under `src/` is built.

```
.
├── src/                       ROS 2 packages (built with colcon)
│   ├── CameraPerception/      package fastener_detector: every vision node (part detector,
│   │                          tray_localiser, bin_tag_detector, workspace_guard, video_source),
│   │                          config/ (camera_perception.yaml, detector_params.yaml, trained
│   │                          CLIP head), markers/ (printable ArUco PDFs), test/ (pytest),
│   │                          tools/ (Windows webcam server, CLIP head training, guard replay)
│   ├── task_manager/          sorting state machine node and its launch file
│   ├── actuation/             manipulator + gripper_bridge nodes; UR driver and MoveIt launch
│   ├── visualisation/         URDF + meshes (UR5e with our end effector, tray, rack, bins),
│   │                          SRDF, scene_visualiser node, cell_layout.yaml (where everything sits)
│   ├── bin_rack_description/  bin rack geometry and the place pose of each of the 9 bins
│   ├── c2_control_panel/      RViz panel plugin: control_panel.cpp (main panel and tabs),
│   │                          extra_tabs.cpp (Tuning, Health, Stats, Planner)
│   ├── c2_bringup/            one-command launch: lab.launch.py (robot), sim.launch.py (simulated)
│   └── custom_interfaces/     Manipulate.action, SetMagnet, LocateTray, TaskCommand, PickupStatus
├── firmware/gripper_driver/   Arduino Uno electromagnet firmware (PWM, watchdog)
├── scripts/                   lab helpers: run_lab.sh (whole cell on the robot), start_magnet.sh,
│                              start_detector.sh (camera streams), lab_checks.sh, save_logs.sh
├── tests/                     system and fault tests with simulated hardware (run_all_tests.sh)
├── tools/                     gripper_usb_relay.py: run the gripper from a Mac host
├── docker/                    the course 4231 container: Dockerfile, compose file, launchers
├── docs/                      diagrams/, images/ (README figures), videos/ (demo clips),
│                              presentation/ (final slides), LAB_TRIAL.md, integration notes
├── logs/                      written while running: planner.txt (every arm move and task event)
├── commands.md                command cheat sheet for the lab and simulation
└── README.md
```

---

## 10. References and Acknowledgements

[1] Fortune Business Insights 2026, *Industrial Fasteners Market Size,
Share, Growth and Global Industry Analysis By Type & Application, Regional
Insights and Forecast to 2026-2034*, via Giiresearch.com, viewed 30 November
2026, <https://www.giiresearch.com/report/fbs2028214-industrial-fasteners-market-size-share-growth.html>.

[2] Safe Work Australia 2025, *Behind the numbers: What's causing harm at
work*, viewed 30 November 2026,
<https://www.safeworkaustralia.gov.au/media-centre/evidence-matters/2025/behind-numbers-whats-causing-harm-work>.

[3] Kazmi, D, Qasim, S, Harahap, ISH & Baharom, S 2017, 'A probabilistic
study for the analysis of the risks of slope failure by applying HEART
technique', *Geotechnical and Geological Engineering*, vol. 35, no. 6,
pp. 2991-3003.

[4] Radford, A, Kim, JW, Hallacy, C, Ramesh, A, Goh, G, Agarwal, S, Sastry, G,
Askell, A, Mishkin, P, Clark, J, Krueger, G & Sutskever, I 2021, 'Learning
transferable visual models from natural language supervision', *Proceedings
of the 38th International Conference on Machine Learning (ICML)*, PMLR
vol. 139, pp. 8748-8763. Model used: `openai/clip-vit-base-patch32`,
<https://huggingface.co/openai/clip-vit-base-patch32>.

[5] Wolf, T et al. 2020, 'Transformers: State-of-the-art natural language
processing', *Proceedings of the 2020 Conference on Empirical Methods in
Natural Language Processing: System Demonstrations*, pp. 38-45 (Hugging Face
Transformers, used to run CLIP).

[6] Paszke, A et al. 2019, 'PyTorch: An imperative style, high-performance
deep learning library', *Advances in Neural Information Processing Systems
32*, pp. 8024-8035.

[7] Garrido-Jurado, S, Muñoz-Salinas, R, Madrid-Cuevas, FJ & Marín-Jiménez, MJ
2014, 'Automatic generation and detection of highly reliable fiducial markers
under occlusion', *Pattern Recognition*, vol. 47, no. 6, pp. 2280-2292
(ArUco markers).

[8] Bradski, G 2000, 'The OpenCV Library', *Dr. Dobb's Journal of Software
Tools* (ArUco detection, `solvePnP`, contour analysis, perspective warps),
<https://opencv.org/>.

[9] Kabsch, W 1976, 'A solution for the best rotation to relate two sets of
vectors', *Acta Crystallographica Section A*, vol. 32, no. 5, pp. 922-923
(2D rigid fit of the tray and rack markers).

[10] Chai, D & Ngan, KN 1999, 'Face segmentation using skin-color map in
videophone applications', *IEEE Transactions on Circuits and Systems for
Video Technology*, vol. 9, no. 4, pp. 551-564 (skin colour in YCrCb, used by
the workspace guard).

[11] Macenski, S, Foote, T, Gerkey, B, Lalancette, C & Woodall, W 2022,
'Robot Operating System 2: Design, architecture, and uses in the wild',
*Science Robotics*, vol. 7, no. 66, eabm6074. ROS 2 Humble:
<https://docs.ros.org/en/humble/>.

[12] Coleman, D, Sucan, IA, Chitta, S & Correll, N 2014, 'Reducing the
barrier to entry of complex robotic software: a MoveIt! case study',
*Journal of Software Engineering for Robotics*, vol. 5, no. 1, pp. 3-16.
MoveIt 2: <https://moveit.picknik.ai/humble/>.

[13] Universal Robots, *Universal Robots ROS 2 Driver*,
<https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver>.

[14] Intel, *Intel RealSense SDK 2.0 (librealsense, pyrealsense2)*,
<https://github.com/IntelRealSense/librealsense>.

[15] Other software: [vision_msgs](https://github.com/ros-perception/vision_msgs),
Qt 5 and the RViz plugin API, [usbipd-win](https://github.com/dorssel/usbipd-win)
(USB Arduino into WSL), the [Arduino](https://www.arduino.cc/) toolchain.

**Acknowledgements**

- Our lab demonstrator, **Jade Gavin**, for feedback at both gateways and
  help in the lab.
- MTRN4231 course staff and course material.
- The final presentation (Week 12): [`docs/presentation/Screwups.pptx`](docs/presentation/Screwups.pptx).

**Use of AI assistance**

We used Anthropic's Claude (Claude Code and the Claude app) as a coding and
writing assistant throughout the project. It was used to:

- write and refactor code (commits made directly by the assistant are
  authored `Claude <noreply@anthropic.com>` in the git history);
- debug problems from logs and error messages found in the lab;
- draft documentation: this README, `commands.md` and diagrams;
- edit the demonstration videos (synchronising the lab footage with the
  screen recording and adding captions) and render the end effector figures
  from our CAD.

The team set the requirements and design, made the engineering decisions,
built and wired the hardware, and tested every change on the real robot
before relying on it. All AI-generated code and text was reviewed by the team,
and we take responsibility for the final content.
