# The Screw Ups: Autonomous Fastener Sorter (MTRN4231 Group C2)
![Logo](docs/images/Logo.png)
## 1. Table of Contents

2. [Project Overview](#2-project-overview)
3. [System Architecture](#3-system-architecture)
4. [Technical Components](#4-technical-components)
5. [Installation and Setup](#5-installation-and-setup)
6. [Running the System](#6-running-the-system)
7. [Results and Demonstration](#7-results-and-demonstration)
8. [Discussion and Future Work](#8-discussion-and-future-work)
9. [Contributors and Roles](#9-contributors-and-roles)
10. [Repository Structure](#10-repository-structure)
11. [References and Acknowledgements](#11-references-and-acknowledgements)

---
## 2. Project Overview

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

Refer to [Results and Demonstration](#7-results-and-demonstration) for further details, and an unedited full sorting operation video (6 min 47 s, real time, with sound).

---

## 3. System Architecture

### 3.1 ROS 2 nodes, topics, services and actions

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

  OVS[overhead_video_source]:::cam
  WVS[wrist_video_source]:::cam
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
  RVIZ[RViz]:::vis

  %% cameras: HTTP streams from the Windows camera servers
  OVH -- "HTTP :8081" --> OVS
  WR -- "HTTP :8082" --> WVS
  WR -- "HTTP :8082" --> GUI
  OVS -- /overhead_camera/image_raw --> TL
  OVS -- /overhead_camera/image_raw --> WG
  WVS -- /wrist/color/image_raw --> BT

  %% perception <-> task manager
  GUI -- "/fastener_detector/pieces<br/>(Detection3DArray)" --> TM
  TL -- "/tray_localiser/tray_pose<br/>(live, every 0.5 s)" --> TM
  TM -. "/locate_tray<br/>(LocateTray)" .-> TL
  TM -. "/bin_tags/scan<br/>(Trigger)" .-> BT
  WG -- "/workspace_guard/stop<br/>(Bool, 10 Hz)" --> TM
  WG -- /workspace_guard/stop --> MAN

  %% scene: rack, bins, tray
  TL -- /bin_rack_pose --> SV
  BT -- /cell/bin_markers --> SV
  SV -- "/cell/bin_labels,<br/>/cell/bin_marker_types" --> TM
  TM -- "/tray_pose,<br/>/task_manager/tray_pieces, /held" --> SV
  TM -- "/tray_pose (collision object)" --> MAN
  SV -- "/storage_bin_rack_pose<br/>(collision object)" --> MAN
  SV -- "/scene_visualiser/markers, TF" --> RVIZ

  %% arm and magnet
  TM == "manipulate<br/>(Manipulate)" ==> MAN
  MAN -- /workspace_guard/active --> TM
  MAN -. "/set_magnet<br/>(SetMagnet)" .-> GB
  TM -. "/set_magnet<br/>(on Abort)" .-> GB
  GB -- "USB serial" --> ARD
  MAN == "move_action,<br/>execute_trajectory" ==> MG
  MAN -. /apply_planning_scene .-> MG
  MG == follow_joint_trajectory ==> DRV
  DRV -- Ethernet --> UR

  %% operator
  PANEL -. "/task_manager/command<br/>(TaskCommand)" .-> TM
  PANEL -. "/fastener_detector/command<br/>(TaskCommand)" .-> GUI
  PANEL -. /set_magnet .-> GB
  PANEL -. "set_parameters<br/>(Tuning tab)" .-> TM
  PANEL -. "set_parameters<br/>(place_pullback)" .-> SV
  PANEL -- /cell/set_bin_markers --> SV
  PANEL -- /workspace_guard/enable --> MAN
  TM -- "/task_manager/state, /sorted,<br/>/tray_count, /events" --> PANEL
  MAN -- "/manipulator/plan_status,<br/>/workspace_guard/active" --> PANEL
```

**How to read it:** a solid arrow is a **topic** (publisher → subscriber), a
dotted arrow is a **service** (caller → server) and a thick arrow is an
**action** (client → server). Arrows to and from the grey hardware boxes are
HTTP streams, USB serial or Ethernet, not ROS. Status and debug topics
(`/rosout`, `/joint_states`, `/gripper/state`, each node's `status` topic and
annotated images) are left out. TF frames are not drawn: `tray_localiser`
broadcasts `tray_markers` (the frame the parts are reported in),
`task_manager` broadcasts `tray`, and `scene_visualiser` broadcasts
`bin_rack`, `bin_N` and `bin_N_place` (where the arm drops a part into bin N).

### 3.2 Packages

```mermaid
flowchart LR
  classDef cam fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef ctl fill:#fff3e0,stroke:#ef6c00,color:#000
  classDef act fill:#e8f5e9,stroke:#2e7d32,color:#000
  classDef vis fill:#f3e5f5,stroke:#6a1b9a,color:#000

  subgraph perception["fastener_detector (src/CameraPerception)"]
    gui[part detector]:::cam
    tl[tray_localiser]:::cam
    bt[bin_tag_detector]:::cam
    wg[workspace_guard]:::cam
  end
  subgraph control["task_manager"]
    tm[task_manager]:::ctl
  end
  subgraph ui["c2_control_panel"]
    panel[RViz panel]:::ctl
  end
  subgraph actuation["actuation (+ UR driver, MoveIt)"]
    man[manipulator]:::act
    gb[gripper_bridge]:::act
  end
  subgraph viz["visualisation + bin_rack_description"]
    sv[scene_visualiser]:::vis
    urdf["URDF: UR5e + end effector,<br/>rack, bins"]:::vis
  end

  gui -- /fastener_detector/pieces --> tm
  tl -- /tray_localiser/tray_pose --> tm
  tm -. /locate_tray .-> tl
  tm -. /bin_tags/scan .-> bt
  wg -- /workspace_guard/stop --> tm
  wg -- /workspace_guard/stop --> man
  tl -- /bin_rack_pose --> sv
  bt -- /cell/bin_markers --> sv
  sv -- /cell/bin_labels --> tm
  tm -- "/tray_pose,<br/>/task_manager/tray_pieces" --> sv
  tm -- /tray_pose --> man
  sv -- /storage_bin_rack_pose --> man
  tm == manipulate ==> man
  man -. /set_magnet .-> gb
  panel -. /task_manager/command .-> tm
  tm -- "/task_manager/state,<br/>counts" --> panel
  panel -- /cell/set_bin_markers --> sv
```

Each box is a package with its nodes, joined by the main sorting flow (3.1
has every connection), drawn with the same arrows as 3.1: solid = topic,
dotted = service, thick = action. Not drawn: `c2_bringup`, whose launch files
start every node shown, and `custom_interfaces`, which has no nodes but holds
the action and service types (3.5) that these packages use.

| Package | Contents |
|---|---|
| `task_manager` | The sorting state machine; the only node that decides what happens next. |
| `actuation` | `manipulator` (MoveIt 2 [12] motion planning, `manipulate` action server, collision scene, safety stop) and `gripper_bridge` (ROS ↔ Arduino serial). Launches the UR driver and MoveIt. |
| `fastener_detector` (`src/CameraPerception`) | All vision: part detector (wrist camera; runs headless, controlled from the panel's Detector tab, or with its own window via `detector_gui:=true`), tray + rack localiser (overhead), bin marker reader (wrist), workspace guard (overhead), camera stream sources. |
| `visualisation` | URDF of the UR5e with our end effector (visual and collision meshes, wrist camera and `magnet_tip` frames); `scene_visualiser` (tray, rack, bins, the parts on the tray, the held part and bin labels in RViz; the bin TF frames the arm places into). |
| `bin_rack_description` | Bin rack geometry and the slot/place pose of each of the 9 bins. |
| `c2_control_panel` | RViz panel: start/stop/abort, live counts, device status, and tabs for camera views, per-part tests, bin marker assignment, live tuning (pick heights, magnet, approach distances, bin drop-off depth), the part detector, the workspace guard's view, system health, run stats and motion planning (see 4.3). |
| `c2_bringup` | Launch files that start the whole cell in one command: `lab.launch.py` (real robot) and `sim.launch.py` (everything simulated). |
| `custom_interfaces` | Our action and service definitions (below). |

### 3.3 Node functions

Interfaces: the topics each node publishes and subscribes to, the services it
provides (**Service**) or calls (**Calls**), and its actions. Each node's
`status` topic and annotated debug images are left out, as in 3.1.

| Node | What it does | Interfaces |
|---|---|---|
| `task_manager` | The "brain". Runs the sorting state machine (3.4): chooses the next part (the one nearest the robot), tells the manipulator where to move, checks every pick with the wrist camera, and pauses or resumes for the workspace guard and the panel's buttons. | **Action client:** `manipulate` (Manipulate)<br>**Calls:** `/locate_tray` (LocateTray), `/bin_tags/scan` (Trigger), `/set_magnet` (SetMagnet, on Abort)<br>**Service:** `/task_manager/command` (TaskCommand)<br>**Subscribes:** `/fastener_detector/pieces`, `/tray_localiser/tray_pose`, `/workspace_guard/stop`, `/workspace_guard/active`, `/cell/bin_labels`, `/cell/bin_marker_types`<br>**Publishes:** `/tray_pose`, `/task_manager/{state, sorted, tray_count, events, tray_pieces, held}`, TF `tray` |
| `manipulator` | Moves the arm. Plans each move with MoveIt around the tray, bin rack, table and safety planes, moves straight down and up to pick and place, switches the magnet, and stops at once on a guard stop or Abort. | **Action server:** `manipulate` (Manipulate)<br>**Action client (MoveIt):** `move_action`, `execute_trajectory`<br>**Calls:** `/set_magnet` (SetMagnet), `/apply_planning_scene`, `/check_state_validity`<br>**Subscribes:** `/tray_pose`, `/storage_bin_rack_pose`, `/workspace_guard/stop`, `/workspace_guard/enable`, `/gripper/state`<br>**Publishes:** `/workspace_guard/active`, `/manipulator/plan_status`, `/magnet_strength` |
| `gripper_bridge` | Connects ROS to the Arduino over USB: switches the magnet when asked and reports the strength the Arduino confirms. Turns the magnet off when the node shuts down. | **Service:** `/set_magnet` (SetMagnet)<br>**Publishes:** `/gripper/state`<br>USB serial to the Arduino |
| `fastener_detector` | Finds every part on the tray in the wrist camera image, works out its type (shape rules plus our trained CLIP classifier) and publishes where each one is, in the tray frame. | **Input:** wrist camera stream (HTTP :8082, not a ROS topic)<br>**Publishes:** `/fastener_detector/pieces` (Detection3DArray)<br>**Service:** `/fastener_detector/command` (TaskCommand, from the panel's Detector tab) |
| `tray_localiser` | Finds the tray and the bin rack on the table from their ArUco markers in the overhead camera, and keeps their positions updated every 0.5 s. | **Subscribes:** `/overhead_camera/image_raw`<br>**Service:** `/locate_tray` (LocateTray)<br>**Publishes:** `/tray_localiser/tray_pose`, `/bin_rack_pose`, TF `tray_markers` |
| `bin_tag_detector` | Reads the marker on each bin with the wrist camera, so each part type goes to the bin carrying its marker. | **Subscribes:** `/wrist/color/image_raw`<br>**Service:** `/bin_tags/scan` (Trigger)<br>**Publishes:** `/cell/bin_markers` |
| `workspace_guard` | Watches the work area with the overhead camera and tells the robot to stop when a person's hand or arm reaches in. | **Subscribes:** `/overhead_camera/image_raw`<br>**Publishes:** `/workspace_guard/stop` (Bool, 10 Hz)<br>**Service:** `/workspace_guard/reset`, `/workspace_guard/reset_learn_now` (Trigger) |
| `scene_visualiser` | Draws the tray, rack, bins and parts in RViz, keeps their positions up to date and matches each part type to its bin. | **Subscribes:** `/tray_pose`, `/bin_rack_pose`, `/task_manager/tray_pieces`, `/task_manager/held`, `/cell/bin_markers`, `/cell/set_bin_markers`, `/magnet_strength`<br>**Publishes:** `/storage_bin_rack_pose`, `/cell/bin_labels`, `/cell/bin_marker_types`, `/scene_visualiser/markers`, TF `bin_rack`, `bin_N`, `bin_N_place`<br>**Parameter:** `place_pullback` (changed live from the panel) |
| `video_source` | Turns a camera stream from Windows into a ROS image topic and reconnects if the stream drops. Runs twice, as `overhead_video_source` and `wrist_video_source`. | **Input:** HTTP stream (:8081 overhead, :8082 wrist)<br>**Publishes:** `/overhead_camera/image_raw` or `/wrist/color/image_raw`<br>**Service:** `~/reopen` (Trigger) |

### 3.4 State machine (closed-loop behaviour)

```mermaid
stateDiagram-v2
  [*] --> READY
  READY --> IDLE: Start
  DONE --> IDLE: Start
  ERROR --> IDLE: Start
  IDLE --> LOCATING_TRAY: at home
  LOCATING_TRAY --> SCANNING_BINS: tray + rack found (after Start or a guard stop)
  LOCATING_TRAY --> MOVING_TO_TRAY: tray found, bins not re-read (scan_bins false)
  LOCATING_TRAY --> ERROR: tray not found within locate_timeout
  SCANNING_BINS --> MOVING_TO_TRAY: every type's marker found
  SCANNING_BINS --> PLACING: holding a part (after a guard stop)
  SCANNING_BINS --> ERROR: marker missing or scan pose unreachable
  MOVING_TO_TRAY --> DETECTING
  DETECTING --> PICKING: part chosen (closest to the robot)
  DETECTING --> DONE: tray empty
  PICKING --> RETURNING: picked
  PICKING --> MOVING_TO_TRAY: part unreachable, skip it
  PICKING --> ERROR: planned move never ran
  RETURNING --> VERIFYING
  VERIFYING --> PLACING: part left the tray
  VERIFYING --> DETECTING: dropped, re-detect and re-pick
  VERIFYING --> ERROR: max_pick_attempts (5) failed picks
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
    then carry on (placing the held part first).
  end note
  note left of READY
    ABORT from any state: cancel the move,
    magnet off, then READY.
  end note
```

The closed loop is DETECTING → PICKING → RETURNING → VERIFYING: every pick
is checked with the wrist camera before the part is placed, and a dropped
part sends the arm back to DETECTING to choose again. Failed moves are
retried (via home) up to `max_goal_retries` times before `ERROR`; a part
that cannot be reached is skipped (skips are forgotten at every Start), but
a move that never happened (pendant program stopped, protective stop) is an
`ERROR`.

### 3.5 Custom interfaces (`custom_interfaces`)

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
`/fastener_detector/status`, `/workspace_guard/status`).

---

## 4. Technical Components

### 4.1 Computer vision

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

### 4.2 Custom end effector

A DC electromagnet in a 3D-printed, spring-loaded (foam) holder on the UR5e
tool flange, with the Intel RealSense D435 wrist camera mounted beside it.
Strength is set in software (0-100 % PWM), so the magnet can grip firmly while
moving and release cleanly into the bin.

![The built end effector: housing, MOSFET board in its frame, magnet holder and tool connector](docs/images/end_effector_photo.jpg)

*The built end effector, off the robot: the MOSFET driver board sits in its
own frame on the housing, the magnet holder (face taped) slides in the
housing, and the green plug-in terminal blocks disconnect the 12 V supply
and the Arduino wiring.*

![End effector on the UR5e flange](docs/images/end_effector_tool.png)

![End effector: magnet assembly](docs/images/end_effector_cad.png)

![End effector: section through the magnet holder](docs/images/end_effector_section.png)

**Engineering drawing** (dimensions in mm, from the assembly model
`src/visualisation/meshes/tool_attachment.stl`, origin at the UR5e `tool0`
flange):

![End effector engineering drawing: front, side and bottom views with main dimensions](docs/images/end_effector_drawing.png)

**Mechanical design**

| Part | Purpose |
|---|---|
| Flange plate + camera mount | Bolts to the UR5e tool flange (`tool0`); carries the RealSense about 100 mm to the side of the magnet, looking along the tool axis, 70 mm above the magnet face |
| Housing + side cover | Dovetails onto the flange plate; holds the magnet holder and, in its own pocket on the side, the MOSFET driver board; the side cover closes it |
| Foam spring | A 12 mm foam block between the housing and the top of the magnet holder |
| Magnet holder | Carries the electromagnet and slides in the housing: when the magnet touches a part or the tray it can move up about 8 mm, squashing the foam, instead of the arm pressing the part into the tray. This makes picks tolerant of a few mm error in the pick height. The housing leaves clearance for the holder at full travel |
| Electromagnet | 20 x 15 mm, 12 V DC holding magnet; its face is the tool centre point (`magnet_tip`, 130 mm from the flange) |
| Wiring | The magnet lead leaves the holder on the side opposite the MOSFET board and crosses the open space to it, so it cannot catch on the holder as it moves |

**Why an electromagnet**

| Choice | Reason |
|---|---|
| Electromagnet, not fingers | The bins are filled through a 35 mm front slot; a magnet head is compact enough to go straight in, where open fingers would not fit. Parts are picked from above whichever way they lie, with no grasp planning |
| Variable strength (PWM) | Full strength to hold a part while moving, off to drop it cleanly in the bin; per-type strength can be lowered so only one part is lifted from a cluster |
| Spring-loaded (foam) holder | Up to ~8 mm of travel absorbs pick-height error and tray flatness, so the arm never drives a part into the tray |
| Camera on the tool | The wrist camera sees the tray from directly above for detection and verification, and reads the bin markers, without a second fixed camera |
| Masking tape on the magnet face | A thin layer of tape keeps a small gap between the magnet and the part. The washers are very light and stayed stuck to the bare magnet after it was switched off; with the tape they drop off cleanly into the bin |
| Fail-safe firmware | The magnet switches off on a 3 s watchdog, at boot and on ABORT, so a crashed PC can't leave a part clamped |

**Bill of materials**

| Item | Qty | Notes |
|---|---|---|
| 3D-printed flange plate + camera mount, housing, side cover, magnet holder | 1 set | PLA, 3D printed |
| 12 V DC holding electromagnet, 20 x 15 mm | 1 | Held in the magnet holder by an M4 screw into its threaded centre hole |
| Keyes IRF520 MOSFET driver module (34 x 25 mm) | 1 | PWM switching of the 12 V magnet supply; M3 screws into the housing |
| 1N4004 diode | 1 | Flyback diode across the magnet |
| Foam block, 12 mm | 1 | Spring for the magnet holder |
| Masking tape | - | One layer over the magnet face, so light washers release |
| Arduino Uno | 1 | `firmware/gripper_driver/gripper_driver.ino`, USB to the lab PC |
| Intel RealSense D435 | 1 | Wrist camera, on the camera mount |
| Plug-in terminal blocks (green) | 2 | Quick disconnect for the 12 V supply and the Arduino signal wiring |
| M3 and M4 screws, cable ties, hook-up wire | - | Assembly and cable management |

**Assembly**

1. Print the flange plate, housing, side cover and magnet holder.
2. Screw the electromagnet into the magnet holder (M4) and lead its wires out
   on the side away from the MOSFET board.
3. Place the foam block in the housing and slide the magnet holder in below
   it; check it travels freely about 8 mm.
4. Screw the MOSFET board onto its standoffs in the frame on the housing,
   fit the flyback diode across the magnet terminals, and wire the magnet,
   12 V supply and the Arduino's D9 / GND to the board through the terminal
   blocks.
5. Slide the housing onto the flange plate's dovetail, fit the side cover,
   bolt the flange plate to the UR5e tool flange and mount the RealSense.
6. Bench-test the magnet before going on the robot:
   `bash scripts/start_magnet.sh bridge`, then
   `ros2 service call /set_magnet custom_interfaces/srv/SetMagnet "{strength_percent: 100.0}"`.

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
- Tool centre point: the magnet face, 130 mm below the `tool0` flange in the
  assembly model; the manipulator plans picks and places to it with
  `EE_OFFSET_Z = 0.13` (`manipulator.cpp`). The URDF's `magnet_tip` frame is
  at 100 mm. Wrist camera frame: `wrist_camera_optical` (`-47, -100, 30` mm
  from `tool0`).

### 4.3 System visualisation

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

### 4.4 Closed-loop operation

The robot never works from a fixed list of positions. Every cycle starts from
a fresh picture, and every pick is checked before the part is placed. The
main loop is the sort cycle (the state machine in 3.4):

```mermaid
flowchart LR
  S["<b>Sense</b><br/>wrist camera: type and<br/>position of every part"] --> D["<b>Decide</b><br/>the part nearest the robot;<br/>pick pose from its position<br/>(and angle, for a bolt)"]
  D --> A["<b>Act</b><br/>pick, then lift back<br/>to the observe pose"]
  A --> C{"<b>Check</b><br/>count went down?"}
  C -- yes --> P["<b>Place</b><br/>in the bin carrying<br/>that type's marker"]
  P --> S
  C -- "no: dropped<br/>(5 in a row: ERROR)" --> S
```

Around that loop, five kinds of feedback change what the robot does while it
runs:

| Feedback | Measured by | How often | How the behaviour adapts |
|---|---|---|---|
| **Pick verification** | Wrist camera: parts on the tray | After every pick, once the arm has been still for 2 s | Count went down: the part is on the magnet, so it is placed. Same count: it was dropped, so the arm re-detects (the part may have moved) and picks again. After 5 failed picks in a row: `ERROR`. A part is never "placed" from an empty magnet. |
| **Target choice** | Wrist camera: each part's type, position and (bolts) angle, measured from the tray markers in the same picture | Every cycle | The next target is whichever part is nearest the robot now, not a plan made at the start. For a bolt the wrist turns to its measured angle. A part the arm cannot reach is skipped and another chosen. The parts are only reported while the tray markers are seen, so a tray covered by a hand never reads as empty. |
| **Tray and rack tracking** | Overhead camera: tray markers 0-3, rack markers 4, 5, 14, 15 | Every 0.5 s | A tray moved by more than 5 mm or 1° moves the tray frame, its RViz model and its collision object, so the next pick follows it (parts are measured relative to the tray). A moved rack moves the bin frames the arm places into and the rack's collision model. Pictures where the arm hides a marker are skipped. |
| **Bin assignment** | Wrist camera: bin markers 20-28 | Every Start, and again after a guard stop | Each type goes to whichever bin carries its marker, wherever that bin is in the rack. A missing marker stops the run with an error instead of sorting into the wrong bin. |
| **Workspace guard** | Overhead camera: a person's arm inside the marked zone | 10 Hz heartbeat | The manipulator halts the arm at once, also if the heartbeat stops for 0.5 s. The task manager pauses; when the area is clear the robot goes home (keeping hold of a part), locates the tray and rack, reads the bins again, then carries on. |

Seen in the task manager's log on the real robot (30 Nov 2026):

```text
Pick verified, 8 fasteners left on tray
Tray moved 7 mm, 0.8 deg: now at (-0.575, -0.110)
place interrupted by the workspace guard; will retry: SAFETY STOP (workspace guard): human arm in the workspace (or guard not ready) ...
After the workspace guard stop: going home holding the nut to locate the tray and rack and read the bin markers again
```

The magnet is checked at the hardware level too. The gripper bridge sends the
Arduino a heartbeat every second and publishes the magnet strength the Arduino
confirms (`/gripper/state`). If the Arduino hears nothing from the PC for 3 s
while the magnet is on (a crashed node or a lost USB link), its own watchdog
switches the magnet off.

---

## 5. Installation and Setup

The demo ran on a Windows 11 laptop: ROS 2 Humble on Ubuntu 22.04 inside
WSL2, the two USB cameras on Windows (streamed to WSL over HTTP) and the
magnet's Arduino passed through to WSL. On a native Ubuntu 22.04 PC (not
tested with the final system), plug the cameras in directly and use
`camera_streams:=false overhead_source:=camera:N wrist_source:=camera:M`.

### 5.1 Software (Ubuntu 22.04 / WSL2)

```bash
# 1. ROS 2 Humble desktop (https://docs.ros.org/en/humble/Installation.html), then:
sudo apt install python3-colcon-common-extensions python3-rosdep python3-venv \
                 ros-humble-rmw-cyclonedds-cpp

# 2. The workspace: this repository is the colcon workspace
git clone https://github.com/UNSW-MTRN4231/group-C2-project.git ~/group-C2-project
cd ~/group-C2-project

# 3. Every package's dependencies, from its package.xml
#    (MoveIt 2, UR driver, vision_msgs, OpenCV, PyQt5, ...)
source /opt/ros/humble/setup.bash
sudo rosdep init; rosdep update      # once per machine ("already initialized" is fine)
rosdep install --from-paths src --ignore-src -y

# 4. Build
colcon build
source install/setup.bash

# 5. CLIP for the part classifier (optional: without it the part detector
#    uses its shape rules only). In a venv, so pip never touches system Python
python3 -m venv --system-site-packages ~/venvs/clip
~/venvs/clip/bin/pip install torch transformers pillow
# download the model once (~600 MB); after that it runs offline
~/venvs/clip/bin/python -c "from transformers import CLIPModel, CLIPProcessor; \
m = 'openai/clip-vit-base-patch32'; CLIPModel.from_pretrained(m); CLIPProcessor.from_pretrained(m)"
```

Add to `~/.bashrc` (`scripts/run_lab.sh` sets the same itself, so this is
for other terminals, e.g. `ros2 topic echo`):

```bash
source /opt/ros/humble/setup.bash
source ~/group-C2-project/install/setup.bash
export ROS_DOMAIN_ID=30                      # use a different one per bench
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
alias c2lab='bash ~/group-C2-project/scripts/run_lab.sh'
```

### 5.2 Windows side (only when running in WSL2)

1. **Networking:** the robot's External Control program connects back to the
   PC (ports 50001-50004), so WSL must share Windows' network. In
   `%UserProfile%\.wslconfig`:
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   then run `wsl --shutdown` in PowerShell and reopen Ubuntu.
2. **Camera streams:** a Windows Python (we used Anaconda) with
   `pip install opencv-python pygrabber`. Put its path in `WIN_PYTHON` at the top of
   `scripts/start_detector.sh`. `lab.launch.py` runs that script, which serves
   each camera with `src/CameraPerception/tools/webcam_http_server.py`,
   choosing the cameras by name because Windows renumbers them whenever one
   is plugged in or out.
3. **Arduino passthrough:** install usbipd-win
   (`winget install --exact dorssel.usbipd-win`), then once, in an admin
   PowerShell: `usbipd bind --hardware-id 2341:0043`. `scripts/run_lab.sh`
   attaches it to WSL at every start. Never attach the cameras to WSL: they
   must stay on Windows to be streamed.
4. **Firmware:** flash `firmware/gripper_driver/gripper_driver.ino` with the
   Arduino IDE on Windows (`usbipd detach --hardware-id 2341:0043` first if it
   is attached to WSL).

### 5.3 Hardware

| Item | Connection / setup |
|---|---|
| UR5e | Ethernet from the laptop to the robot. Robot IP `192.168.0.100`; give the laptop a static IP on the same subnet (we used `192.168.0.77`) and check with `ping 192.168.0.100`. On the pendant: a program containing only the **External Control** URCap node, and under *Installation → URCaps → External Control* set **Host IP** to the laptop's IP (port 50002). |
| Electromagnet + Arduino Uno | Arduino on USB (passed to WSL, 5.2); the magnet is switched by a MOSFET module from a 12 V supply (end effector: 4.2). |
| Overhead camera (Microsoft LifeCam) | USB on Windows, fixed above the table where it sees table markers 7-10, the tray and the rack; streamed on `http://localhost:8081/video`. |
| Wrist camera (Intel RealSense D435) | On the end effector next to the magnet (its pose is in the URDF), USB on Windows, colour streamed on `http://localhost:8082/video`. |

### 5.4 Markers

Print at 100 % from `src/CameraPerception/markers/`:

| Markers | Dictionary | Where | File |
|---|---|---|---|
| 7-10 (70 mm) | `DICT_4X4_50` | Table, at the lab's measured positions in the robot base frame (`reference_xy` in `config/detector_params.yaml`); they also mark out the workspace guard's zone | [aruco_ids_7-9_70mm.pdf](src/CameraPerception/markers/aruco_ids_7-9_70mm.pdf), [aruco_id10_70mm.pdf](src/CameraPerception/markers/aruco_id10_70mm.pdf) |
| 0-3 (50 mm) | `DICT_ARUCO_ORIGINAL` (original 5×5) | Tray corners, centres 270 × 180 mm apart: 0 bottom-left, 1 top-left, 2 top-right, 3 bottom-right, seen from above | [tray_markers_original5x5_ids_0-3_50mm.pdf](src/CameraPerception/markers/tray_markers_original5x5_ids_0-3_50mm.pdf) |
| 4, 5 (50 mm), 14, 15 (25 mm) | `DICT_4X4_50` | Bin rack base plate (`rack_marker_placement.png`) | [rack_markers_ids_4-5-14-15.pdf](src/CameraPerception/markers/rack_markers_ids_4-5-14-15.pdf) |
| 20-28 (25 mm) | `DICT_4X4_50` | One card per bin, flap hooked over the bottom lip of the slot | [bin_markers_ids_20-28_25mm.pdf](src/CameraPerception/markers/bin_markers_ids_20-28_25mm.pdf) |

### 5.5 Configuration files and environment variables

| File | What it sets |
|---|---|
| `src/c2_bringup/launch/lab.launch.py` | Launch arguments: robot IP, Arduino port, `pick_z`, camera sources, workspace guard on/off (`--show-args` lists them) |
| `src/task_manager/launch/task_manager.launch.py` | Pick height and magnet strength per type, observe height, bin scan pose, retries |
| `src/CameraPerception/config/detector_params.yaml` | Marker IDs, dictionaries and positions (table, tray, rack); part detector settings |
| `src/CameraPerception/config/camera_perception.yaml` | CLIP (model, our trained head `clip_fastener_head.npz`) and the workspace guard |
| `src/visualisation/config/cell_layout.yaml` | Starting rack pose and bin contents, until the overhead camera and the bin scan replace them |
| `~/.ros/c2_tuning.yaml` | Values saved from the panel's Tuning tab; loaded last, so they win |
| `~/.ros/overhead_calibration.yaml` | The overhead camera's table mapping, saved automatically (5.6) |

| Environment variable | Use |
|---|---|
| `ROS_DOMAIN_ID` | 30 by default (`run_lab.sh`); give each bench its own |
| `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` | The DDS every node uses (`run_lab.sh` sets it if unset) |
| `PYTHONPATH` (+ `~/venvs/clip/lib/python3.10/site-packages`), `USE_TF=0`, `HF_HUB_OFFLINE=1` | CLIP's packages from the venv, added last; no TensorFlow; the model from the local cache. `run_lab.sh` sets these when the venv exists |
| `MAGNET_USB_ID` | The Arduino's USB id for `run_lab.sh` (default `2341:0043`) |
| `FASTENER_DISABLE_CLIP=1` | Run the part detector without CLIP |

### 5.6 Calibration

- **Wrist camera (hand-eye):** its pose on the tool comes from the end
  effector's URDF (`magnet_tip` → `wrist_camera_optical`). The task manager
  uses it to put the camera, not the magnet, over the tray centre and to aim
  it at the bins.
- **No camera intrinsics needed:** the overhead camera maps the table with a
  homography from markers 7-10 at their known base-frame positions; the part
  detector measures each part in millimetres from the tray markers in the same
  wrist picture; the bin scan fits its own scale to each picture.
- **Overhead camera:** automatic. Whenever markers 7-10 are all in view the
  mapping is refreshed and saved to `~/.ros/overhead_calibration.yaml`, so
  they can be covered later. If the camera is moved (the visible markers shift
  by more than 3 px), it waits until all four are visible again.
- **Pick height:** tune `pick_z` (the magnet's height above the table at a
  pick) on the robot: Test parts tab → pick and put back, adjust it in the
  Tuning tab, then **Save**. Washers are picked 8 mm lower by default.
- **Workspace guard:** learns the bench's colours and the empty background
  when it starts, and reports STOP until then; keep the area clear.
- **Robot kinematics:** the default UR5e kinematics are used, so the driver's
  start-up message that the robot's calibration doesn't match them is
  expected.

---

## 6. Running the System

### 6.1 One command

```bash
c2lab              # = bash scripts/run_lab.sh (also works without the alias)
```

That one command:

1. attaches the magnet's Arduino to WSL (`usbipd`) and finds its serial port;
2. runs `ros2 launch c2_bringup lab.launch.py gripper_port:=<that port>`,
   which starts the Windows camera streams, the UR driver, MoveIt, the
   manipulator and gripper bridge, the part detector, tray localiser, bin
   marker reader, workspace guard, scene visualiser and task manager, and
   RViz with the control panel. Nothing waits on anything else: the panel's
   device table turns green as each part connects.

The only step outside the PC: when the driver says it is waiting for the
robot (about 20 s), press **Play** on the pendant, because the External
Control program can only be started on the robot. Nothing moves until you
press **Start** in the panel.

```bash
# The same launch file by hand (without the Arduino passthrough):
ros2 launch c2_bringup lab.launch.py robot_ip:=192.168.0.100 gripper_port:=/dev/ttyACM0
# Everything simulated (no robot, cameras or Arduino):
ros2 launch c2_bringup sim.launch.py
```

Other arguments: `pick_z:=0.015` (pick height, see 5.6),
`workspace_guard:=false`, `overhead_source:=`,
`wrist_source:=`, `detector_gui:=true` (the part detector with its own window
instead of the panel's Detector tab),
`detector_source2:=camera:http://localhost:8081/video` (part detector on a
second camera at the same time; also from the Detector tab),
`camera_streams:=false` (streams started by hand)
(`ros2 launch c2_bringup lab.launch.py --show-args`).

Settings saved from the panel's Tuning tab (`~/.ros/c2_tuning.yaml`) are
loaded after the launch files' own values, so they win, also over
`pick_z:=`; delete the file (or **Forget saved**) to go back to the launch
files. Logs the panel writes for debugging go to `logs/` in the workspace
(`planner.txt`: every arm move and task event).

### 6.2 Operating

1. **Pendant**: press **Play** when asked; the terminal prints
   `Robot connected to reverse interface. Ready to receive control commands.`
2. **Bins tab**: choose the marker (20-28) for each fastener type (saved
   between runs).
3. **Detector tab**: the part detector starts on the wrist stream by itself
   (it keeps retrying until the camera streams are up); check camera 1 says
   *Running* and counts the parts on the tray (picture: Cameras tab, *Camera 1
   - pieces*). Camera 2 can run at the same time (choose a camera, Start).
   Switches and tuning change live. **Restart cameras** there after a camera
   was unplugged or a picture froze. The streams also recover by themselves:
   a lost camera is reopened every 2 s, and a stream that stopped is started
   again.
4. **Health tab**: every node running once, streams up.
5. **Test parts tab** (optional): magnet, locate tray + rack, scan bins, a pick
   and put back. **Tuning tab**: adjust pick heights / magnet / bin depth
   live and **Save**.
6. **Start**. The sequence and log are in 6.3. The sorted counts update per
   type.
7. **Stop** finishes the current part; **Abort** cancels the current move and
   switches the magnet off (a held part drops). Shut down with Ctrl+C in the
   launch terminal.

### 6.3 Expected behaviour and example output

After **Start** the arm goes home, the overhead camera finds the tray and the
rack, and the arm turns to the rack to read the bin markers. Then it moves
over the tray and sorts one part per cycle until the tray is empty: pick the
part nearest the robot, lift it back to the observe pose, check with the wrist
camera that it left the tray, and drop it into its bin. The panel's *On tray*
and *Sorted* counts follow along, and RViz shows the tray, the parts on it,
the part on the magnet and the bins.

The task manager's log from a run on the real robot (30 Nov 2026; times
converted from the log's timestamps):

```text
[INFO] 12:36:35 [task_manager]: READY -> IDLE
[INFO] 12:36:35 [task_manager]: Operator: start -> sorting started
[INFO] 12:36:36 [task_manager]: IDLE -> LOCATING_TRAY
[INFO] 12:36:36 [task_manager]: Tray located: tray centre (-0.571, -0.108) m, yaw 179.8 deg; table calibration: live; rack at (-0.601, -0.531) m, yaw -6.4 deg (markers [14, 15])
[INFO] 12:36:36 [task_manager]: Tray found, observing from (-0.524, -0.209, 0.300)
[INFO] 12:36:36 [task_manager]: LOCATING_TRAY -> SCANNING_BINS
[INFO] 12:36:37 [task_manager]: Bin scan pose: camera 0.300 m from the middle marker, 45 deg down; magnet at (-0.611, -0.198, 0.355)
[INFO] 12:36:49 [task_manager]: bolt (hex_screw) -> bin_5 (marker 23)
[INFO] 12:36:49 [task_manager]: nut (hex_bolt) -> bin_8 (marker 24)
[INFO] 12:36:49 [task_manager]: washer (washer) -> bin_0 (marker 25)
[INFO] 12:36:49 [task_manager]: SCANNING_BINS -> MOVING_TO_TRAY
[INFO] 12:37:00 [task_manager]: MOVING_TO_TRAY -> DETECTING
[INFO] 12:37:02 [task_manager]: 9 fasteners on tray
[INFO] 12:37:02 [task_manager]: Picking nut at (-0.523, -0.150, 0.015)
[INFO] 12:37:02 [task_manager]: DETECTING -> PICKING
[INFO] 12:37:07 [task_manager]: PICKING -> RETURNING
[INFO] 12:37:11 [task_manager]: RETURNING -> VERIFYING
[INFO] 12:37:13 [task_manager]: Pick verified, 8 fasteners left on tray
[INFO] 12:37:13 [task_manager]: VERIFYING -> PLACING
[INFO] 12:37:13 [task_manager]: Placing nut in bin_8
[INFO] 12:37:22 [task_manager]: PLACING -> MOVING_TO_TRAY
[INFO] 12:37:29 [task_manager]: MOVING_TO_TRAY -> DETECTING
[INFO] 12:37:31 [task_manager]: 8 fasteners on tray
[INFO] 12:37:31 [task_manager]: Picking washer at (-0.533, -0.120, 0.007)
```

Start-up (locating the tray and reading the bins) took about 25 s, and each
part about 30 s (DETECTING to the next DETECTING). When the tray is empty the
log ends with `0 fasteners on tray` and `DETECTING -> DONE`.

### 6.4 Troubleshooting

| Symptom | Check |
|---|---|
| Robot never turns green | Robot IP / network, External Control program playing on the pendant |
| `home request failed: MoveIt failed to execute ...` straight after Start | The External Control program is not playing yet: press Play and wait for `Robot connected to reverse interface` before Start |
| `bin scan request failed: No IK solution for the pose`, then `Could not reach the bin scan pose` | The scan pose (wrist camera 0.3 m in front of the middle bin marker, 45° down) is in reach, but every way to it hits something (tray, rack, safety boxes) or breaks the posture rules (elbow below wrist, 0.90 m ceiling). Usually the rack is too close to the tray: keep their centres ≥ 0.33 m apart (`tray centre` and `rack at` in the log after LOCATING_TRAY), the rack square to the robot and no further out than x ≈ -0.70 m. Or try another `bin_scan_tilt_deg` / `bin_scan_distance` |
| Arm does not move on the real robot | Workspace guard row: `STOP` (clear the area, Reset) or `Not running`; or switch it off in the panel |
| `Bin scan: no bin found for washer (marker 22)` | Card missing or hidden; Bins tab assignment; Cameras tab → *Wrist – bin markers* |
| `no answer from the manipulator` | Wait for MoveIt to start; copy the logs with `bash scripts/save_logs.sh` (latest `~/.ros/log` run → `logs/`) |
| Tray not found | Overhead stream running (`scripts/start_detector.sh`), markers 0-3 and 7-10 visible |
| Workspace guard says STOP with nobody there | Guard tab: red over the bench = table colours stale (new light); clear the area and **Learn background now** (it also relearns them by itself after 5 s) |
| A move fails (`Cartesian path incomplete`, `execution failed`) | Planner tab / `logs/planner.txt`: which move, and which bodies collide |
| Pendant program drops with a `reverse_socket` timeout | `keep_alive_count` (default 5 = 100 ms the program waits for a command), passed to the UR driver by the robot description; raise it if the PC is slow to answer |
| `ERROR` after a pick with the arm not moving | The pendant program stopped or a protective stop: clear it on the pendant, press Play, Reset, Start (the part is not skipped) |
| `The Arduino could not be attached` (`run_lab.sh`) | Plugged in? Shared once from an admin PowerShell: `usbipd bind --hardware-id 2341:0043`. To flash it from Windows, detach it first. Bench test of the magnet alone: `bash scripts/start_magnet.sh bridge` |
| Tray pose jumps, arm stops | Overhead camera's view of markers 0-3: they must be visible and flat; look-alikes are already ignored |
| Something not running | Health tab: missing nodes and where they are started; nodes running twice |

Automated tests (no hardware): `bash tests/run_all_tests.sh` and
`python3 -m pytest src/CameraPerception/test -q`.

---

## 7. Results and Demonstration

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

From testing, the system excels in the accuracy category, meeting all associated design goals across the classification, pick-up, place-down and safety functionalities. However, the system is 3.33 times slower than the target sorting throughput. Its recovery from a human reaching into the workspace and swapping two bins is another key area for improvement, with poor performance due to its susceptibility to erroring when met with edge cases such as an arm obstructed by the UR5e or multiple workspace incursions in quick succession. These issues will guide [future development](#82-future-versions-of-the-autonomous-sorting-system).

Ultimately, the central sorting functionality of the system is robust and adaptable. The test results show perfect operation of fastener classification and a near-perfect first-try fastener pick-up rate. If the gripper fails to pick up a fastener on the first go, it simply rescans the tray, adapts, and retries the pick-up with a 100% tested success rate. A 100% place-down success rate was also observed. This is an excellent result, given the precision required for insertion into the tightly clustered, angled bin openings, and the adaptability needed to orient the long axes of screws parallel to bin lips so as to avoid collision. Innovation and adaptability are evident in the system's ability to recover if the user swaps two bins during operation, showcasing the solution's applicability in real-world workspaces.

[Watch the demonstration videos](#demonstration-video) for instances of each of the stated functionalities. These videos were edited to include accompanying visualisation.

[Watch an unedited video](https://unsw-my.sharepoint.com/:v:/g/personal/z5482093_ad_unsw_edu_au/IQCb8E49n3pER5ca3am4v9hiAX8LwjhW8JwW8rnrKEAP7PA?e=1GwyXk) of a full sorting operation for 11 fasteners, taken during the testing process. This video also includes bin swapping and autonomous recovery from 2:09 to 3:15.

---

## 8. Discussion and Future Work

### 8.1 Engineering challenges
| Challenge | Why it was a challenge? |Our solution|
|---|---|---|
| Accurate fastener placement | The bins are stacked on top of one another. Fasteners go through a 35mm slot that is tilted 10° against the horizontal. | A straight-line approach and retraction cycle along the tool axis is used at the pick-up or place-down pose. |
| Unpredictable arm motion | Default planning resulted in the arm doing large wrist rotations and elbow flips, often tangling the cables on the arm. | Cost functions and hard constraints were applied to the final pose IK and trajectory planning stages, optimising for efficient movement. |
| Camera access in WSL | WSL cannot open USB cameras. | Added a Windows streaming server and a ROS `video_source` node, allowing several nodes to share a camera. |
| Uncalibrated wrist camera| The wrong focal length misplaces the bin markers | Pick the tag that fits best on the bins and adjust the rest relative to that. Simulated testing was done with the focal length off by up to 80%. |
| Confusion between nuts and washers| The light emitted from the tray softens the nut's edges making it look rounded, similar to a washer.|A classifier trained on CLIP features of parts that were checked and verified by hand.|
| False ArUco marker detection| The tray's black border would be seen as marker 0. This caused the system to be confused about the location of the tray, which stopped the arm. |A specification was added that the markers were always square.|
|Lost MoveIt replies| When a new client is created and sends a request, in ROS2 the client may not always receive it within the expected time. Meaning that when MoveIt replied before it knew there was a new client, the reply was lost. |Instead of creating new clients, it is made once and is reused. If there is no response within 3s, the code sends it again.|

### 8.2 Future versions of the autonomous sorting system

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

### 8.3 What makes it effective

The first reason as to why this solution is effective is that it mimics how fastener bins are typically organised in workshops. This means that the robot arm can slip into the workshop without much reorganisation. The closed loop allows for the robot to adapt and interact with changes to its environment. To do so, our product is designed to require no human interaction once it has been activated. This can be seen in how it checks that a piece has actually been picked. It can also be seen in the double layer of fastener detection to ensure that there are no mistakes that require human intervention.

---

## 9. Contributors and Roles

| Member | Primary responsibilities | Also |
|---|---|---|
| **Zack Edelman** | Custom end effector (CAD, spring-loaded magnet holder, electromagnet driver and firmware); C2 control panel (all tabs, device status, live tuning); system integration (MVP and branch merges) | Workspace guard method, pick heights per type, one-command start (`c2_bringup` launch files), demo videos |
| **Anthony Wang** | Actuation: ROS 2 workspace set-up, `manipulator` node (MoveIt 2 planning with cost functions, posture constraints, safety planes, linear approach/retract), first `gripper_bridge` | Visualisation package: `scene_visualiser`, end effector in the URDF, live tray and rack as RViz models and collision objects |
| **Madhav Diwan** | Task manager: the sorting state machine (closest part first, skips, verify, rescan after a guard stop); lab integration and testing on the real robot | Camera streaming from Windows, tray localiser updates, `run_lab.sh` (built on the one-command start), `commands.md` |
| **Tony Pham** | Computer vision: fastener detector (segmentation, shape classifier, CLIP labelling, trained CLIP type classifier, part sizes) and its settings | Workspace guard set-up and logging, camera and marker configuration |

All four members wrote this README. Tony, Madhav and Anthony gave the final presentation.

---

## 10. Repository Structure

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
│                              start_detector.sh (camera streams), start_sorting.sh, lab_checks.sh,
│                              save_logs.sh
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

## 11. References and Acknowledgements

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
