# Plan for finishing (Gateway 2 → final demo, Week 12)

Where the MVP is (4 Nov 2026), what's left, and in what order. Owners follow
the Gateway 1 plan (Zack: end effector + actuation, Anthony: actuation,
Madhav: high-level control + tray/rack mounts, Tony: perception); move them
around as needed.

## Where we are

| Gateway 1 metric | Target | Now | Gap |
|---|---|---|---|
| Speed | ≥ 6 per min (≤ 10 s per cycle) | ~0.6 per min in sim (93 s mean, mostly planning) | **biggest gap** |
| Accuracy | ≥ 95 % classify, pick, place, fill | sim: 9/9 bins, 20/20 pick/place checks; not yet measured on the robot | measure |
| Repeatability | ≥ 10 min meeting all metrics | 9-part sim run (11.5 min) finished | measure on robot |
| Compatibility | 18 classes | 3 (hex_screw, hex_bolt/nut, washer) into 9 bins | rescope or add |
| Bins moved | 100 % to the right bin | rack re-located by the overhead camera each run | moved *during* a run not covered |
| Failed pickup | detect + retry | done (VERIFYING, up to 3 attempts) | - |
| Hand in work area | stop within 0.5 s | not done | decide |

## Week 9 (9-15 Nov): get it right on the robot

1. **Calibrate** (all, in the lab):
   - `table_z` in `CameraPerception/config/detector_params.yaml` (placeholder 0)
   - camera 1 intrinsics (`camera_fx/fy/cx/cy`, all 0 now) and its pose over the tray
   - wrist camera offset (TF `magnet_tip → wrist_camera_optical`, 100 mm)
   - tray and rack located vs measured; rack markers at their real positions
2. **Pick height and magnet strength** (Zack): tune `pick_z` (15 mm now) and
   `magnet_strength_<type>` so one part lifts at a time; record the values.
3. **Slot insertion** (Anthony, Zack): only ~2 mm clearance in the slot at the
   90° roll; in the sim the last few mm of an insert still fail now and then
   (retried via home). `place_pullback` in `cell_layout.yaml` (added 4 Nov,
   default 0) stops short of the slot target: try 0.012 (5 mm clearance) on
   the real rack and check bins 0-8 slowly, hand on the E-stop.
4. **Retract after release** - done 4 Nov: a place whose retract fails now
   counts the part and backs out via home with the magnet off (it used to
   place again, and switch the magnet back on next to the released part).
   Still worth finding why the retract fails (~1 in 10 places in the sim).
   Also done 4 Nov (found by the error tests): if a goal's response was lost
   on the network, the manipulator stayed "busy" and rejected every later
   goal until restarted, and task_manager waited for that answer forever. Now
   the manipulator only marks itself busy once a goal really starts, and
   task_manager gives up on a goal after 10 s without an answer (and retries).
4b. **IK fallback** (Madhav, Anthony): when the nearest IK solution is in
   collision, `move_to_pose` lets MoveIt plan to *any* valid configuration.
   In the sim that happens ~50 times per error-test run and can leave the arm
   in odd configurations (seen: shoulder at -268°), i.e. big sweeping moves
   on the real robot. Tried 4 Nov: nearest collision-free solution from
   `/compute_ik` + checking the straight line in before moving - helped the
   moved-rack case but OMPL then rejected some of those goals, so it was
   reverted. Next: joint-limit the planning group (e.g. shoulder/elbow to one
   branch) in the MoveIt config instead, and watch the first runs closely.

## Week 10 (16-22 Nov): speed and the missing requirements

5. **Cycle time** (Madhav, Anthony), in order of payoff:
   - the arm runs at 10 % speed and acceleration (`VEL_FACTOR`, `ACCEL_FACTOR`
     = 0.1 in `actuation/src/manipulator.cpp`): raise step by step on the robot
     (0.3, 0.5 ...) with a hand on the E-stop; likely the biggest single gain
   - verify the pick sooner: check camera 1 as soon as the arm has lifted
     clear of the tray (a lower observe pose) rather than a full return
   - cache joint-space approach poses per bin and the observe pose (no IK + plan each cycle)
   - shorter planning time limits, fewer retries via home, joint-space moves at
     the full speed scaling allowed
   - measure each stage per cycle (log) and re-check against ≤ 10 s
6. **Quantity cap per bin** (Madhav): cap in the Bins tab, task_manager stops
   filling that bin and reports it; counts per bin in the panel and RViz.
7. **Hand in the work area** (Tony): large-blob or skin detection from the
   overhead camera → pause (UR protective stop stays the backup). If dropped,
   say why at the final.
8. **Classes** (Tony): agree the final list with the demonstrator (Gateway 2
   feedback) - more bolt lengths or nuts as their own class - and retrain/tune.

## Week 11 (23-29 Nov): prove it

9. **Metric runs** (all): 3 × 10-min runs on the robot with a mixed tray,
   logging classification, pick, place and cycle time per part
   (`tests/` scripts + a CSV of rosout). Bins moved between runs and once
   mid-run; one forced drop per run.
10. **Fix what the runs show**, then freeze the code (tag `final`) by 27 Nov.
11. **Demo script** (all): the 10-minute demo order - normal sort, move the
    rack, drop a part, operator moves a type to another bin, stop/abort - and a
    fallback if the robot misbehaves (sim with the same panel).

## Week 12: final

12. **Presentation** (7 min, all four speak): problem, design, the angled
    insertion, closed loop, results vs metrics.
13. **README / team portfolio** (all, due 4 Dec): setup, architecture
    (`docs/DIAGRAMS.md`), results, videos.
14. **Peer evaluation** by 17:00 Friday Week 12.

## Risks

| Risk | Plan |
|---|---|
| Speed stays far from 6/min | report the measured time per stage and the biggest fix done; restate the target with the demonstrator |
| Slot insertion clips on the real rack | place-depth setting; worst case drop from the slot mouth |
| Lab time | book sessions early; everything except calibration and metric runs is testable in the sim (`tests/run_all_tests.sh`) |
