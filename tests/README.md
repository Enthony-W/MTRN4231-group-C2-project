# Tests (no robot, camera or Arduino needed)

Run inside the container from the repo root, after `colcon build`:

```
bash tests/run_all_tests.sh      # ~40 min: unit tests, gripper bridge, MoveIt goals,
                                 # pick/place x20, cancel, full sort (2 ways), panel commands,
                                 # every bin 0-8, a place whose retract fails
bash tests/run_error_tests.sh    # ~70 min: real firmware + bridge on a fake serial port,
                                 # 11 fault cases (no camera, markers hidden, drops, ...)
```
Logs go to `tests/results/` and `tests/results_errors/` (not in git).

| File | What |
|---|---|
| `run_all_tests.sh` | the main suite |
| `run_error_tests.sh` | firmware/bridge tests + one fault per run of the whole system |
| `fake_cams.py` | simulated cameras: overhead photo (reference, tray, rack markers), camera 1's pieces + picture. Also used by `c2_bringup sim.launch.py`. Fault options in its docstring |
| `gripper_hw_test.py`, `arduino_emu/` | compiles `firmware/gripper_driver/gripper_driver.ino` for Linux on a pseudo-terminal and tests it with the real `gripper_bridge` |
| `command_test.py` | control panel commands (`/task_manager/command`) |
| `bin_test.py` | every bin 0-8: a type sent to it from the Bins tab, sort one, placed there |
| `retract_fail_test.py` | fake manipulator whose first place fails on the retract: the part counts once, is not placed again, and the arm backs out via home with the magnet off |
| `action_test.py`, `plan_*.json`, `summ.py` | Manipulate goals from a JSON plan |
| `cancel_test.py` | cancel mid-move, second goal while busy |
| `mock_manipulator.py`, `perception_feed.py` | stand-ins to test task_manager / perception alone |
