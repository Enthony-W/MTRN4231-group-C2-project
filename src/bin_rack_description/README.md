# bin_rack_description

ROS 2 Humble package for the bin rack (Fusion model `Storage Bin Rack`: one panel on a base plate, 3 × 3 blue bins).
Drop the folder into `group-C2-project/src/` and `colcon build`.

## Contents
| Path | What |
|---|---|
| `meshes/bin_rack_visual.dae` | Visual mesh, metres, rack grey / bins blue |
| `meshes/bin_rack_collision.stl` | Collision mesh, metres, watertight |
| `urdf/bin_rack.urdf.xacro` | `bin_rack` macro (parent link + origin) |
| `urdf/bin_rack_view.urdf.xacro` + `launch/view_bin_rack.launch.py` | Check it in RViz: `ros2 launch bin_rack_description view_bin_rack.launch.py` |
| `config/bin_targets.yaml` | Per-bin targets + insertion orientation (rack frame, m) |
| `include/bin_rack_description/bin_rack_scene.hpp` | Header-only: collision object for MoveIt + bin target poses in `base_link` |
| `tools/make_ros_pkg.py` | Regenerates meshes/targets from a new Fusion STL export (mm) |

## Rack frame (`bin_rack`)
- Origin: **centre of the base-plate underside** (on the desk).
- +Z up, +Y out of the panel toward the bin openings (the robot side), +X along the width (facing the bins, +X is to your **left**).
- Bin index = `row * 3 + col`; row 0 = top, col 0 = most negative X.

## Bin access
Row pitch 61 mm and bins 57 mm tall, so each lower bin is covered by the one above it. The only way in is the **35.4 mm front slot**
(front-lip top → underside of bin above). Targets are set for that:
- Tool +Z = insertion direction, **10° below horizontal**, toward the panel. Tool +Y horizontal along the rack, tool +X roughly up.
- `opening` = magnet-face target, 12 mm past the bins' front face (≈11 mm past the inner lip), so the fastener drops inside when released.
- Approach/retract works with the existing `calculate_approach_pose` (backs straight out along tool Z).
- Checked with a stand-in end effector (Ø20 magnet + 30 × 40 mm body, 30 mm side vertical): no collision over an 80 mm approach for all 9 bins; **min clearance at the target 2.2 mm**.
  The EE must be rolled so its **30 mm side is vertical** (the 40 mm side and the MOS board won't fit the slot). If your flange mounting puts it the other way, rotate the target 90° about tool Z.

## Using it in `manipulator.cpp`
`package.xml`: `<depend>bin_rack_description</depend>`; `CMakeLists.txt`: `find_package(bin_rack_description REQUIRED)` and add it to `ament_target_dependencies(manipulator ...)`.

```cpp
#include "bin_rack_description/bin_rack_scene.hpp"

// Measure on the cell: rack-frame origin (base-plate underside centre) in base_link.
const bin_rack::RackPlacement rack{0.00, 0.00, 0.00, 0.0};   // x, y, z [m], yaw [rad]  <-- FILL IN

// in install_safety_collision_objects(), before applyCollisionObjects:
objects.push_back(bin_rack::make_collision_object(rack, "base_link"));

// place target for bin 4 (middle row, middle column):
auto target = bin_rack::bin_target(4, rack, "base_link");   // feed into Manipulate goal (MOVE_PLACE)
```

## Before relying on it
1. **Fill in the rack placement** (x, y, z, yaw in `base_link`). The safety boxes in `manipulator.cpp` block x > 0.29 m and y > 0.29 m, so the bin targets must land inside that.
2. **Check against the real rack**: row pitch, lip height, and that the bins really are covered by the row above. These came from the Fusion model.
3. If the Fusion model changes, re-export the STL (mm) and run `python3 tools/make_ros_pkg.py "Storage Bin Rack.stl" .` (needs `trimesh`, `numpy`).
