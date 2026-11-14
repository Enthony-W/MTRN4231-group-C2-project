"""Turn Zack's Fusion export (mm, arbitrary origin) into a ROS 2 description package.

Rack frame (`bin_rack`): origin = centre of the base plate's underside (sits on the desk).
  +Z up, +Y out of the panel toward the bin openings, +X along the width
  (standing in front of the bins looking at them, +X points to your LEFT).
"""
import sys, os, json, math
import numpy as np, trimesh

SRC = sys.argv[1]            # Storage Bin Rack.stl (mm)
PKG = sys.argv[2]            # output package dir
NAME = "bin_rack_description"

R = trimesh.load(SRC)
xmin, ymin, zmin = R.bounds[0]; xmax, ymax, _ = R.bounds[1]
ORIGIN = np.array([(xmin + xmax) / 2, (ymin + ymax) / 2, zmin])   # (480, 17, -16) mm

# ---- bin geometry measured from the CAD (mm, CAD frame) ----
COL_X = [373.3, 480.0, 586.7]          # bin centres, left->right in CAD +X
ROW_FLOOR_Z = [300.2, 239.2, 178.2]    # inner floor, top row first (61 mm pitch)
ROW_PITCH = 61.0
BACK_Y_IN, FRONT_Y_IN = 22.7, 112.3    # inner faces of back / front wall
BACK_TOP_DZ = 356.0 - 300.2            # back wall top above floor
FRONT_TOP_DZ = 324.6 - 300.2           # front lip above floor
BIN_X_OUT, BIN_Y = (97.0, (21.5, 113.5))

for d in ("meshes", "urdf", "launch", "config", f"include/{NAME}"):
    os.makedirs(f"{PKG}/{d}", exist_ok=True)

# ---- meshes: re-origin, mm -> m ----
M = R.copy(); M.apply_translation(-ORIGIN); M.apply_scale(0.001)
M.export(f"{PKG}/meshes/bin_rack_collision.stl")

# colour faces that belong to the bins (blue) vs rack (grey) for the visual
c = R.triangles_center
in_bin = np.zeros(len(c), bool)
for x in COL_X:
    for zf in ROW_FLOOR_Z:
        in_bin |= ((np.abs(c[:, 0] - x) <= BIN_X_OUT / 2 + 0.05) &
                   (c[:, 1] >= BIN_Y[0] - 0.05) & (c[:, 1] <= BIN_Y[1] + 0.05) &
                   (c[:, 2] >= zf - 1.3) & (c[:, 2] <= zf - 1.2 + 57.05))
from dae_writer import write_dae
parts = []
for name, mask, rgb in (("rack", ~in_bin, (0.24, 0.24, 0.26)), ("bins", in_bin, (0.10, 0.30, 0.75))):
    parts.append((name, M.submesh([np.where(mask)[0]], append=True), rgb))
write_dae(f"{PKG}/meshes/bin_rack_visual.dae", parts)
print("bin faces coloured:", int(in_bin.sum()), "/", len(c))

# ---- insertion targets ----
# Bins in the lower rows are fully covered by the bin above (61 mm pitch, 57 mm bins), so the
# only way in is the FRONT SLOT: between the front-lip top and the underside of the bin above.
FRONT_Y_OUT = 113.5
LIP_DZ = 324.6 - 300.2                     # lip top above inner floor (24.4)
ABOVE_DZ = ROW_PITCH - 1.2                 # underside of bin above, above inner floor (59.8)
SLOT_C_DZ = (LIP_DZ + ABOVE_DZ) / 2        # slot centre above floor (42.1)
SLOT_H = ABOVE_DZ - LIP_DZ                 # 35.4 mm
TILT_DEG = 10.0                            # tool axis pitched down from horizontal
PENETRATION = 12.0                         # how far the magnet face goes past the front face, mm
th = math.radians(TILT_DEG)
zt = np.array([0.0, -math.cos(th), -math.sin(th)])   # tool +Z = insertion direction (into bin)
yt = np.array([1.0, 0.0, 0.0])                       # tool +Y horizontal, along rack width
xt = np.cross(yt, zt)                                # tool +X ~ vertical (points up)
Rm = np.column_stack([xt, yt, zt])
def quat(Rm):
    w = math.sqrt(max(0, 1 + Rm[0,0] + Rm[1,1] + Rm[2,2])) / 2
    return [(Rm[2,1]-Rm[1,2])/(4*w), (Rm[0,2]-Rm[2,0])/(4*w), (Rm[1,0]-Rm[0,1])/(4*w), w]
q = [round(float(v), 6) + 0.0 for v in quat(Rm)]
tilt_deg = TILT_DEG

bins = []
for r, zf in enumerate(ROW_FLOOR_Z):
    for ci, x in enumerate(COL_X):
        slot = np.array([x, FRONT_Y_OUT, zf + SLOT_C_DZ])
        p_ins = (slot + PENETRATION * zt - ORIGIN) / 1000
        p_floor = (np.array([x, (BACK_Y_IN + FRONT_Y_IN) / 2, zf]) - ORIGIN) / 1000
        bins.append({"id": f"bin_r{r}_c{ci}", "row": r, "col": ci,
                     "opening": [round(float(v), 4) + 0.0 for v in p_ins],
                     "slot_centre": [round(float(v), 4) + 0.0 for v in (slot - ORIGIN) / 1000],
                     "floor": [round(float(v), 4) + 0.0 for v in p_floor]})

with open(f"{PKG}/config/bin_targets.yaml", "w") as f:
    f.write("# Bin insertion targets in the bin_rack frame (metres).\n"
            "# Frame origin: centre of base-plate underside. +Z up, +Y toward bin openings (the robot side),\n"
            "# +X along width (facing the bins, +X is to your LEFT).\n"
            "# row 0 = top row, col 0 = most negative X (your RIGHT when facing the bins).\n"
            "#\n"
            f"# Lower bins are covered by the bin above; entry is through the {SLOT_H:.1f} mm front slot\n"
            "# (front-lip top -> underside of bin above).\n"
            "#   slot_centre : centre of that slot on the bins' front face\n"
            f"#   opening     : target for the magnet face, {PENETRATION:.0f} mm past the front face along the insertion axis\n"
            "#   floor       : centre of the bin's inner floor\n"
            f"# insertion_quat (x,y,z,w): tool +Z points INTO the bin, {TILT_DEG:.0f} deg below horizontal;\n"
            "#   tool +Y horizontal along the rack, tool +X roughly up. Matches calculate_approach_pose\n"
            "#   (approach = target - retract_dist * tool_z), so retract_dist backs straight out of the slot.\n"
            "bin_rack:\n"
            f"  slot_height_m: {SLOT_H/1000:.4f}\n"
            f"  insertion_quat: {q}\n"
            "  bins:\n")
    for b in bins:
        f.write(f"    {b['id']}: {{row: {b['row']}, col: {b['col']}, opening: {b['opening']}, "
                f"slot_centre: {b['slot_centre']}, floor: {b['floor']}}}\n")

# ---- C++ header (header-only helper for manipulator.cpp) ----
arr = ",\n    ".join("{%s, %s, %s}" % tuple(f"{v:.4f}" for v in b["opening"]) for b in bins)
hdr = f'''// Auto-generated from Storage Bin Rack (Fusion). Header-only helpers to
//  (1) add the bin rack to the MoveIt planning scene as a mesh collision object, and
//  (2) get bin insertion poses expressed in your planning frame (e.g. base_link).
//
// Rack frame: origin = centre of base-plate underside, +Z up, +Y toward bin openings.
// Bin index = row * 3 + col, row 0 = top, col 0 = most negative rack X.
#pragma once

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include "geometric_shapes/shape_operations.h"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "shape_msgs/msg/mesh.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"

namespace bin_rack
{{

// Where the rack sits in the planning frame. Measure on the real cell.
struct RackPlacement
{{
  double x{{0.0}}, y{{0.0}}, z{{0.0}};  // origin of rack frame (base-plate underside centre), m
  double yaw{{0.0}};                   // rotation about planning-frame Z, rad
}};

constexpr int kNumBins = {len(bins)};

// Magnet-face targets in the rack frame (m): 12 mm inside the bin's front slot
constexpr std::array<std::array<double, 3>, kNumBins> kOpening{{{{
    {arr}
}}}};

// Insertion orientation in the rack frame: tool +Z into the bin, 10 deg below horizontal,
// tool +Y along the rack width. Lower bins are only reachable through the 35 mm front slot.
constexpr std::array<double, 4> kInsertQuat{{{q[0]}, {q[1]}, {q[2]}, {q[3]}}};  // x, y, z, w

inline tf2::Transform rack_tf(const RackPlacement & p)
{{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, p.yaw);
  return tf2::Transform(q, tf2::Vector3(p.x, p.y, p.z));
}}

// Insertion pose for bin `index`, offset `above_m` back along the insertion axis
// (0 = at the target). Feed straight into the Manipulate action as target_pose.
inline geometry_msgs::msg::PoseStamped bin_target(
  int index, const RackPlacement & placement,
  const std::string & frame_id = "base_link", double above_m = 0.0)
{{
  if (index < 0 || index >= kNumBins) {{
    throw std::out_of_range("bin_rack::bin_target index out of range");
  }}
  const auto & o = kOpening[index];
  tf2::Quaternion q_local(kInsertQuat[0], kInsertQuat[1], kInsertQuat[2], kInsertQuat[3]);
  tf2::Vector3 z_axis = tf2::quatRotate(q_local, tf2::Vector3(0, 0, 1));
  tf2::Vector3 p_local = tf2::Vector3(o[0], o[1], o[2]) - above_m * z_axis;

  const tf2::Transform world = rack_tf(placement) * tf2::Transform(q_local, p_local);

  geometry_msgs::msg::PoseStamped out;
  out.header.frame_id = frame_id;
  out.pose.position.x = world.getOrigin().x();
  out.pose.position.y = world.getOrigin().y();
  out.pose.position.z = world.getOrigin().z();
  const tf2::Quaternion qw = world.getRotation();
  out.pose.orientation.x = qw.x();
  out.pose.orientation.y = qw.y();
  out.pose.orientation.z = qw.z();
  out.pose.orientation.w = qw.w();
  return out;
}}

// Collision object for the whole rack (panel + base + bins) from the package mesh.
inline moveit_msgs::msg::CollisionObject make_collision_object(
  const RackPlacement & placement, const std::string & frame_id = "base_link",
  const std::string & id = "bin_rack")
{{
  shapes::Mesh * m = shapes::createMeshFromResource(
    "package://{NAME}/meshes/bin_rack_collision.stl");
  if (m == nullptr) {{
    throw std::runtime_error("bin_rack: failed to load collision mesh");
  }}
  shapes::ShapeMsg shape_msg;
  shapes::constructMsgFromShape(m, shape_msg);
  delete m;

  moveit_msgs::msg::CollisionObject obj;
  obj.header.frame_id = frame_id;
  obj.id = id;
  obj.meshes.push_back(boost::get<shape_msgs::msg::Mesh>(shape_msg));

  const tf2::Transform t = rack_tf(placement);
  geometry_msgs::msg::Pose pose;
  pose.position.x = t.getOrigin().x();
  pose.position.y = t.getOrigin().y();
  pose.position.z = t.getOrigin().z();
  pose.orientation.x = t.getRotation().x();
  pose.orientation.y = t.getRotation().y();
  pose.orientation.z = t.getRotation().z();
  pose.orientation.w = t.getRotation().w();
  obj.mesh_poses.push_back(pose);
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  return obj;
}}

}}  // namespace bin_rack
'''
open(f"{PKG}/include/{NAME}/bin_rack_scene.hpp", "w").write(hdr)

print("origin (CAD mm):", ORIGIN.round(2), "tilt", round(tilt_deg, 2), "quat", q)
print("collision extents m:", M.extents.round(4), "bounds", M.bounds.round(4).tolist())
