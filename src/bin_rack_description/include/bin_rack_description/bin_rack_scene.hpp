// Auto-generated from Storage Bin Rack (Fusion). Header-only helpers to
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
{

// Where the rack sits in the planning frame. Measure on the real cell.
struct RackPlacement
{
  double x{0.0}, y{0.0}, z{0.0};  // origin of rack frame (base-plate underside centre), m
  double yaw{0.0};                   // rotation about planning-frame Z, rad
};

constexpr int kNumBins = 9;

// Magnet-face targets in the rack frame (m): 12 mm inside the bin's front slot
constexpr std::array<std::array<double, 3>, kNumBins> kOpening{{
    {-0.1067, 0.0847, 0.3562},
    {0.0000, 0.0847, 0.3562},
    {0.1067, 0.0847, 0.3562},
    {-0.1067, 0.0847, 0.2952},
    {0.0000, 0.0847, 0.2952},
    {0.1067, 0.0847, 0.2952},
    {-0.1067, 0.0847, 0.2342},
    {0.0000, 0.0847, 0.2342},
    {0.1067, 0.0847, 0.2342}
}};

// Insertion orientation in the rack frame: tool +Z into the bin, 10 deg below horizontal,
// tool +Y along the rack width. Lower bins are only reachable through the 35 mm front slot.
constexpr std::array<double, 4> kInsertQuat{0.541675, 0.541675, -0.454519, 0.454519};  // x, y, z, w

inline tf2::Transform rack_tf(const RackPlacement & p)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, p.yaw);
  return tf2::Transform(q, tf2::Vector3(p.x, p.y, p.z));
}

// Insertion pose for bin `index`, offset `above_m` back along the insertion axis
// (0 = at the target). Feed straight into the Manipulate action as target_pose.
inline geometry_msgs::msg::PoseStamped bin_target(
  int index, const RackPlacement & placement,
  const std::string & frame_id = "base_link", double above_m = 0.0)
{
  if (index < 0 || index >= kNumBins) {
    throw std::out_of_range("bin_rack::bin_target index out of range");
  }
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
}

// Collision object for the whole rack (panel + base + bins) from the package mesh.
inline moveit_msgs::msg::CollisionObject make_collision_object(
  const RackPlacement & placement, const std::string & frame_id = "base_link",
  const std::string & id = "bin_rack")
{
  shapes::Mesh * m = shapes::createMeshFromResource(
    "package://bin_rack_description/meshes/bin_rack_collision.stl");
  if (m == nullptr) {
    throw std::runtime_error("bin_rack: failed to load collision mesh");
  }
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
}

}  // namespace bin_rack
