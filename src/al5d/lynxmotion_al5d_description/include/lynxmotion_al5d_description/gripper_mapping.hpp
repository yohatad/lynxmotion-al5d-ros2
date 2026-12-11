#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

#include "lynxmotion_al5d_description/joint_ranges.hpp"

namespace lynxmotion_al5d
{

/// Geometry of the AL5D gripper, as in urdf/lynxmotion_al5d_pltw.xacro.
struct GripperGeometry
{
  double base_width{0.03175};   // opening between the fingers when fully open (m)
  double left_offset{0.0};      // left finger = right finger + offset (as the URDF mimic tag)
  double min_width{0.007};      // opening between the fingers when fully closed (m)
  double margin{0.00005};       // stay this far from the joint limits: see joint_ranges.hpp (m)
};

struct Fingers
{
  double right{0.0};
  double left{0.0};
};

/// The URDF mimic relations, evaluated here because Gazebo has no mimic support:
///   right_finger = width/2 - 0.5 * Gripper        (multiplier -0.5, offset width/2)
///   left_finger  = right_finger + left_offset
/// Everything stays just inside the URDF joint limits.
inline Fingers fingersFromGripper(double gripper, const GripperGeometry & g = GripperGeometry())
{
  const double half = g.base_width / 2.0;
  const double closed = (g.base_width - g.min_width) / 2.0 - g.margin;
  Fingers f;
  f.right = std::clamp(half - 0.5 * gripper, g.margin, closed);
  f.left = std::clamp(f.right + g.left_offset, g.margin, closed);
  return f;
}

/// Expand [Joint1..Joint5, Gripper] into the eight actuated joints
/// [Joint1..Joint5, Gripper, right_finger_joint, left_finger_joint].
/// Every value is limited to the range of its joint. Returns an empty vector when
/// `command` does not have exactly six finite values.
inline std::vector<double> expandArmCommand(
  const std::vector<double> & command, const GripperGeometry & g = GripperGeometry())
{
  if (command.size() != 6) {
    return {};
  }
  for (double v : command) {
    if (!(v == v) || v > 1e12 || v < -1e12) {  // NaN or absurd
      return {};
    }
  }
  std::vector<double> out(command.begin(), command.end());
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = std::clamp(out[i], commandedJoints()[i].low, commandedJoints()[i].high);
  }
  const Fingers f = fingersFromGripper(out[5], g);
  out.push_back(f.right);
  out.push_back(f.left);
  return out;
}

}  // namespace lynxmotion_al5d
