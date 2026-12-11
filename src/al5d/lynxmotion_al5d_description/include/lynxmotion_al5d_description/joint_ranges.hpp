#pragma once

#include <array>

namespace lynxmotion_al5d
{

struct JointRange
{
  const char * name;
  double low;
  double high;
};

/// The six commanded joints, in command order, and the values that may be commanded: the limits of
/// urdf/lynxmotion_al5d_pltw.xacro, 0.001 rad (Gripper: 0.05 mm) inside. In Gazebo a joint exactly
/// on its limit can stay stuck there, whatever is commanded afterwards.
inline const std::array<JointRange, 6> & commandedJoints()
{
  static const std::array<JointRange, 6> joints = {{
    {"Joint1", -1.5698, 1.5698},
    {"Joint2", 0.001, 3.1406},
    {"Joint3", -2.8788, -0.001},
    {"Joint4", -1.5698, 1.5698},
    {"Joint5", -1.5698, 1.5698},
    {"Gripper", 0.00705, 0.0317},
  }};
  return joints;
}

}  // namespace lynxmotion_al5d
