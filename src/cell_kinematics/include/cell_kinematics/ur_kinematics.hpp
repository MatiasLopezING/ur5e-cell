#pragma once
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace cell_kinematics
{

/// One row of a standard Denavit-Hartenberg table: the joint variable is theta.
struct DhRow
{
  double d;      ///< link offset along z_{i-1}, in metres
  double a;      ///< link length along x_i, in metres
  double alpha;  ///< link twist about x_i, in radians
};

using JointVector = std::array<double, 6>;
using Transform = std::array<double, 16>;              ///< row-major 4x4
using Jacobian = std::array<std::array<double, 6>, 6>; ///< [cartesian dof][joint]

/// Denavit-Hartenberg table of the UR5e, derived from the official
/// kinematic parameters shipped in
/// Universal_Robots_ROS2_Description/config/ur5e/default_kinematics.yaml.
constexpr std::array<DhRow, 6> kUr5eDh{{
  {0.1625,  0.0,     M_PI_2},
  {0.0,    -0.425,   0.0},
  {0.0,    -0.3922,  0.0},
  {0.1333,  0.0,     M_PI_2},
  {0.0997,  0.0,    -M_PI_2},
  {0.0996,  0.0,     0.0},
}};

/// The arm's joints in kinematic order, base to tool. This is NOT the order
/// joint_state_broadcaster publishes them in, which is why reorderJoints exists.
extern const std::array<const char *, 6> kUr5eJointNames;

Transform forwardKinematics(const std::array<DhRow, 6> & dh, const JointVector & q);
Jacobian geometricJacobian(const std::array<DhRow, 6> & dh, const JointVector & q);

/// Pull the six arm joints out of a sensor_msgs/JointState-style pair of
/// parallel name and position arrays and put them in kinematic order.
/// Returns false, leaving `out` untouched, if any joint is missing or if the
/// two arrays disagree in length. `prefix` matches the URDF's tf_prefix.
bool reorderJoints(
  const std::vector<std::string> & names,
  const std::vector<double> & positions,
  const std::string & prefix,
  JointVector & out);

}  // namespace cell_kinematics
