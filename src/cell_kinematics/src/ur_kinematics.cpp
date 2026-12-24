#include "cell_kinematics/ur_kinematics.hpp"

#include <algorithm>

namespace cell_kinematics
{
namespace
{

/// Standard Denavit-Hartenberg link transform:
///   A_i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
Transform linkTransform(const DhRow & row, double theta)
{
  const double ct = std::cos(theta), st = std::sin(theta);
  const double ca = std::cos(row.alpha), sa = std::sin(row.alpha);
  return Transform{
    ct, -st * ca,  st * sa, row.a * ct,
    st,  ct * ca, -ct * sa, row.a * st,
   0.0,       sa,       ca,      row.d,
   0.0,      0.0,      0.0,        1.0};
}

Transform multiply(const Transform & a, const Transform & b)
{
  Transform out{};
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      double sum = 0.0;
      for (int k = 0; k < 4; ++k) {
        sum += a[r * 4 + k] * b[k * 4 + c];
      }
      out[r * 4 + c] = sum;
    }
  }
  return out;
}

Transform identity()
{
  return Transform{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

}  // namespace

Transform forwardKinematics(const std::array<DhRow, 6> & dh, const JointVector & q)
{
  Transform t = identity();
  for (std::size_t i = 0; i < 6; ++i) {
    t = multiply(t, linkTransform(dh[i], q[i]));
  }
  return t;
}

Jacobian geometricJacobian(const std::array<DhRow, 6> & dh, const JointVector & q)
{
  // Cumulative transforms ^0 T_i, with index 0 holding the base frame.
  std::array<Transform, 7> frames{};
  frames[0] = identity();
  for (std::size_t i = 0; i < 6; ++i) {
    frames[i + 1] = multiply(frames[i], linkTransform(dh[i], q[i]));
  }

  // Tool origin in the base frame.
  const Transform & tool = frames[6];
  const double px = tool[3], py = tool[7], pz = tool[11];

  Jacobian jac{};
  for (std::size_t i = 0; i < 6; ++i) {
    // Axis and origin of joint i, expressed in the base frame.
    const Transform & f = frames[i];
    const double zx = f[2], zy = f[6], zz = f[10];
    const double ox = f[3], oy = f[7], oz = f[11];

    // Every UR joint is revolute: linear part is z_{i-1} x (p_tool - o_{i-1}).
    const double dx = px - ox, dy = py - oy, dz = pz - oz;
    jac[0][i] = zy * dz - zz * dy;
    jac[1][i] = zz * dx - zx * dz;
    jac[2][i] = zx * dy - zy * dx;
    jac[3][i] = zx;
    jac[4][i] = zy;
    jac[5][i] = zz;
  }
  return jac;
}

const std::array<const char *, 6> kUr5eJointNames{{
  "shoulder_pan_joint",
  "shoulder_lift_joint",
  "elbow_joint",
  "wrist_1_joint",
  "wrist_2_joint",
  "wrist_3_joint",
}};

bool reorderJoints(
  const std::vector<std::string> & names,
  const std::vector<double> & positions,
  const std::string & prefix,
  JointVector & out)
{
  if (names.size() != positions.size()) {
    return false;
  }

  JointVector found{};
  for (std::size_t i = 0; i < 6; ++i) {
    const std::string wanted = prefix + kUr5eJointNames[i];
    const auto it = std::find(names.begin(), names.end(), wanted);
    if (it == names.end()) {
      return false;
    }
    found[i] = positions[static_cast<std::size_t>(std::distance(names.begin(), it))];
  }
  out = found;
  return true;
}

}  // namespace cell_kinematics
