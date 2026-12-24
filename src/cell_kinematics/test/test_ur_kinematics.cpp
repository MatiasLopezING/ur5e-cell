// Expected values in this file were produced by an independent implementation:
// Peter Corke's Robotics Toolbox for Python (roboticstoolbox-python 1.6.0), the
// Python port of the MATLAB toolbox the course transparencies use, driven with
// the same Denavit-Hartenberg table. Both agree to within 5e-10, so these are
// cross-checks against a second implementation rather than a snapshot of our own.

#include "cell_kinematics/metrics.hpp"
#include "cell_kinematics/ur_kinematics.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using cell_kinematics::Jacobian;
using cell_kinematics::JointVector;
using cell_kinematics::Transform;
using cell_kinematics::conditionNumber;
using cell_kinematics::determinant;
using cell_kinematics::forwardKinematics;
using cell_kinematics::geometricJacobian;
using cell_kinematics::kUr5eDh;
using cell_kinematics::kUr5eJointNames;
using cell_kinematics::reorderJoints;
using cell_kinematics::yoshikawa;

namespace
{

/// The configuration gz_ros2_control starts the arm in, straight out of the
/// UR simulation's own ros2_control description.
constexpr JointVector kSimStart{{0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0}};

/// The pose this cell homes to. Chosen by searching the tool-pointing-down
/// region of the workspace for the highest manipulability; see ADR-005.
constexpr JointVector kHome{{0.0, -1.2217, 1.4835, -1.6144, -1.5708, 0.0}};

constexpr double kTol = 1e-7;

double toolX(const Transform & t) {return t[3];}
double toolY(const Transform & t) {return t[7];}
double toolZ(const Transform & t) {return t[11];}

}  // namespace

TEST(ForwardKinematics, MatchesReferenceImplementation)
{
  const Transform home = forwardKinematics(kUr5eDh, kHome);
  EXPECT_NEAR(toolX(home), -0.599982521, kTol);
  EXPECT_NEAR(toolY(home), -0.133299634, kTol);
  EXPECT_NEAR(toolZ(home), 0.341535474, kTol);

  const JointVector asymmetric{{0.3, -0.9, 1.1, -1.8, -1.5, 0.4}};
  const Transform t = forwardKinematics(kUr5eDh, asymmetric);
  EXPECT_NEAR(toolX(t), -0.676102043, kTol);
  EXPECT_NEAR(toolY(t), -0.356049669, kTol);
  EXPECT_NEAR(toolZ(t), 0.321098880, kTol);
}

TEST(ForwardKinematics, ReachIsBoundedByTheLinkLengths)
{
  // With every joint at zero the arm lies flat, so the tool is as far from the
  // shoulder axis as the two main links can place it.
  const Transform flat = forwardKinematics(kUr5eDh, JointVector{{0, 0, 0, 0, 0, 0}});
  EXPECT_NEAR(toolX(flat), -(0.425 + 0.3922), kTol);
}

TEST(Manipulability, MatchesReferenceImplementation)
{
  const Jacobian home = geometricJacobian(kUr5eDh, kHome);
  EXPECT_NEAR(yoshikawa(home), 0.103207362, kTol);
  EXPECT_NEAR(determinant(home), 0.103207362, kTol);
  EXPECT_NEAR(conditionNumber(home), 8.694384, 1e-5);

  const JointVector elbowOut{{0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0}};
  EXPECT_NEAR(yoshikawa(geometricJacobian(kUr5eDh, elbowOut)), 0.081992091, kTol);
}

TEST(Manipulability, EqualsTheAbsoluteDeterminantForASquareJacobian)
{
  const JointVector q{{0.3, -0.9, 1.1, -1.8, -1.5, 0.4}};
  const Jacobian j = geometricJacobian(kUr5eDh, q);
  EXPECT_NEAR(yoshikawa(j), std::abs(determinant(j)), 1e-12);
}

// The finding that put this package in the project: the configuration the
// simulation boots into has a rank-deficient Jacobian. Keep it pinned, so that
// if a future change to the bring-up quietly homes somewhere else, the reason
// this package exists is still on the record.
TEST(Singularities, TheSimulationStartPoseIsSingular)
{
  const Jacobian j = geometricJacobian(kUr5eDh, kSimStart);
  EXPECT_NEAR(yoshikawa(j), 0.0, 1e-12);
  EXPECT_GT(conditionNumber(j), 1e8);
}

TEST(Singularities, TheHomePoseIsComfortablyAwayFromOne)
{
  const Jacobian j = geometricJacobian(kUr5eDh, kHome);
  EXPECT_GT(yoshikawa(j), 0.09);
  EXPECT_LT(conditionNumber(j), 20.0);
}

// Course material, Introduccion a la Robotica, class 15: on a six-axis arm a
// wrist singularity is the configuration where axes 4 and 6 line up, which
// happens when axis 5 -- wrist_2 on a UR -- sits at zero. Rotating wrist_2 away
// and changing nothing else must restore full rank.
TEST(Singularities, WristSingularityDependsOnlyOnWristTwo)
{
  JointVector aligned{{0.0, -1.2, 1.2, -1.5708, 0.0, 0.0}};
  EXPECT_NEAR(yoshikawa(geometricJacobian(kUr5eDh, aligned)), 0.0, 1e-12);

  JointVector rotated = aligned;
  rotated[4] = -1.5708;
  EXPECT_GT(yoshikawa(geometricJacobian(kUr5eDh, rotated)), 0.09);
}

TEST(Singularities, ElbowSingularityWhenTheArmIsStraight)
{
  const JointVector straight{{0.0, -1.5708, 0.0, 0.0, -1.5708, 0.0}};
  EXPECT_NEAR(yoshikawa(geometricJacobian(kUr5eDh, straight)), 0.0, 1e-12);
}

TEST(ReorderJoints, PutsAScrambledJointStateIntoKinematicOrder)
{
  // joint_state_broadcaster does not promise kinematic order, so the node has
  // to match on names. Alphabetical order puts elbow_joint first.
  const std::vector<std::string> names{
    "elbow_joint", "shoulder_lift_joint", "shoulder_pan_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  const std::vector<double> positions{1.4835, -1.2217, 0.0, -1.6144, -1.5708, 0.0};

  JointVector q{};
  ASSERT_TRUE(reorderJoints(names, positions, "", q));
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(q[i], kHome[i], 1e-12) << "joint " << kUr5eJointNames[i];
  }
}

TEST(ReorderJoints, HonoursATfPrefix)
{
  const std::vector<std::string> names{
    "left_shoulder_pan_joint", "left_shoulder_lift_joint", "left_elbow_joint",
    "left_wrist_1_joint", "left_wrist_2_joint", "left_wrist_3_joint"};
  const std::vector<double> positions{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};

  JointVector q{};
  ASSERT_TRUE(reorderJoints(names, positions, "left_", q));
  EXPECT_NEAR(q[0], 0.1, 1e-12);
  EXPECT_NEAR(q[2], 0.3, 1e-12);

  JointVector unprefixed{};
  EXPECT_FALSE(reorderJoints(names, positions, "", unprefixed));
}

TEST(ReorderJoints, RefusesIncompleteOrMalformedInput)
{
  const std::vector<std::string> gripperOnly{"finger_joint"};
  const std::vector<double> onePosition{0.0};
  JointVector q{};
  EXPECT_FALSE(reorderJoints(gripperOnly, onePosition, "", q));

  const std::vector<std::string> allSix{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  EXPECT_FALSE(reorderJoints(allSix, std::vector<double>{0.0, 0.0}, "", q));
}

TEST(ReorderJoints, LeavesTheOutputUntouchedWhenItFails)
{
  JointVector q{{9, 9, 9, 9, 9, 9}};
  EXPECT_FALSE(reorderJoints({"finger_joint"}, {0.0}, "", q));
  EXPECT_NEAR(q[0], 9.0, 1e-12);
}
