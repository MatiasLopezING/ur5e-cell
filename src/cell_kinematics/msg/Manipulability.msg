# How freely the tool can move in the arm's current configuration.
#
# Reported by the manipulability_node from the measured joint positions.
# See the Theory map page of the wiki for what these numbers mean.

std_msgs/Header header

# Joint positions the figures below were computed from, in the kinematic
# order of the arm: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3.
float64[6] joint_positions

# Yoshikawa's measure, sqrt(det(J J^T)). Zero exactly at a singularity.
float64 yoshikawa

# Determinant of the 6x6 geometric Jacobian. Same magnitude as yoshikawa;
# the sign tells which branch of the inverse kinematics the arm is on.
float64 determinant

# Largest over smallest singular value of the Jacobian. Grows without bound
# as a singularity is approached, and is the figure that predicts a joint
# speed blow-up during a Cartesian move.
float64 condition_number

# True when yoshikawa has fallen below singularity_threshold.
bool near_singular

# The threshold near_singular was tested against.
float64 singularity_threshold
