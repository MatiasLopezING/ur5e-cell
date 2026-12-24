#pragma once
#include "cell_kinematics/ur_kinematics.hpp"
#include <array>

namespace cell_kinematics
{

/// Singular values of the Jacobian, sorted from largest to smallest.
/// Obtained from the eigenvalues of J J^T with a cyclic Jacobi rotation sweep,
/// which is accurate and needs no external linear-algebra dependency.
std::array<double, 6> singularValues(const Jacobian & j);

/// Determinant of the (square, 6x6) Jacobian, by LU with partial pivoting.
double determinant(const Jacobian & j);

/// Yoshikawa's manipulability measure, w = sqrt(det(J J^T)).
/// It is the volume of the velocity ellipsoid: zero exactly at a singularity.
/// Invariant to how the base frame is oriented, so it is a property of the
/// configuration and not of the frame it is measured in.
double yoshikawa(const Jacobian & j);

/// sigma_max / sigma_min. Reports how far from a sphere the velocity ellipsoid
/// is, which is what actually bites: a large value means some Cartesian
/// direction costs enormous joint speed. Infinite at a singularity.
double conditionNumber(const Jacobian & j);

}  // namespace cell_kinematics
