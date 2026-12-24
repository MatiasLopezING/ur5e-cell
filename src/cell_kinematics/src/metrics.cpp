#include "cell_kinematics/metrics.hpp"
#include <algorithm>
#include <functional>
#include <limits>

namespace cell_kinematics
{

double determinant(const Jacobian & j)
{
  // LU decomposition with partial pivoting; the determinant is the product of
  // the pivots, with a sign flip for every row exchange.
  double m[6][6];
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      m[r][c] = j[r][c];
    }
  }

  double det = 1.0;
  for (int col = 0; col < 6; ++col) {
    int pivot = col;
    for (int r = col + 1; r < 6; ++r) {
      if (std::abs(m[r][col]) > std::abs(m[pivot][col])) {
        pivot = r;
      }
    }
    if (m[pivot][col] == 0.0) {
      return 0.0;
    }
    if (pivot != col) {
      for (int c = 0; c < 6; ++c) {
        std::swap(m[pivot][c], m[col][c]);
      }
      det = -det;
    }
    det *= m[col][col];
    for (int r = col + 1; r < 6; ++r) {
      const double factor = m[r][col] / m[col][col];
      for (int c = col; c < 6; ++c) {
        m[r][c] -= factor * m[col][c];
      }
    }
  }
  return det;
}

std::array<double, 6> singularValues(const Jacobian & j)
{
  // Build the symmetric matrix A = J J^T, whose eigenvalues are the squared
  // singular values of J.
  double a[6][6]{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      double sum = 0.0;
      for (int k = 0; k < 6; ++k) {
        sum += j[r][k] * j[c][k];
      }
      a[r][c] = sum;
    }
  }

  // Cyclic Jacobi: repeatedly zero the largest off-diagonal entry by a plane
  // rotation. A symmetric 6x6 converges in a handful of sweeps.
  for (int sweep = 0; sweep < 100; ++sweep) {
    double off = 0.0;
    for (int r = 0; r < 6; ++r) {
      for (int c = r + 1; c < 6; ++c) {
        off += a[r][c] * a[r][c];
      }
    }
    if (off < 1e-30) {
      break;
    }
    for (int p = 0; p < 5; ++p) {
      for (int q = p + 1; q < 6; ++q) {
        if (std::abs(a[p][q]) < 1e-300) {
          continue;
        }
        const double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
        const double t = (theta >= 0.0 ? 1.0 : -1.0) /
          (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double cs = 1.0 / std::sqrt(t * t + 1.0);
        const double sn = t * cs;
        for (int k = 0; k < 6; ++k) {
          const double akp = a[k][p], akq = a[k][q];
          a[k][p] = cs * akp - sn * akq;
          a[k][q] = sn * akp + cs * akq;
        }
        for (int k = 0; k < 6; ++k) {
          const double apk = a[p][k], aqk = a[q][k];
          a[p][k] = cs * apk - sn * aqk;
          a[q][k] = sn * apk + cs * aqk;
        }
      }
    }
  }

  std::array<double, 6> sv{};
  for (int i = 0; i < 6; ++i) {
    sv[i] = std::sqrt(std::max(a[i][i], 0.0));
  }
  std::sort(sv.begin(), sv.end(), std::greater<double>());
  return sv;
}

double yoshikawa(const Jacobian & j)
{
  // For a square Jacobian sqrt(det(J J^T)) == |det(J)|, and going through the
  // determinant is both cheaper and better conditioned than squaring J.
  return std::abs(determinant(j));
}

double conditionNumber(const Jacobian & j)
{
  const std::array<double, 6> sv = singularValues(j);
  if (sv[5] <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return sv[0] / sv[5];
}

}  // namespace cell_kinematics
