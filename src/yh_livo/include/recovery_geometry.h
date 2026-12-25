// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Core>
#include <array>

namespace yh_livo {

struct WeakSubspace {
  bool ok = false;
  int dimension = 0;
  Eigen::Matrix3d projector = Eigen::Matrix3d::Zero(); // World translation tangent.
  Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero();
};

class RecoveryGeometry {
public:
  // Use the confidence-filtered LiDAR-only form in the propagated pose
  // tangent. Evaluate once per event on a copy and commit with the state.
  WeakSubspace update(const Eigen::Matrix<double,6,6>& lidar_information,
                      const Eigen::Matrix<double,6,6>& pose_covariance,
                      double reference_length = 2., double weak_threshold = 1.,
                      double release_threshold = 1.5, int release_frames = 3);
  void clear() { *this=RecoveryGeometry{}; }

private:
  int dimension_ = 0;
  std::array<int,3> trusted_{};
  Eigen::Matrix3d projector_ = Eigen::Matrix3d::Zero();
};

} // namespace yh_livo
