// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Core>
#include <Eigen/LU>
#include <cmath>

namespace yh_livo {

// Local displacement of a single LiDAR anchor in the image. Keep both
// gradient directions, including edges whose mean gradient cancels.
struct PatchInformation {
  Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
  Eigen::Vector2d g = Eigen::Vector2d::Zero();

  void add(double gx, double gy, double residual) {
    const Eigen::Vector2d gradient(gx,gy);
    H.noalias() += gradient*gradient.transpose();
    g += gradient*residual;
  }

  // For stacked gradients G, the residual covariance is v I + G C G^T.
  // Apply the inverse in the 2D image plane, without inverting G^T G
  // (rank one on an edge) or counting the same depth error nine times.
  bool marginalize(double v, const Eigen::Matrix2d& C) {
    if (!(v>0.) || !std::isfinite(v) || !C.allFinite() || C.diagonal().minCoeff()<0. ||
        C.determinant()<0. || !(H.trace()>0.)) return false;
    const Eigen::Matrix2d system = v*Eigen::Matrix2d::Identity()+H*C;
    if (!(system.determinant()>0.)) return false;
    const Eigen::Matrix2d inverse = system.inverse();
    const Eigen::Matrix2d reduced = inverse*H;
    H = .5*(reduced+reduced.transpose());
    g = inverse*g;
    return H.allFinite() && g.allFinite();
  }
};

}  // namespace yh_livo
