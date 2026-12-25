// SPDX-License-Identifier: GPL-2.0-only
#include "recovery_geometry.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace yh_livo {
namespace {
using Matrix6=Eigen::Matrix<double,6,6>;
using Eigen::Matrix3d;
using Eigen::Vector3d;

bool tied(double a,double b,double maximum) {
  return b-a<=std::max(1e-12*std::max(1.,maximum),1e-6*a);
}

Matrix3d projector(const Matrix3d& directions,int count) {
  if (count==0) return Matrix3d::Zero();
  if (count==3) return Matrix3d::Identity();
  const Matrix3d basis=directions.householderQr().householderQ();
  return basis.leftCols(count)*basis.leftCols(count).transpose();
}
} // namespace

WeakSubspace RecoveryGeometry::update(const Matrix6& lidar,const Matrix6& prior,
    double length,double threshold,double release,int frames) {
  if (!lidar.allFinite() || !lidar.isApprox(lidar.transpose(),1e-9) ||
      !prior.allFinite() || !prior.isApprox(prior.transpose(),1e-9) ||
      !std::isfinite(length) || length<=0. || !std::isfinite(threshold) || threshold<=0. ||
      !std::isfinite(release) || release<=threshold || frames<1 ||
      Eigen::LLT<Matrix6>(prior).info()!=Eigen::Success) return {};

  // D maps dimensionless perturbations into the estimator tangent, as in
  // saifObservable. The Schur complement uses LiDAR alone. Never condition
  // its rotational null space on a motion prior to manufacture translation.
  Matrix6 D=Matrix6::Identity();
  D.bottomRightCorner<3,3>()*=length;
  const Matrix6 H=D*lidar*D;
  if (!H.allFinite()) return {};
  Eigen::SelfAdjointEigenSolver<Matrix6> full(H,Eigen::EigenvaluesOnly);
  if (full.info()!=Eigen::Success || full.eigenvalues()(0)<-1e-10*H.norm()) return {};
  Eigen::SelfAdjointEigenSolver<Matrix3d> rotation(H.topLeftCorner<3,3>());
  if (rotation.info()!=Eigen::Success) return {};
  Matrix3d schur=H.bottomRightCorner<3,3>();
  for (int i=0; i<3; ++i) {
    const double lambda=rotation.eigenvalues()(i);
    if (lambda<=1e-10*rotation.eigenvalues()(2)) continue;
    const Vector3d v=H.bottomLeftCorner<3,3>()*rotation.eigenvectors().col(i);
    schur-=v*v.transpose()/lambda;
  }
  schur=.5*(schur+schur.transpose()).eval();

  // Compare with the marginal translation covariance in the same units.
  // Map the eigenvectors back to world coordinates before orthogonalizing.
  const Matrix3d marginal=prior.bottomRightCorner<3,3>()/length/length;
  if (!marginal.allFinite()) return {};
  Eigen::LLT<Matrix3d> chol(marginal);
  if (chol.info()!=Eigen::Success) return {};
  const Matrix3d L=chol.matrixL();
  const Matrix3d relative=L.transpose()*schur*L;
  if (!relative.allFinite()) return {};
  Eigen::SelfAdjointEigenSolver<Matrix3d> eig(relative);
  if (eig.info()!=Eigen::Success || !eig.eigenvalues().allFinite() ||
      eig.eigenvalues()(0)<-1e-10*std::max(1.,H.norm()*marginal.norm())) return {};
  WeakSubspace result;
  result.eigenvalues=eig.eigenvalues().cwiseMax(0.);
  const auto& values=result.eigenvalues;
  auto trusted=trusted_;
  int immediate=0;
  for (int first=0; first<3;) {
    int end=first+1;
    while (end<3 && tied(values(first),values(end),values(2))) ++end;
    // Protect an entire cluster at the boundary. Track ordered ranks,
    // never individual eigenvector signs or arbitrary bases in a cluster.
    const bool weak=values(first)<=threshold;
    if (weak) immediate=end;
    for (int i=first; i<end; ++i) {
      if (i<dimension_ && values(first)>=release) ++trusted[i];
      else trusted[i]=0;
      if (weak || (i<dimension_ && trusted[i]<frames)) result.dimension=i+1;
    }
    first=end;
  }
  const Matrix3d directions=L*eig.eigenvectors();
  const int k=result.dimension;
  result.projector=projector(directions,k);
  if (k>immediate && k<3 && tied(values(k-1),values(k),values(2))) {
    // A recovered cluster can be perfectly isotropic during the hold.
    // Preserve the old protected plane instead of picking an arbitrary axis.
    const Matrix3d now=projector(directions,immediate);
    if (k==dimension_ && (now-projector_*now).norm()<1e-8) {
      result.projector=projector_;
    } else {
      while (result.dimension<3 && tied(values(k-1),values(result.dimension),values(2)))
        ++result.dimension;
      result.projector=projector(directions,result.dimension);
    }
  }
  if (!result.projector.allFinite()) return {};
  dimension_=result.dimension;
  projector_=result.projector;
  trusted_=trusted;
  result.ok=true;
  return result;
}

} // namespace yh_livo
