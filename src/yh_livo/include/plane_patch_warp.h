// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>

namespace yh_livo {

// Reproject the reference cross through the anchor's tangent plane. Both
// anchor positions include their camera lever arms. The offsets are frozen
// for one linearization, so the patch still has one shared image displacement.
template<class Camera>
bool warpPlanePatch(const Camera& camera, const Eigen::Vector2d& uv_ref,
                    const Eigen::Vector3d& ref, const Eigen::Vector3d& n_ref,
                    const Eigen::Vector3d& now, const Eigen::Matrix3d& R_now_ref,
                    double rho, double min_depth, std::array<Eigen::Vector2d,9>& uv) {
  static constexpr int du[9]={0,1,-1,0,0,1,-1,1,-1};
  static constexpr int dv[9]={0,0,0,1,-1,1,1,-1,-1};
  const double d=n_ref.dot(ref);
  if (!(ref.z()>=min_depth && now.z()>=min_depth && std::abs(d)>1.e-8)) return false;
  // Reject a view from the opposite side even if the normal is sign-ambiguous.
  if (!(d*(R_now_ref*n_ref).dot(now)>0.)) return false;
  for(int k=0;k<9;++k) {
    Eigen::Vector3d p=now;
    if(k) {
      const Eigen::Vector2d u=uv_ref+rho*Eigen::Vector2d(du[k],dv[k]);
      const Eigen::Vector3d ray=camera.cam2world(u);
      const double denom=n_ref.dot(ray);
      if(!(std::abs(denom)>1.e-8 && denom*d>0.)) return false;
      const Eigen::Vector3d sample=ray*(d/denom);
      if(!(sample.z()>=min_depth)) return false;
      p+=R_now_ref*(sample-ref);
    }
    if(!p.allFinite() || !(p.z()>=min_depth)) return false;
    uv[k]=camera.world2cam(p);
    if(!(uv[k].x()>=0. && uv[k].x()<camera.width()-1 &&
         uv[k].y()>=0. && uv[k].y()<camera.height()-1)) return false;
  }
  return true;
}

// Split the original half-pixel variance equally across the two images.
// In target coordinates the reference error is transformed by the local
// 2x2 image warp. An identity or pure in-plane rotation leaves 0.25 I.
inline Eigen::Matrix2d warpedRegistrationCovariance(
    const std::array<Eigen::Vector2d,9>& uv, double rho) {
  Eigen::Matrix2d A;
  A.col(0)=(uv[1]-uv[2])/(2.*rho);
  A.col(1)=(uv[3]-uv[4])/(2.*rho);
  return .125*(Eigen::Matrix2d::Identity()+A*A.transpose());
}
} // namespace yh_livo
