// SPDX-License-Identifier: GPL-2.0-only
#include "adaptive_voxel_map_v2.h"
#include <Eigen/Geometry>
#include <iostream>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(false)

int main() {
  using Vec=Eigen::Vector3d;
  const Vec c=Vec::Constant(.5);
  const Eigen::Matrix3d noise=1.e-5*Eigen::Matrix3d::Identity();
  AdaptiveVoxelConfig cfg;
  CHECK(cfg.min_plane_spread_ratio==0.);
  AdaptiveVoxelGrid legacy(cfg);
  for(double value : {-1.,1.1,std::numeric_limits<double>::quiet_NaN()}) {
    cfg.min_plane_spread_ratio=value;
    bool rejected=false;
    try { AdaptiveVoxelGrid invalid(cfg); }
    catch(const std::invalid_argument&) { rejected=true; }
    CHECK(rejected);
  }
  cfg.min_plane_spread_ratio=.05;
  AdaptiveVoxelGrid line(cfg), band(cfg), thick(cfg);
  AdaptivePlaneFit fit;
  for(int i=-12;i<=12;++i) {
    const Vec p=c+Vec(i/32.,0.,0.);
    line.addPoint(p,noise);
    legacy.addPoint(p,noise);
  }
  // A single ring meets the original thickness test but its normal is ambiguous.
  CHECK(legacy.queryPlane(c,noise,fit) && fit.shell==0 && fit.support_count==25);
  CHECK(!line.queryPlane(c,noise,fit) && !fit.valid);
  for(int i=-2;i<=2;++i) for(int j=-2;j<=2;++j)
    band.addPoint(c+Vec(i/8.,j/128.,0.),noise);
  CHECK(!band.queryPlane(c,noise,fit));

  // lambda1/lambda2 = 1/16, but (lambda1-lambda0)/lambda2 = 3/64.
  for(int i=-3;i<=3;++i) for(int y : {-1,1}) for(int z : {-1,1})
    thick.addPoint(c+Vec(i/8.,y/16.,z/32.),noise);
  CHECK(!thick.queryPlane(c,noise,fit));

  // An outer ring on either side supplies the missing in-plane extent.
  for(int i=-12;i<=12;++i) for(int side : {-1,1})
    line.addPoint(c+Vec(i/32.,side*.625,0.),noise);
  CHECK(line.queryPlane(c,noise,fit) && fit.shell==1 && fit.support_count==75);
  CHECK(std::abs(fit.normal.z())>.999999 && fit.covariance.allFinite());

  for(double angle : {0.,.83}) {
    AdaptiveVoxelGrid plane(cfg);
    const auto R=Eigen::AngleAxisd(angle,Vec(1.,2.,3.).normalized()).toRotationMatrix();
    for(int i=-2;i<=2;++i) for(int j=-2;j<=2;++j)
      plane.addPoint(c+R*Vec(i/8.,j/16.,0.),noise);
    CHECK(plane.queryPlane(c,noise,fit) && fit.valid && fit.shell==0);
    CHECK(std::abs(fit.normal.dot(R.col(2)))>.999999);
  }
  std::cout<<"plane spread tests passed\n";
}
