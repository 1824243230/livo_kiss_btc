// SPDX-License-Identifier: GPL-2.0-only
#include "plane_patch_warp.h"
#include <Eigen/Geometry>
#include <iostream>
#define REQUIRE(x) do { if(!(x)) { std::cerr << #x << '\n'; return 1; } } while(false)
using V2=Eigen::Vector2d;
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
struct Camera {
  V3 cam2world(const V2& p) const { return V3((p.x()-320.)/300.,(p.y()-240.)/250.,1.).normalized(); }
  V2 world2cam(const V3& p) const { return {320.+300.*p.x()/p.z(),240.+250.*p.y()/p.z()}; }
  int width() const { return 640; }
  int height() const { return 480; }
};
void FinitePlaneTangent();
int main() {
  FinitePlaneTangent();
  const Camera cam;
  std::array<V2,9> uv;
  const V3 ref(1.,-.5,5.);
  M3 R=M3::Identity();
  const auto check=[&](V3 p,V3 n) {
    return yh_livo::warpPlanePatch(cam,cam.world2cam(ref),ref,n,p,R,3.,.5,uv);
  };
  for(double dz:{-1.,0.,1.}) {
    const V3 now=ref-dz*V3::UnitZ();
    REQUIRE(check(now,V3::UnitZ()));
    REQUIRE((uv[0]-cam.world2cam(now)).norm()<1.e-10);
    REQUIRE((uv[1]-uv[0]-V2(3.*5./now.z(),0.)).norm()<1.e-10);
    REQUIRE((uv[4]-uv[0]-V2(0.,-3.*5./now.z())).norm()<1.e-10);
    const Eigen::Matrix2d cov=yh_livo::warpedRegistrationCovariance(uv,3.);
    const double variance=.125*(1.+25./(now.z()*now.z()));
    REQUIRE(cov.isApprox(variance*Eigen::Matrix2d::Identity(),1.e-10));
  }
  R=Eigen::AngleAxisd(.2,V3(1.,1.,0.).normalized()).toRotationMatrix();
  const V3 translation(.2,-.1,-.5);
  const V3 now=R*ref+translation;
  REQUIRE(check(now,V3::UnitX()));
  const V3 wall_point=cam.cam2world(cam.world2cam(ref)+V2(3.,3.));
  REQUIRE((uv[5]-cam.world2cam(R*(wall_point/wall_point.x())+translation)).norm()<1.e-10);
  const auto forward=uv;
  REQUIRE(check(now,-V3::UnitX()));
  for(int k=0;k<9;++k) REQUIRE((uv[k]-forward[k]).norm()<1.e-10);
  REQUIRE(!check(V3(50.,0.,1.),V3::UnitX()));
  REQUIRE(!check(now,V3::Zero()));
  REQUIRE(!check(now,V3(5.,0.,-1.)));
  REQUIRE(!check(V3(0.,0.,.1),V3::UnitZ()));
  std::cout<<"plane patch projection checks passed\n";
}
