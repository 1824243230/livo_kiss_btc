#include "saif.h"
#include <iostream>
using V3D=Eigen::Vector3d;
#define REQUIRE(x) if(!(x)){ std::cerr << #x << " failed" << std::endl; exit(1); }
#include <random>

namespace {
using Matrix6 = Eigen::Matrix<double,6,6>;
using Vector6 = Eigen::Matrix<double,6,1>;

FusedInfo6 fixtureFusion(int surfaces,double scale=1.,bool noisy=false,
                         int copies=1,bool visual=false) {
  std::mt19937 gen(86);
  std::normal_distribution<double> noise(0, .5*M_PI/180.);
  PlaneSupport6 geometry;
  Matrix6 prior=Matrix6::Identity()*.01;
  prior.bottomRightCorner<3,3>()*=scale*scale;
  for(int layer=0;layer<surfaces;++layer)for(int j=0;j<600;++j) {
    int d=2-layer;
    V3D p(0,0,0);
    p[d]=(layer==1 && j%2)?-2.:2.;
    p[(d+1)%3]=((j%30)-14.5)*.31;
    p[(d+2)%3]=((j/30)-9.5)*.31;
    V3D n=V3D::Unit(d);
    if(noisy)for(int k=0;k<3;++k)n[k]+=noise(gen);
    n.normalize();
    Vector6 h; h << (scale*p).cross(n),n;
    for(int i=0;i<copies;++i)
      geometry.add(layer*600+j,p,h,.02*scale,std::pow(.03*scale,2),prior);
  }
  InfoForm6 v;
  if(visual)v.accumulate(Vector6::Unit(3),1000./(scale*scale),.02*scale);
  REQUIRE(geometry.supports()>0);
  return saifObservable(geometry,v,1.,prior,1.,2.*scale);
}
void DirectionalSupport() {
  auto floor=fixtureFusion(1), corridor=fixtureFusion(2), end=fixtureFusion(3);
  REQUIRE(floor.ok && corridor.ok && end.ok);
  REQUIRE(floor.geometric_rank==3);
  REQUIRE(corridor.geometric_rank==5);
  REQUIRE(end.geometric_rank==6);
  const Matrix6 P_inv=100.*Matrix6::Identity();
  auto solve=[&](const FusedInfo6& f){return solveJointUpdate<6>(f,P_inv,Vector6::Zero());};
  auto s=solve(corridor);
  REQUIRE(s.ok && s.K.allFinite());
  REQUIRE(std::abs(s.K(3,3)-.01)<1e-9 && std::abs(s.dx(3))<1e-9);
  REQUIRE(s.K(4,4)<.01 && std::abs(s.dx(4))>.01);
  for(auto f:{end,fixtureFusion(2,1.,false,1,true)}) {
    s=solve(f);
    REQUIRE(s.ok && s.K(3,3)<.01 && std::abs(s.dx(3))>.01);
  }
}
void NormalizedSupportInvariant() {
  auto weak=fixtureFusion(2,1.,true), strong=fixtureFusion(3,1.,true);
  auto dup=fixtureFusion(2,1.,true,4), cm=fixtureFusion(2,100.,true);
  REQUIRE(weak.ok && strong.ok && dup.ok && cm.ok);
  REQUIRE(weak.gate_weights[0]<strong.gate_weights[0]);
  REQUIRE(weak.Lambda_f.isApprox(dup.Lambda_f,1e-6));
  REQUIRE(weak.b_f.isApprox(dup.b_f,1e-6));
  REQUIRE(weak.geometric_rank==cm.geometric_rank);
  for(int k=0;k<6;++k)REQUIRE(std::abs(weak.gate_weights[k]-cm.gate_weights[k])<1e-6);
  Matrix6 D=Matrix6::Identity();
  D.bottomRightCorner<3,3>()*=.01;
  auto a=solveJointUpdate<6>(weak,100.*Matrix6::Identity(),Vector6::Zero());
  auto b=solveJointUpdate<6>(cm,100.*D*D,Vector6::Zero());
  REQUIRE(a.ok && b.ok);
  REQUIRE(a.dx.isApprox(D*b.dx,1e-6));
  REQUIRE(a.K.isApprox(D*b.K*D,1e-6));
}
void LongLeverArmSupport() {
  PlaneSupport6 support;
  const Matrix6 P=.01*Matrix6::Identity();
  // A long lever arm increases rotational information without changing
  // the noise seen by a translation along the corridor.
  for(int i=0;i<1200;++i) {
    const V3D p((i%60-29.5)*1.9,2.,2.);
    const V3D n=V3D::Unit(i<600?1:2);
    Vector6 h; h << p.cross(n),n;
    support.add(i,p,h,0.,.0009,P);
  }
  auto no_end=saifObservable(support,InfoForm6{},0.,P,1.,2.);
  REQUIRE(no_end.ok && no_end.Lambda_f(3,3)<1e-8);
  for(int i=0;i<8;++i) {
    const V3D p(30.,(i%4)-1.5,(i/4)-.5);
    Vector6 h; h << p.cross(V3D::UnitX()),V3D::UnitX();
    support.add(1200+i,p,h,.02,.0009,P);
  }
  auto with_end=saifObservable(support,InfoForm6{},0.,P,1.,2.);
  auto s=solveJointUpdate<6>(with_end,100.*Matrix6::Identity(),Vector6::Zero());
  REQUIRE(s.ok && s.K(3,3)<.001 && s.dx(3)<-.01);
}
} int main() {DirectionalSupport(); NormalizedSupportInvariant(); LongLeverArmSupport(); std::cout<<"All direction tests passed\\n";}
