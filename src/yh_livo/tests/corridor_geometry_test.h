#pragma once
#include "corridor_geometry.h"
#include "saif.h"
#include "test_support.h"
#include <Eigen/Geometry>
namespace {
using yh_livo::CorridorGeometry;
void corridorFixture(CorridorGeometry& g,int planes, Eigen::Matrix3d R=Eigen::Matrix3d::Identity(),double scale=1.) {
  g.begin("project",true,2*scale);
  for(int d=2;d>=3-planes;--d) for(int i=-9;i<=9;++i) for(int j=-6;j<=6;++j) {
    Eigen::Vector3d p,n=Eigen::Vector3d::Unit(d);
    p[d]=2.1;p[(d+1)%3]=.61*i+.03;p[(d+2)%3]=.58*j+.04;
    Eigen::Matrix<double,6,1> h;
    h<<scale*R*p.cross(n),R*n;
    const size_t id=10000*d+(i+9)*13+j+6;
    g.add(id,p*scale,n,h);
    g.add(id,p*scale,n,h);
  }
  g.analyse();
}
void SceneAxesIndependent() {
  CorridorGeometry g;
  corridorFixture(g,0);REQUIRE(!g.result.ok);
  corridorFixture(g,1);REQUIRE(g.result.ok && g.result.dimension==2);
  corridorFixture(g,2);
  REQUIRE(g.result.ok && g.result.dimension==1 && g.result.confirmed);
  REQUIRE(g.result.projector.isApprox(Eigen::Vector3d::UnitX()*Eigen::Vector3d::UnitX().transpose(),1e-9));
  const auto base=g.result;
  auto R=Eigen::AngleAxisd(37.*M_PI/180.,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  corridorFixture(g,2,R,100.);
  REQUIRE(g.result.projector.isApprox(R*base.projector*R.transpose(),1e-9));
  REQUIRE(g.result.spectrum.isApprox(base.spectrum,1e-8));
  REQUIRE(g.result.patches==base.patches && base.patches==494);
}
void StableAxesAndRelease() {
  CorridorGeometry g;
  corridorFixture(g,2);g.commit();
  for(int i=0;i<3;++i) {
    corridorFixture(g,3);corridorFixture(g,3);
    REQUIRE(g.result.dimension==(i<2?1:0));
    g.commit();
  }
  corridorFixture(g,2);g.commit();g.reset();corridorFixture(g,3);
  REQUIRE(g.result.dimension==0);
}
void ProjectedLaserOnly() {
  using M=Eigen::Matrix<double,6,6>;
  M P=M::Identity(),B=P;B(3,3)=0.;
  PlaneSupport6 s(8);InfoForm6 visual;
  for(int i=3;i<6;++i) REQUIRE(s.add(i,{0.,0.,0.},M::Identity().col(i),.05,.0025,P));
  REQUIRE(s.project(B,P,Eigen::Matrix<double,6,1>::Zero()));
  auto f=saifObservable(s,visual,0.,P,1.,2.);
  REQUIRE(f.ok && f.physical_lidar.col(3).norm()<1e-9);
  REQUIRE(f.physical_lidar(4,4)>399.);
  visual.accumulate(M::Identity().col(3),128.,.04);
  auto both=saifObservable(s,visual,.5,P,1.,2.);
  REQUIRE(std::abs(both.Lambda_f(3,3)-64.)<1e-8 && std::abs(both.b_f[3])>1.);
}
void ProjectedNoiseAndResidual() {
  using M=Eigen::Matrix<double,6,6>;
  using V=Eigen::Matrix<double,6,1>;
  M P=.01*M::Identity();P(0,3)=P(3,0)=.003;
  V u=V::Zero();u[0]=.6;u[3]=.8;
  M B=M::Identity()-u*u.transpose();
  V h=V::Zero();h[0]=.3;h[3]=.6;h[4]=.8;
  V d=V::Constant(.01),a=B.transpose()*h,e=h-a;
  PlaneSupport6 s(10);
  for(int i=0;i<10;++i) REQUIRE(s.add(i,{.1,0.,0.},h,.02,.001,P));
  REQUIRE(s.project(B,P,d));
  double v;auto f=s.combined(v);
  double shared=e.dot(P*e),w=8./(.001+shared);
  REQUIRE(f.Lambda.isApprox(w*a*a.transpose(),1e-9));
  REQUIRE(f.b.isApprox(-w*a*(.02-e.dot(d)),1e-9));
  REQUIRE(w>8./(.001+8.*shared));
  const Eigen::MatrixXd H=Eigen::VectorXd::Ones(8)*a.transpose();
  const Eigen::MatrixXd diagonal=(.001+shared)*Eigen::MatrixXd::Identity(8,8);
  const Eigen::MatrixXd dense=.001*Eigen::MatrixXd::Identity(8,8)+shared*Eigen::MatrixXd::Ones(8,8);
  REQUIRE(f.Lambda.isApprox(H.transpose()*diagonal.ldlt().solve(H),1.e-9));
  const auto conditional=[&](const Eigen::MatrixXd& noise) -> M {
    return (P.inverse()+H.transpose()*noise.ldlt().solve(H)).inverse();
  };
  REQUIRE(a.dot(conditional(diagonal)*a)<a.dot(conditional(dense)*a));
  REQUIRE(!s.project(B,P,d));
  PlaneSupport6 invalid(1);
  REQUIRE(invalid.add(0,{0.,0.,0.},h,.02,.001,P));
  auto before=invalid.combined(v);
  B(0,0)=std::numeric_limits<double>::quiet_NaN();
  REQUIRE(!invalid.project(B,P,d));
  REQUIRE(invalid.combined(v).Lambda==before.Lambda && !invalid.projected());
}
}
