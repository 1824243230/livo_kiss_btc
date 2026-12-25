// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "recovery_geometry.h"
#include "recovery_window.h"
#include "test_support.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using yh_livo::RecoveryGeometry;

yh_livo::RelativeObservation planeRow(std::uint64_t source,const Eigen::Vector3d& normal,
                                      double variance,double residual) {
  yh_livo::RelativeObservation z;
  z.source=source;
  z.current=Eigen::MatrixXd::Zero(1,6);
  z.current.rightCols(3)=normal.transpose();
  z.noise=Eigen::MatrixXd::Constant(1,1,variance);
  z.residual=Eigen::VectorXd::Constant(1,residual);
  return z;
}

void MarginalGainEndWall() {
  using namespace Eigen;
  const MatrixXd I=MatrixXd::Identity(6,6);
  MatrixXd corridor=MatrixXd::Zero(6,6);
  corridor(4,4)=corridor(5,5)=9.;
  auto weak=RecoveryGeometry{}.update(corridor,I);
  REQUIRE(weak.ok && weak.dimension==1);
  REQUIRE(weak.projector.isApprox(Vector3d::UnitX()*Vector3d::UnitX().transpose(),1e-6));
  const MatrixXd base=(I+corridor).inverse();
  VectorXd dx=VectorXd::Zero(6);
  dx(4)=.09;
  dx(5)=-.06;
  const auto side=planeRow(3,Vector3d::UnitY(),.01,.05);
  const auto end=planeRow(4,Vector3d::UnitX(),.25,.5);
  yh_livo::RecoveryWindow snapshot;
  REQUIRE(snapshot.propagate(I,I,1.,2.));
  auto repeated=snapshot, independent=snapshot, both=snapshot;
  const auto a=repeated.update(base,dx,{side,side},weak.projector,false,2,2);
  REQUIRE(a.ok && a.accepted.empty() && a.dx.isApprox(dx) && a.covariance.isApprox(base));
  const auto b=independent.update(base,dx,{end},weak.projector,false,1,1);
  const auto c=both.update(base,dx,{side,end,side,end},weak.projector,false,4,1);
  REQUIRE(b.ok && c.ok && c.accepted.size()==1 && c.accepted.front()==4);
  REQUIRE(b.dx.isApprox(c.dx,1e-6) && b.covariance.isApprox(c.covariance,1e-6));
  REQUIRE(std::abs(c.dx(3)+.4)<1e-6 && std::abs(c.covariance(3,3)-.2)<1e-6);
  REQUIRE(c.dx.tail(2).isApprox(dx.tail(2)));
  REQUIRE(c.covariance.bottomRightCorner(2,2).isApprox(base.bottomRightCorner(2,2)));
  REQUIRE(std::abs(c.gain-.8)<1e-6);
  auto duplicate=snapshot;
  const auto d=duplicate.update(base,dx,{end,end},weak.projector,true,2,2);
  REQUIRE(d.ok && d.accepted==c.accepted && d.covariance.isApprox(c.covariance));
  const auto no_weak=snapshot.update(base,dx,{end},Matrix3d::Zero(),true,1,1);
  REQUIRE(no_weak.ok && no_weak.accepted.empty() && no_weak.covariance.isApprox(base));
}

void WeakSubspaceInvariance() {
  using namespace Eigen;
  const MatrixXd I=MatrixXd::Identity(6,6);
  MatrixXd floor=MatrixXd::Zero(6,6);
  floor(5,5)=8.;
  // x appears constrained until the common yaw perturbation is eliminated.
  VectorXd h=VectorXd::Zero(6);
  h(2)=2.;
  h(3)=1.;
  floor+=5.*h*h.transpose();
  const Matrix3d tangent=Matrix3d::Identity()-Vector3d::UnitZ()*Vector3d::UnitZ().transpose();
  const auto plane=RecoveryGeometry{}.update(floor,I);
  REQUIRE(plane.ok && plane.dimension==2 && plane.projector.isApprox(tangent,1e-6));
  const auto full=RecoveryGeometry{}.update(floor+5.*I,I);
  REQUIRE(full.ok && full.dimension==0 && full.projector.isZero());
  MatrixXd near=MatrixXd::Zero(6,6);
  near(3,3)=1.-1e-8;
  near(4,4)=1.+1e-8;
  near(5,5)=4.;
  const auto tied=RecoveryGeometry{}.update(near,I);
  REQUIRE(tied.ok && tied.dimension==2 && tied.projector.isApprox(tangent,1e-6));

  MatrixXd P=I;
  P(3,3)=.8;
  P(3,5)=P(5,3)=.2;
  const MatrixXd base=(P.inverse()+floor).inverse();
  const auto weak=RecoveryGeometry{}.update(floor,P);
  REQUIRE(weak.ok && weak.dimension==2 && weak.projector.isApprox(tangent,1e-6));
  std::vector<yh_livo::RelativeObservation> groups{
      planeRow(9,Vector3d::UnitX(),.05,.1),
      planeRow(4,Vector3d::UnitX(),.05,.1),
      planeRow(7,Vector3d::UnitY(),1.,-.2)};
  yh_livo::RecoveryWindow a,b;
  REQUIRE(a.propagate(P,I,1.,2.));
  const auto solved=a.update(base,VectorXd::Zero(6),groups,weak.projector,false,3,2);
  REQUIRE(solved.ok && solved.accepted==std::vector<std::uint64_t>({4,7}));
  const Matrix3d Q=AngleAxisd(.76,Vector3d(1.,2.,3.).normalized()).toRotationMatrix();
  MatrixXd T=I;
  T.topLeftCorner(3,3)=Q;
  T.bottomRightCorner(3,3)=100.*Q;
  const MatrixXd Ti=T.inverse(), transformed=T*P*T.transpose();
  const auto cm=RecoveryGeometry{}.update(Ti.transpose()*floor*Ti,transformed,200.);
  REQUIRE(cm.ok && cm.dimension==weak.dimension);
  REQUIRE((Q.transpose()*cm.projector*Q).isApprox(weak.projector,1e-6));
  REQUIRE(cm.eigenvalues.isApprox(weak.eigenvalues,1e-6));
  std::reverse(groups.begin(),groups.end());
  for (auto& z : groups) z.current=z.current*Ti;
  REQUIRE(b.propagate(transformed,I,1.,2.));
  const auto mapped=b.update(T*base*T.transpose(),VectorXd::Zero(6),groups,cm.projector,false,3,2);
  REQUIRE(mapped.ok && mapped.accepted==solved.accepted);
  REQUIRE((Ti*mapped.dx).isApprox(solved.dx,1e-6));
  REQUIRE((Ti*mapped.covariance*Ti.transpose()).isApprox(solved.covariance,1e-6));

  RecoveryGeometry hold;
  REQUIRE(hold.update(floor,I).dimension==2);
  REQUIRE(hold.update(2.*I,I).dimension==2);
  REQUIRE(hold.update(1.2*I,I).dimension==2);
  REQUIRE(hold.update(2.*I,I).dimension==2);
  REQUIRE(hold.update(2.*I,I).dimension==2);
  REQUIRE(hold.update(2.*I,I).dimension==0);
  REQUIRE(hold.update(floor,I).dimension==2);
  hold.clear();
  REQUIRE(hold.update(2.*I,I).dimension==0);
  REQUIRE(!hold.update(-floor,I).ok);
  REQUIRE(!hold.update(floor,-P).ok);
  REQUIRE(!hold.update(floor,I,std::numeric_limits<double>::infinity()).ok);
}
} // namespace
