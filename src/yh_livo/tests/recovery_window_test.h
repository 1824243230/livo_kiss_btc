// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "recovery_window.h"
#include "test_support.h"
#include <Eigen/Dense>
#include <cmath>
#include <limits>

namespace {
using yh_livo::RecoveryWindow;
using yh_livo::RelativeObservation;

RelativeObservation displacement(std::uint64_t reference, std::uint64_t source,
                                 double residual, int axes = 1) {
  RelativeObservation z;
  z.reference = reference;
  z.source = source;
  z.current = Eigen::MatrixXd::Zero(axes,6);
  z.current.rightCols(3).setIdentity();
  z.history = -z.current;
  z.noise = .03*Eigen::MatrixXd::Identity(axes,axes);
  z.residual = Eigen::VectorXd::Zero(axes);
  z.residual(0) = residual;
  return z;
}

void RetainComplementaryClones() {
  using namespace Eigen;
  const MatrixXd P = MatrixXd::Identity(19,19);
  const VectorXd zero = VectorXd::Zero(19);
  const Matrix3d I = Matrix3d::Identity();
  const Vector3d origin = Vector3d::Zero();
  RecoveryWindow fifo, joint;
  for (auto* w : {&fifo,&joint}) {
    const bool by_gain = w==&joint;
    for (int frame=1; frame<=3; ++frame) {
      REQUIRE(w->propagate(P,P,.1*frame,2.));
      // At rest with identical cloned errors a relative shift cannot
      // reduce uncertainty. A fictitious independent pose prior would.
      std::vector<RelativeObservation> obs;
      if (frame>1) obs.push_back(displacement(frame-1,frame,.1));
      const auto stationary = w->update(P,zero,obs,I,true,2,2);
      REQUIRE(stationary.ok && stationary.accepted.empty());
      REQUIRE(stationary.dx.isZero() && stationary.covariance.isApprox(P));
      REQUIRE(w->retain(frame,I,origin,frame==1 ? .8 : 0.,2,by_gain));
      REQUIRE(w->clones().size()<=2);
    }
    REQUIRE(w->clones()[0].id==(by_gain ? 1u : 2u));
    REQUIRE(w->clones()[1].id==3);
    REQUIRE(w->jointCovariance().rows()==31);
    REQUIRE(w->jointCovariance().rightCols(6).isApprox(w->jointCovariance().leftCols(6)));
  }
  REQUIRE(joint.setGain(3,.2));
  REQUIRE(joint.propagate(P,P,.4,2.));
  REQUIRE(joint.update(P,zero,{},I,true,1,1).ok);
  REQUIRE(!joint.retain(4,I,origin,0.,2,true));
  REQUIRE(joint.clones().front().id==1 && joint.clones().back().id==3);
  auto turn=joint;
  REQUIRE(turn.setGain(3,.4));
  REQUIRE(turn.updateVisibility(1,false));
  REQUIRE(turn.clones().front().gain>0.);
  REQUIRE(turn.updateVisibility(1,true));
  REQUIRE(turn.retain(4,I,origin,0.,2,true));
  REQUIRE(turn.clones().front().id==3 && turn.clones().back().id==4);
  REQUIRE(joint.propagate(P,P,2.2,2.));
  REQUIRE(joint.clones().size()==1 && joint.clones()[0].id==3);
  REQUIRE(joint.drop(3) && joint.clones().empty());
  REQUIRE(joint.jointCovariance().isApprox(P));
  REQUIRE(!fifo.propagate(P,P,.2,2.) && fifo.clones().empty());

  // Process uncertainty in relative displacement is .02. The innovation
  // covariance is .05, despite the large common-mode absolute uncertainty.
  RecoveryWindow trial;
  REQUIRE(trial.propagate(P,P,1.,2.));
  REQUIRE(trial.update(P,zero,{},I,false,1,1).ok);
  REQUIRE(trial.retain(7,I,origin,0.,2,false));
  const MatrixXd predicted = 1.02*P;
  REQUIRE(trial.propagate(predicted,P,1.1,2.));
  auto plane = trial, rank_two = trial, projected = trial;
  auto z = displacement(7,41,std::sqrt(.05*7.));
  const auto v = plane.update(predicted,zero,{z},I,false,1,1);
  REQUIRE(v.ok && v.accepted.size()==1 && v.dx(3)<0.);
  const auto i = trial.update(predicted,zero,{z},I,true,1,1);
  REQUIRE(i.ok && i.conflicts==1 && i.accepted.empty());
  REQUIRE(i.covariance.isApprox(predicted) && i.dx.isZero());
  REQUIRE(std::abs(i.innovation-7.)<1e-8);
  z = displacement(7,41,z.residual(0),2);
  const auto both = rank_two.update(predicted,zero,{z},I,true,1,1);
  REQUIRE(both.ok && both.accepted.size()==1 && both.dx.isApprox(v.dx));
  const Matrix3d x_only = Vector3d::UnitX()*Vector3d::UnitX().transpose();
  const auto one = projected.update(predicted,zero,{z},x_only,true,1,1);
  REQUIRE(one.ok && one.conflicts==1 && one.accepted.empty());
}

void RecoveryAtomicUpdate() {
  using namespace Eigen;
  const int n = 19;
  const MatrixXd P = MatrixXd::Identity(n,n);
  const Matrix3d I = Matrix3d::Identity();
  const VectorXd zero = VectorXd::Zero(n);
  const Matrix3d turn = AngleAxisd(.7,Vector3d::UnitZ()).toRotationMatrix();
  RecoveryWindow snapshot;
  REQUIRE(snapshot.propagate(P,P,1.,2.));
  REQUIRE(snapshot.update(P,zero,{},I,false,1,1).ok);
  REQUIRE(snapshot.retain(1,turn,Vector3d::Zero(),0.,2,false));

  MatrixXd F = P;
  F.topLeftCorner(3,3) = turn;
  F.block(3,7,3,3) = .4*turn;
  F(3,10) = -.2;
  F(4,3) = .2;
  const MatrixXd predicted = F*P*F.transpose()+.03*P;
  REQUIRE(snapshot.propagate(predicted,F,1.5,2.));
  MatrixXd prior(n+6,n+6);
  prior << predicted,F.leftCols(6),F.leftCols(6).transpose(),MatrixXd::Identity(6,6);
  REQUIRE(snapshot.jointCovariance().isApprox(prior,1e-10));

  // Independent batch oracle. Combine all three rows in one innovation
  // system, including one conventional constraint on the current pose.
  RelativeObservation z = displacement(1,100,.2,2);
  z.current(0,0)=.4;
  z.history(1,2)=.2;
  z.noise(0,1)=z.noise(1,0)=.01;
  MatrixXd H = MatrixXd::Zero(3,n+6), R = MatrixXd::Zero(3,3);
  H(0,1)=.2; H(0,3)=1.;
  H.block(1,0,2,6)=z.current;
  H.bottomRightCorner(2,6)=z.history;
  R(0,0)=.1; R.bottomRightCorner(2,2)=z.noise;
  const Vector3d residual(-.1,.2,0.);
  const MatrixXd K=prior*H.transpose()*(H*prior*H.transpose()+R).inverse();
  const MatrixXd expected=prior-K*H*prior;
  const VectorXd mean=-K*residual;
  const MatrixXd h=H.topLeftCorner(1,n);
  const MatrixXd k=predicted*h.transpose()/((h*predicted*h.transpose())(0,0)+R(0,0));
  const MatrixXd base=predicted-k*h*predicted;
  const VectorXd base_dx=-k*residual(0);
  auto trial=snapshot;
  auto bad=z;
  bad.source=101;
  bad.residual(0)=std::numeric_limits<double>::quiet_NaN();
  REQUIRE(!trial.update(base,base_dx,{z,bad},I,false,2,2).ok);
  REQUIRE(trial.jointCovariance().isApprox(prior,1e-10));
  REQUIRE(!trial.update(-base,base_dx,{},I,false,2,2).ok);
  const auto u=trial.update(base,base_dx,{z,z,bad},I,false,2,2);
  REQUIRE(u.ok && u.accepted.size()==1 && u.accepted.front()==z.source);
  REQUIRE(u.dx.isApprox(mean.head(n),1e-6));
  REQUIRE(u.covariance.isApprox(expected.topLeftCorner(n,n),1e-6));
  REQUIRE(trial.jointCovariance().isApprox(expected,1e-6));
  REQUIRE(trial.clones()[0].position.isApprox(mean.tail(3),1e-6));
  REQUIRE(snapshot.clones()[0].position.isZero());
  REQUIRE(!trial.update(base,base_dx,{z},I,false,1,1).ok);
  REQUIRE(trial.retain(2,I,Vector3d::Zero(),0.,2,true));
  REQUIRE(trial.propagate(u.covariance,P,1.6,2.));
  auto replay=trial.update(u.covariance,zero,{z},I,true,1,1);
  REQUIRE(replay.ok && replay.accepted.empty() && replay.covariance.isApprox(u.covariance));
  REQUIRE(trial.drop(1));
  REQUIRE(trial.jointCovariance().topRightCorner(n,6).isApprox(u.covariance.leftCols(6)));
  REQUIRE(!trial.propagate(u.covariance,2.*P,1.7,2.));
  REQUIRE(trial.clones().empty());

  // Ties consume only one source under a one-group budget. The one
  // remaining independent source has positive, diminished conditional gain.
  auto other=z;
  other.source=102;
  const auto limited=snapshot.update(base,base_dx,{other,z},I,false,2,1);
  REQUIRE(limited.ok && limited.accepted.size()==1 && limited.accepted.front()==100);
  REQUIRE(limited.remaining_gain.at(1)>0. && limited.remaining_gain.at(1)<limited.gain);
}
} // namespace
namespace {
void LaserWindowPosterior() {
  using namespace Eigen;
  RecoveryWindow w;
  MatrixXd P=MatrixXd::Identity(19,19);
  VectorXd zero=VectorXd::Zero(19);
  Matrix3d weak=Matrix3d::Zero();weak(0,0)=1.;
  REQUIRE(w.propagate(P,P,1.,2.));
  REQUIRE(w.update(P,zero,{},weak,true,128,24,false).ok);
  REQUIRE(w.retain(42,Matrix3d::Identity(),Vector3d::Zero(),0.,5,false));
  auto copy=w;
  MatrixXd F=P; F(3,6)=.1;
  MatrixXd next=F*P*F.transpose()+.01*P;
  REQUIRE(copy.propagate(next,F,1.1,2.));
  auto z=displacement(42,11,.01);z.kind=1;
  auto r=copy.update(next,zero,{z},weak,true,128,24,false);
  REQUIRE(r.ok && r.accepted.size()==1 && r.visual_gain==0.);
  REQUIRE(std::abs(r.dx[3]+.004)<1e-9 && std::abs(r.dx[6]+.02)<1e-9);
  REQUIRE(std::abs(r.laser_gain-.008)<1e-9 && r.structure_gain==r.laser_gain);
  REQUIRE(w.jointCovariance()(3,3)==1.);
  REQUIRE(w.propagate(next,F,3.1,2.) && w.clones().empty());
}
void IndependentLaserSources() {
  using namespace Eigen;
  MatrixXd P=MatrixXd::Identity(19,19);
  const VectorXd zero=VectorXd::Zero(19);
  Matrix3d weak=Matrix3d::Zero(); weak(0,0)=1.;
  RecoveryWindow w;
  REQUIRE(w.propagate(P,P,1.,2.));
  REQUIRE(w.update(P,zero,{},weak,true,128,24,false).ok);
  REQUIRE(w.retain(4,Matrix3d::Identity(),Vector3d::Zero(),0.,5,false));
  REQUIRE(w.propagate(1.1*P,P,1.1,2.));
  std::vector<RelativeObservation> obs;
  for(int i=1;i<=40;++i) {
    auto z=displacement(4,i,.001);z.kind=i>20?2:1;obs.push_back(z);obs.push_back(z);
  }
  auto r=w.update(1.1*P,zero,obs,weak,true,128,24,false);
  REQUIRE(r.ok && r.accepted.size()==24 && r.visual_gain==0.);
  REQUIRE(std::count_if(r.accepted.begin(),r.accepted.end(),[](auto id){return id<=20;})==12);
  REQUIRE(std::abs(r.laser_gain-r.structure_gain-r.intensity_gain)<1.e-10);
}
}
