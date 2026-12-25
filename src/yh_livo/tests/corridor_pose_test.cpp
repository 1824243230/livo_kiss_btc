// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_pose.h"
#include "inertial_offset.h"
#include <iostream>
#include <limits>

#define CHECK(x) do { if (!(x)) { std::cerr << "Failed at " << __LINE__ << ": " #x << '\n'; return 1; } } while (0)

int main() {
  using Eigen::Isometry3d;
  using Eigen::Vector3d;
  using yh_livo::CorridorPoseField;
  Isometry3d pose=Isometry3d::Identity(), change=pose, out=pose;
  change.linear()=Eigen::AngleAxisd(.55,Vector3d::UnitZ()).toRotationMatrix();
  change.translation()=Vector3d(1.,3.,4.);
  CorridorPoseField field;
  // A constant frame change must be recovered exactly, with no motion lag.
  for(int i=0;i<100;++i) {
    pose.translation()=Vector3d(i*.13,1.,.15*i);
    pose.linear()=Eigen::AngleAxisd(i*.014,Vector3d::UnitY()).toRotationMatrix();
    CHECK(field.update(pose,change*pose,out));
    CHECK(out.isApprox(change*pose,1e-10));
  }
  const auto n=field.size();
  for(int i=0;i<50;++i) CHECK(field.update(pose,change*pose,out));
  CHECK(field.size()==n);
  Isometry3d bad=pose;
  bad.translation().x()=std::numeric_limits<double>::quiet_NaN();
  CHECK(!field.update(bad,pose,out));
  CHECK(!field.update(pose,bad,out));
  CHECK(field.size()==n && out.isApprox(change*pose,1e-10));

  // A conflicting revisit should borrow history, but unrelated positions
  // and large changes in coordinate frame must not contaminate it.
  CorridorPoseField revisit;
  pose.setIdentity();
  CHECK(revisit.update(pose,pose,out));
  pose.translation().x()=20.;
  CHECK(revisit.update(pose,pose,out));
  pose.setIdentity();
  Isometry3d candidate=pose;
  candidate.translation().x()=1.;
  CHECK(revisit.update(pose,candidate,out));
  CHECK(out.translation().x()>0. && out.translation().x()<1.);
  // A correlated revisit should have less influence on the permanent map
  // than on the original independent pose diagnostic.
  CorridorPoseField persistent(CorridorPoseField::Profile::Mapping);
  CHECK(persistent.update(pose,pose,out));
  CHECK(persistent.update(pose,candidate,out));
  CHECK(out.translation().x()>0. && out.translation().x()<.13);
  CorridorPoseField boundary;
  CHECK(boundary.update(pose,pose,out));
  for(double distance : {3.999,4.001}) {
    candidate.translation().x()=distance;
    CHECK(boundary.update(pose,candidate,out));
    CHECK((out.translation()-candidate.translation()).norm()<1e-4);
  }
  candidate.translation().x()=20.;
  CHECK(revisit.update(pose,candidate,out));
  CHECK(out.isApprox(candidate));
  candidate.linear()=Eigen::AngleAxisd(1.,Vector3d::UnitZ()).toRotationMatrix();
  candidate.translation().setZero();
  CHECK(revisit.update(pose,candidate,out));
  CHECK(out.isApprox(candidate));
  for(int i=0;i<4200;++i) {
    pose.translation().x()=i+10.;
    CHECK(revisit.update(pose,pose,out));
  }
  CHECK(revisit.size()<=4096);
  // Straight constant-speed travel with a small residual specific force.
  // The corridor prior rejects most of the spurious offset. A much larger
  // residual activates correction but must stay within its 3 m bound.
  using yh_livo::InertialOffset;
  for(double residual : {.01, .15}) {
    InertialOffset old, guarded(InertialOffset::Profile::Corridor);
    Isometry3d control;
    for(int i=0;i<900;++i) {
      pose.translation().x()=i*.2;
      std::vector<yh_livo::GyroSample> samples;
      for(int j=0;j<20;++j)
        samples.push_back({(20*i+j-19)*.005,Vector3d::Zero(),Vector3d(residual,0.,9.81)});
      CHECK(guarded.update(.1*i,pose,Vector3d::Zero(),samples,9.81,9.81,10.,out));
      CHECK(old.update(.1*i,pose,Vector3d::Zero(),samples,9.81,9.81,10.,control));
      CHECK((out.translation()-pose.translation()).norm()<=3.+1e-10);
    }
    const double correction = pose.translation().x()-out.translation().x();
    if(residual < .02) {
      CHECK(correction>0. && correction<.15);
      CHECK(pose.translation().x()-control.translation().x()>.8);
    } else CHECK(correction>2.9);
  }
  std::cout << "Rigid frame, revisit, conflict, validity and memory checks passed\n";
}
