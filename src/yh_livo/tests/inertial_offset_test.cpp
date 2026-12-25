// SPDX-License-Identifier: GPL-2.0-only
#include "inertial_offset.h"
#include <cmath>
#include <iostream>
#include <limits>

#define CHECK(x) do { if (!(x)) { std::cerr << "Failed at " << __LINE__ << ": " #x << '\n'; return 1; } } while (0)

using Eigen::Vector3d;
using Eigen::Isometry3d;
using yh_livo::GyroSample;
using yh_livo::InertialOffset;

constexpr double gravity = 9.81;
const Vector3d bias(.015, -.025, .04);

std::vector<GyroSample> batch(int frame, const Vector3d& acc) {
  std::vector<GyroSample> v;
  for (int j=1; j<=20; ++j)
    v.push_back({(20*frame+j-20)*.005, Vector3d::Zero(), acc});
  return v;
}

int main() {
  // Constant world acceleration, nonzero initial velocity, tilted sensor and
  // non-unit accelerometer scale. A physically correct path needs no offset.
  const auto tilt=Eigen::AngleAxisd(.3,Vector3d::UnitY()).toRotationMatrix();
  const Vector3d force=tilt.transpose()*Vector3d(.4,-.2,gravity);
  InertialOffset observer;
  Isometry3d input=Isometry3d::Identity(), output=Isometry3d::Identity();
  input.linear()=tilt;
  for (int k=0;k<=200;++k) {
    const double t=k*.1;
    input.translation()=Vector3d(3.+t+.2*t*t,-.1*t*t,1.);
    CHECK(observer.update(t,input,bias,batch(k,2.*(force+bias)),gravity,2.*gravity,4.,output));
    CHECK(output.isApprox(input,1e-9));
  }

  // A step error in velocity produces a bounded, direction-selective offset.
  // Stopping must freeze the output, including the two smoothing stages.
  InertialOffset x,y;
  const Vector3d still=bias+Vector3d(0.,0.,gravity);
  double last=0.;
  for (int k=0;k<=350;++k) {
    input.setIdentity();
    const double s=.15*std::min(200,k)+.06*std::max(0,std::min(200,k)-30);
    input.translation().x()=s;
    CHECK(x.update(.1*k,input,bias,batch(k,still),gravity,gravity,4.,output));
    CHECK(output.linear().isIdentity());
    const Vector3d diff=output.translation()-input.translation();
    CHECK(diff.norm()<=2. && std::abs(diff.y())+std::abs(diff.z())<1e-10);
    if(k==105) CHECK(diff.x()>.1);
    if(k>200) CHECK(std::abs(diff.x()-last)<1.e-10);
    last=diff.x();
    input.translation()=Vector3d(0.,-s,0.);
    CHECK(y.update(.1*k,input,bias,batch(k,still),gravity,gravity,4.,output));
    CHECK(std::abs(output.translation().y()+s+last)<1.e-10);
  }

  // Reject invalid updates without consuming the batch or publishing a pose.
  InertialOffset first;
  input.setIdentity();
  auto update=[&](double t,const std::vector<GyroSample>& data,double scale=gravity) {
    return first.update(t,input,bias,data,gravity,scale,4.,output);
  };
  CHECK(!update(0.,batch(0,still),0.));
  CHECK(update(0.,batch(0,still)));
  output.translation().x()=9.;
  CHECK(!update(.1,{}));
  CHECK(!update(.1,batch(2,still)));
  CHECK(!update(.1,batch(0,still)));
  auto bad=batch(1,still);
  bad.erase(bad.begin()+1,bad.begin()+10);
  CHECK(!update(.1,bad));
  bad=batch(1,still);
  bad[3].acc.x()=std::numeric_limits<double>::quiet_NaN();
  CHECK(!update(.1,bad));
  CHECK(output.translation().x()==9.);
  CHECK(update(.1,batch(1,still)));
  CHECK(output.isApprox(input));
}
