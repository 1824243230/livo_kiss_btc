// SPDX-License-Identifier: GPL-2.0-only
#include "inertial_refinement.h"
#include <algorithm>
#include <cmath>

namespace sa_loop {
namespace {
using Vec = Eigen::Vector3d;
struct Interval {
  double stamp, duration;
  Vec residual, impulse;
};
// Average over several gait cycles. These conservative bounds exclude
// nonoverlapping recordings, unsupported sample rates and gross outliers.
constexpr double radius = 3.;
constexpr double max_gap = .1;
constexpr double tilt_weight = .4;
constexpr double prediction_seconds = 1.;
constexpr double max_tilt = 2. * M_PI / 180.;
constexpr double max_height = .10;
}

InertialRefinement refineInertialAnchors(const std::vector<TimedPose>& poses,
    const std::vector<AccelerationSample>& imu, const std::vector<GraphNode>& anchors) {
  auto reject=[](const char* why) {
    InertialRefinement result;
    result.reason=why;
    return result;
  };
  if(anchors.empty() || poses.size()<3 || imu.size()<2 ||
     poses.back().stamp-poses.front().stamp<4*radius) return reject("insufficient data");
  for(size_t i=0;i<poses.size();++i) {
    const double dt=i ? poses[i].stamp-poses[i-1].stamp : max_gap;
    if(!std::isfinite(poses[i].stamp) || !validPose(poses[i].pose) || dt<=0 || dt>max_gap)
      return reject("invalid trajectory or gap");
  }
  if(imu.front().stamp>poses.front().stamp+max_gap || imu.back().stamp<poses.back().stamp-max_gap)
    return reject("auxiliary IMU coverage");

  // Interpolate orientation at each auxiliary IMU timestamp before integrating
  // the force. This retains the rotation during each camera interval.
  std::vector<Vec> integral(poses.size(),Vec::Zero());
  Vec sum=Vec::Zero(),last=Vec::Zero();
  size_t right=1,next_frame=1;
  bool started=false;
  double previous=0;
  for(const auto& m:imu) {
    if(!std::isfinite(m.stamp) || !m.force.allFinite() || m.force.norm()>80.)
      return reject("invalid auxiliary IMU measurement");
    if(m.stamp<poses.front().stamp || m.stamp>poses.back().stamp) continue;
    if(started && (m.stamp<=previous || m.stamp-previous>max_gap))
      return reject("auxiliary IMU time discontinuity");
    if(!started && m.stamp-poses.front().stamp>max_gap) return reject("missing initial IMU samples");
    while(right+1<poses.size() && poses[right].stamp<m.stamp) ++right;
    const auto& a=poses[right-1];
    const auto& b=poses[right];
    const double alpha=(m.stamp-a.stamp)/(b.stamp-a.stamp);
    const Vec force=Eigen::Quaterniond(a.pose.linear()).slerp(alpha,Eigen::Quaterniond(b.pose.linear()))*m.force;
    if(started) {
      const double dt=m.stamp-previous;
      sum+=.5*dt*(last+force);
    }
    // At most one primary interval is normally crossed, but allow several.
    while(next_frame<poses.size() && poses[next_frame].stamp<=m.stamp) {
      const double back=m.stamp-poses[next_frame].stamp;
      integral[next_frame]=sum-back*force;
      if(started) integral[next_frame]+=.5*back*back/(m.stamp-previous)*(force-last);
      ++next_frame;
    }
    started=true;
    previous=m.stamp;
    last=force;
  }
  if(!started || poses.back().stamp-previous>max_gap) return reject("missing final IMU samples");
  // Exclude derivative endpoints and initialization transients. The change in
  // estimated velocity removes real linear acceleration from the tilt signal.
  auto velocity=[&](size_t i)->Vec {
    return (poses[i+1].pose.translation()-poses[i-1].pose.translation())/
           (poses[i+1].stamp-poses[i-1].stamp);
  };
  std::vector<Interval> intervals;
  Vec total=Vec::Zero(),impulse=Vec::Zero();
  double duration=0.;
  for(size_t i=2;i+1<poses.size();++i) {
    const double stamp=.5*(poses[i-1].stamp+poses[i].stamp);
    const double edge=std::min(stamp-poses.front().stamp,poses.back().stamp-stamp);
    if(edge<1.) continue;
    const double dt=poses[i].stamp-poses[i-1].stamp;
    const Vec measured=integral[i]-integral[i-1];
    const Vec delta=measured-(velocity(i)-velocity(i-1));
    intervals.push_back({stamp,dt,delta,measured});
    if(edge>=2.) {total+=delta; impulse+=measured; duration+=dt;}
  }
  if(duration<radius || !total.allFinite() || std::abs(total.norm()/duration-9.81)>.75)
    return reject("unreliable auxiliary gravity");
  const Vec reference=total/duration;
  const Vec up=reference.normalized();
  InertialRefinement result;
  result.gravity=-9.81*up;
  for(const auto& node:anchors) {
    if(!std::isfinite(node.stamp) || !validPose(node.optimized)) return reject("invalid graph anchor");
    auto it=std::lower_bound(intervals.begin(),intervals.end(),node.stamp-radius,
        [](const Interval& interval,double t){return interval.stamp<t;});
    Vec local=Vec::Zero(),measured=Vec::Zero();
    double weight=0.;
    for(;it!=intervals.end() && it->stamp<node.stamp+radius;++it) {
      const double w=1.-std::abs(it->stamp-node.stamp)/radius;
      local+=w*it->residual;
      measured+=w*it->impulse;
      weight+=w*it->duration;
    }
    if(weight<.5) return reject("insufficient anchor support");
    local/=weight;
    if(!local.allFinite() || (local-reference).norm()>1.) return reject("inconsistent auxiliary IMU");
    // A complementary tilt update leaves yaw unobserved. A short acceleration
    // prediction corrects only the height and never accumulates long-term drift.
    const Vec rotation=tilt_weight*local.cross(up)/reference.norm();
    // A height error in the trajectory itself also contaminates its second
    // derivative. Do not turn that into a reinforcing correction. Require
    // independent, same-sign support from the auxiliary accelerometer.
    const double vertical=(local-reference).dot(up);
    const double sensed=(measured/weight-impulse/duration).dot(up);
    const double supported=std::clamp(vertical,std::min(0.,sensed),std::max(0.,sensed));
    const double height=.5*prediction_seconds*prediction_seconds*supported;
    Pose corrected=node.optimized;
    if(rotation.norm()>1e-10)
      corrected.linear()=Eigen::AngleAxisd(std::min(max_tilt,rotation.norm()),rotation.normalized())*
                         node.optimized.linear();
    corrected.translation()+=std::clamp(height,-max_height,max_height)*up;
    result.anchors.push_back(corrected);
  }
  return result;
}

} // namespace sa_loop
