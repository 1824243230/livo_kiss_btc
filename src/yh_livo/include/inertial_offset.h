// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "gyro_heading.h"
#include <Eigen/Eigenvalues>
#include <algorithm>

namespace yh_livo {

// Causal approximation to the low-frequency part of the offline velocity
// smoother. Inputs are *uncorrected* gyro-heading poses in a Z-up frame.
// Do not feed this correlated offset back as an independent local measurement.
class InertialOffset {
 public:
  enum class Profile { Standard, Corridor };
  explicit InertialOffset(Profile profile = Profile::Standard) : profile_(profile) {}

  bool update(double t, const Eigen::Isometry3d& pose, const Eigen::Vector3d& bias,
              const std::vector<GyroSample>& samples, double gravity, double acc_norm,
              double tau, Eigen::Isometry3d& out) {
    if (samples.empty() || !std::isfinite(t) || !bias.allFinite() ||
        !pose.matrix().allFinite() || !pose.linear().isUnitary(1e-6) ||
        pose.linear().determinant() <= 0. ||
        !(gravity > 0. && acc_norm > 0. && tau > 0.) ||
        !std::isfinite(gravity + acc_norm + tau)) return false;
    if (initialized_ && (!(t > time_) || t - time_ > .2 ||
                         samples.front().stamp <= time_ ||
                         samples.front().stamp - last_.stamp > max_gap_)) return false;
    for (size_t i = 0; i < samples.size(); ++i) {
      const auto& s = samples[i];
      if (!std::isfinite(s.stamp) || !s.acc.allFinite() || s.stamp > t ||
          (i && (s.stamp <= samples[i-1].stamp || s.stamp - samples[i-1].stamp > max_gap_)))
        return false;
    }
    if (t - samples.back().stamp > max_gap_) return false;

    InertialOffset next = *this;
    if (initialized_ && !next.advance(t,pose,bias,samples,gravity,gravity/acc_norm,tau))
      return false;
    next.time_ = t;
    next.pose_ = pose;
    next.bias_ = bias;
    next.last_ = samples.back();
    next.initialized_ = true;
    *this = next;
    out = pose;
    out.translation() += offset_;
    return true;
  }

 private:
  using V3 = Eigen::Vector3d;
  static constexpr double max_gap_ = .020001;
  static constexpr double speed_scale_sq_ = .5 * .5;  // (m/s)^2
  Profile profile_;

  bool advance(double t, const Eigen::Isometry3d& pose, const V3& bias,
               const std::vector<GyroSample>& samples, double gravity, double scale,
               double tau) {
    const double dt = t - time_;
    const Eigen::Quaterniond start(pose_.linear()), end(pose.linear());
    const auto acceleration = [&](double fraction, const V3& sample) -> V3 {
      const V3 force = scale*sample - (bias_ + fraction*(bias-bias_));
      return start.slerp(fraction,end)*force - gravity*V3::UnitZ();
    };
    // Integrate only one frame. The tail holds the last available reading,
    // so interpolation never consumes a sample beyond the output stamp.
    V3 dv = V3::Zero(), dx = V3::Zero();
    V3 acc = acceleration(0.,last_.acc);
    double previous = time_;
    const auto integrate = [&](double stamp, const V3& sample) {
      const double h = stamp - previous;
      const V3 now = acceleration((stamp-time_)/dt,sample);
      const V3 inc = .5*h*(acc+now);
      dx += h*(dv+.5*inc);
      dv += inc;
      previous = stamp;
      acc = now;
    };
    for (const auto& sample : samples) integrate(sample.stamp,sample.acc);
    if (previous < t) integrate(t,samples.back().acc);

    const V3 v = (pose.translation()-pose_.translation())/dt;
    const V3 local = dx/dt - v;
    if (!local.allFinite() || !dv.allFinite() || !std::isfinite(v.squaredNorm())) return false;
    if (!have_interval_) {
      moment_ = v*v.transpose();
      have_interval_ = true;
    } else {
      // Let r = integrated IMU velocity minus observed velocity. Only dr
      // is needed, cancelling the unknown initial velocity. For two cascaded
      // low passes f, z of r, store lag=f-r and band=f-z in m/s.
      const V3 dr = local - previous_local_ + previous_dv_;
      const double alpha = -std::expm1(-dt/tau);
      const V3 innovation = dr - lag_;
      lag_ = -(1.-alpha)*innovation;
      band_ = (1.-alpha)*(band_ + alpha*innovation);
      // A shorter axis history follows transitions between corridors.
      const double axis_tau = (profile_==Profile::Corridor ? 2. : 4.) * tau;
      moment_ += -std::expm1(-dt/axis_tau)*(v*v.transpose()-moment_);
    }
    previous_local_ = local;
    previous_dv_ = dv;
    if (!moment_.allFinite() || !lag_.allFinite() || !band_.allFinite()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(moment_);
    if (eig.info()!=Eigen::Success) return false;
    const V3 values = eig.eigenvalues();
    const V3 axis = eig.eigenvectors().col(2);
    // Low-frequency offset ~ -tau^2 dr/dt. Reject ambiguous travel axes.
    // The projection is sign invariant and does not assume a vehicle frame.
    const double gain = (values[2]-values[1])/(values[2]+speed_scale_sq_);
    double distance = -tau*gain*axis.dot(band_);
    if (!std::isfinite(distance)) return false;
    double limit = 2.;
    if (profile_==Profile::Corridor) {
      // Small apparent acceleration can be explained by attitude error or
      // residual bias. Shrink the displacement by a^2/(a^2+sigma^2), with
      // a = distance / tau^2. The 0.03 m/s^2 floor is empirical.
      if (distance != 0.) {
        const double ratio = distance/std::hypot(distance, .03*tau*tau);
        distance *= ratio*ratio;
      }
      limit = 3.;
    }
    const V3 target = std::clamp(distance,-limit,limit)*axis;
    const double moving = v.squaredNorm()/(v.squaredNorm()+speed_scale_sq_);
    offset_ += -std::expm1(-dt*moving/2.)*(target-offset_);
    return offset_.allFinite();
  }

  bool initialized_ = false, have_interval_ = false;
  double time_ = 0.;
  GyroSample last_{0.,V3::Zero(),V3::Zero()};
  Eigen::Isometry3d pose_ = Eigen::Isometry3d::Identity();
  V3 bias_ = V3::Zero(), previous_local_ = V3::Zero(), previous_dv_ = V3::Zero();
  V3 lag_ = V3::Zero(), band_ = V3::Zero(), offset_ = V3::Zero();
  Eigen::Matrix3d moment_ = Eigen::Matrix3d::Zero();
};

}  // namespace yh_livo
