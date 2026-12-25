// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <vector>

namespace yh_livo {

struct GyroSample {
  double stamp;                 // Sensor time in seconds.
  Eigen::Vector3d gyro, acc;    // IMU frame, rad/s and m/s^2.
};

// Causal output correction for gravity-aligned world-from-IMU poses.
// Supply the startup history once, then exactly the samples in (last_t, t].
// A rejected update leaves both the state and the caller's output intact.
class GyroHeading {
 public:
  std::size_t quietWindows() const { return quiet_count_; }
  double correction() const { return phi_; }  // radians about world +Z

  bool update(double t, const Eigen::Isometry3d& pose,
              const std::vector<GyroSample>& samples, Eigen::Isometry3d& result) {
    if (!std::isfinite(t) || samples.empty() || !pose.matrix().allFinite() ||
        !pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-9) ||
        !pose.linear().isUnitary(1e-6) || pose.linear().determinant() <= 0.)
      return false;
    if (initialized_ && (t <= pose_time_ || samples.front().stamp <= pose_time_ ||
                         samples.front().stamp > imu_time_ + max_gap_))
      return false;
    if (samples.back().stamp > t || t > samples.back().stamp + max_gap_) return false;
    GyroHeading next = *this;
    if (!next.advance(t, pose, samples)) return false;
    *this = next;
    result = Eigen::Isometry3d::Identity();
    result.linear() = Eigen::AngleAxisd(phi_, Eigen::Vector3d::UnitZ()) * previous_.linear();
    result.translation() = position_;
    return true;
  }

 private:
  using V3 = Eigen::Vector3d;
  using V4 = Eigen::Vector4d;
  static constexpr double max_gap_ = 0.020;
  static constexpr double window_ = 0.5;

  // Online moments keep the state bounded even for long input streams.
  struct Moments {
    V3 mean = V3::Zero(), m2 = V3::Zero();
    void add(const V3& value, double count) {
      const V3 delta = value - mean;
      mean += delta / count;
      m2 += delta.cwiseProduct(value - mean);
    }
  };

  void finishWindow() {
    // 90 samples require at least 90% of a nominal 200 Hz half-second.
    if (window_count_ >= 90 && gyro_.m2.maxCoeff() < window_count_ * .004 * .004 &&
        acc_.m2.maxCoeff() < window_count_ * .05 * .05 && gyro_.mean.norm() < .002) {
      ++quiet_count_;
      bias_ += (gyro_.mean - bias_) / static_cast<double>(quiet_count_);
    }
    window_count_ = 0;
    gyro_ = Moments{};
    acc_ = Moments{};
    window_end_ += window_;
  }

  static V4 projected(const Eigen::Matrix3d& rotation, const V3& gyro) {
    const V3 up = rotation.row(2).transpose();
    return V4(up.dot(gyro), up.x(), up.y(), up.z());
  }

  bool advance(double t, const Eigen::Isometry3d& pose, const std::vector<GyroSample>& samples) {
    if (!initialized_) window_end_ = t;
    const double dt = t - pose_time_;
    const Eigen::AngleAxisd delta(pose.linear() * previous_.linear().transpose());
    const double start = t - window_;
    for (std::size_t i = 0; i < samples.size(); ++i) {
      const auto& s = samples[i];
      if (!std::isfinite(s.stamp) || !s.gyro.allFinite() || !s.acc.allFinite() ||
          (i && (s.stamp <= samples[i-1].stamp || s.stamp > samples[i-1].stamp + max_gap_)))
        return false;
      if (!initialized_ && s.stamp < start) continue;
      // Half-open windows. A sample exactly at the boundary starts the next one.
      if (s.stamp >= window_end_) finishWindow();
      ++window_count_;
      gyro_.add(s.gyro, window_count_);
      acc_.add(s.acc, window_count_);

      if (initialized_) {
        const double fraction = (s.stamp - pose_time_) / dt;
        const Eigen::AngleAxisd part(fraction * delta.angle(), delta.axis());
        const V4 z = projected(part * previous_.linear(), s.gyro);
        integral_ += .5 * (s.stamp - integrated_to_) * (last_z_ + z);
        integrated_to_ = s.stamp;
        last_z_ = z;
      }
    }
    if (window_end_ <= t) finishWindow();
    if (!quiet_count_) return false;
    imu_time_ = samples.back().stamp;
    if (!initialized_) {
      last_z_ = projected(pose.linear(), samples.back().gyro);
      integrated_to_ = t;
      position_ = pose.translation();
      initialized_ = true;
    } else {
      // Only this pose uses the fractional tail. The next trapezoid starts
      // at the last real sample, so no interval is integrated twice.
      const V4 value = integral_ + (t - integrated_to_) * last_z_;
      yaw_ += delta.angle() * delta.axis().z();
      const double error = value[0] - value.tail<3>().dot(bias_) - yaw_;
      const double phi = phi_ - std::expm1(-dt) * (error - phi_); // one-second low pass
      const Eigen::AngleAxisd midpoint(.5 * (phi_ + phi), V3::UnitZ());
      position_ += midpoint * (pose.translation() - previous_.translation());
      phi_ = phi;
    }
    previous_ = pose;
    pose_time_ = t;
    return std::isfinite(phi_) && position_.allFinite() && last_z_.allFinite() && integral_.allFinite();
  }

  bool initialized_ = false;
  std::size_t window_count_ = 0, quiet_count_ = 0;
  double window_end_ = 0., pose_time_ = 0., imu_time_ = 0., integrated_to_ = 0.;
  double yaw_ = 0., phi_ = 0.;
  Moments gyro_, acc_;
  V3 bias_ = V3::Zero(), position_ = V3::Zero();
  V4 integral_ = V4::Zero(), last_z_ = V4::Zero();
  Eigen::Isometry3d previous_ = Eigen::Isometry3d::Identity();
};

} // namespace yh_livo
