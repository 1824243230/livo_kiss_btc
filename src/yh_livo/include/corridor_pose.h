// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <deque>

namespace yh_livo {

// Causal regression of the transformation from the mapper frame to the
// inertial trajectory. Only unfiltered estimates are retained as anchors.
// Transport each correction to the query position before averaging, so a
// constant rigid transform is exact even when all neighbors are behind us.
class CorridorPoseField {
 public:
  using Pose = Eigen::Isometry3d;
  enum class Profile { Diagnostic, Mapping };
  explicit CorridorPoseField(Profile profile = Profile::Diagnostic) : profile_(profile) {}
  std::size_t size() const { return anchors_.size(); }

  bool update(const Pose& raw, const Pose& inertial, Pose& out) {
    if (!valid(raw) || !valid(inertial)) return false;
    const Eigen::Matrix3d rotation = inertial.linear() * raw.linear().transpose();
    const Eigen::Vector3d x = raw.translation(), y = inertial.translation();
    const bool insert = anchors_.empty() ||
                        (x-anchors_.back().x).squaredNorm() >= spacing_*spacing_;
    double density = 0., mass = 0.;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& a : anchors_) {
      const Eigen::Vector3d dx = x-a.x;
      const double d2 = dx.squaredNorm() / (width_*width_);
      if (d2 >= 9.) continue;
      // An incompatible correction is not a loop closure. Exclude it from
      // both the prediction and the local sampling density.
      const double angle2 = (rotation-a.rotation).squaredNorm() / .08;  // ~0.2 rad
      if (angle2 >= 1.) continue;
      const Eigen::Vector3d estimate = a.y+a.rotation*dx;
      const double error2 = (estimate-y).squaredNorm() / 16.;
      if (error2 >= 1.) continue;
      const double weight = std::exp(-.5*d2)*taper(d2/9.)*taper(angle2)*taper(error2);
      density += weight;
      mass += weight*a.inverse_density;
      sum += weight*a.inverse_density*estimate;
    }
    // Nearby estimates share IMU history. Reduce both the influence of a
    // correlated observation and the weight it stores for future queries.
    // Keep the historical diagnostic profile reproducible.
    const double inv = 1./(1.+density);
    const double self = profile_ == Profile::Mapping ? inv*inv*inv : inv;
    // Give the query direct support even between keyframes. In particular
    // an empty neighborhood always returns the current inertial pose.
    Pose next = inertial;
    next.translation() = (sum+self*y)/(mass+self);
    if (!next.matrix().allFinite()) return false;
    if (insert) {
      if (anchors_.size()==capacity_) anchors_.pop_front();
      anchors_.push_back({x,y,rotation,self});
    }
    out = next;
    return true;
  }

 private:
  // Smoothly release a neighbor as it approaches a consistency boundary.
  static double taper(double squared_ratio) {
    if (squared_ratio <= .5) return 1.;
    const double x = 2.*(1.-squared_ratio);
    return x*x*(3.-2.*x);
  }
  static bool valid(const Pose& p) {
    return p.matrix().allFinite() && p.linear().isUnitary(1e-6) &&
           p.linear().determinant()>0. &&
           p.matrix().row(3).isApprox(Eigen::RowVector4d(0.,0.,0.,1.),1e-9);
  }
  struct Anchor {
    Eigen::Vector3d x, y;
    Eigen::Matrix3d rotation;
    double inverse_density;
  };
  // Metres. Sample by distance to avoid overweighting stationary segments.
  static constexpr double width_ = 4., spacing_ = .5;
  static constexpr std::size_t capacity_ = 4096;
  Profile profile_;
  std::deque<Anchor> anchors_;
};

}  // namespace yh_livo
