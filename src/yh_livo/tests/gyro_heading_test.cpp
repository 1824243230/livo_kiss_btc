// SPDX-License-Identifier: GPL-2.0-only
#include "gyro_heading.h"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::cerr << "Failed at " << __LINE__ << ": " #x << '\n'; return 1; } } while (0)

namespace {
using Eigen::Isometry3d;
using Eigen::Vector3d;
using yh_livo::GyroHeading;
using yh_livo::GyroSample;

const Vector3d bias(0.0002, -0.0003, 0.001);

// Integer IMU ticks at 200 Hz, one pose every 20 samples.
std::vector<GyroSample> samples(int first, int last, Vector3d rate = Vector3d::Zero()) {
  std::vector<GyroSample> batch;
  for (int k = first; k <= last; ++k)
    batch.push_back({10. + k / 200., bias + rate, Vector3d(0., 0., 9.81)});
  return batch;
}

bool rejectsNext(const std::vector<GyroSample>& batch) {
  GyroHeading heading;
  Isometry3d out;
  const auto pose = Isometry3d::Identity();
  return heading.update(10., pose, samples(-100, 0), out) &&
         !heading.update(10.1, pose, batch, out);
}
} // namespace

int main() {
  // An initially stationary gyro has a small constant bias. A fictitious
  // heading drift in the odometry bends an otherwise straight trajectory.
  for (double drift : {-0.02, 0.02}) {
    GyroHeading heading;
    Isometry3d pose = Isometry3d::Identity(), out;
    pose.translation() = Vector3d(3., 0., 1.);
    CHECK(heading.update(10., pose, samples(-100, 0), out));
    CHECK(heading.quietWindows() == 1);
    CHECK(out.isApprox(pose));
    for (int i = 1; i <= 60; ++i) {
      const double yaw = drift * i * 0.1;
      const Vector3d step(0.2 * std::cos(yaw), 0.2 * std::sin(yaw), 0.01);
      pose.translation() += step;
      pose.linear() = Eigen::AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
      const Vector3d previous = out.translation();
      CHECK(heading.update(10. + i / 10., pose, samples(20*i - 19, 20*i), out));
      CHECK(std::abs((out.translation() - previous).norm() - step.norm()) < 1.e-11);
      CHECK(std::abs(out.translation().z() - pose.translation().z()) < 1.e-11);
    }
    CHECK(heading.correction() * drift < 0.);
    CHECK(Eigen::AngleAxisd(out.linear()).angle() < 0.03);
    CHECK(std::abs(out.translation().y()) < 0.4 * std::abs(pose.translation().y()));
  }

  // True rotation about world vertical, with a tilted IMU. The body z
  // component alone would miss part of the turn.
  GyroHeading turning;
  Isometry3d pose = Isometry3d::Identity(), out;
  const auto tilt = Eigen::AngleAxisd(0.6, Vector3d::UnitX()).toRotationMatrix();
  pose.linear() = tilt;
  CHECK(turning.update(10., pose, samples(-100, 0), out));
  for (int i = 1; i <= 20; ++i) {
    pose.linear() = Eigen::AngleAxisd(0.02*i, Vector3d::UnitZ()) * tilt;
    CHECK(turning.update(10. + i / 10., pose,
                         samples(20*i - 19, 20*i, tilt.transpose() * Vector3d(0., 0., 0.2)), out));
  }
  CHECK(turning.quietWindows() == 1);
  CHECK(std::abs(turning.correction()) < 0.001);

  GyroHeading moving;
  CHECK(!moving.update(10., pose, samples(-100, 0, Vector3d(0., 0., 0.1)), out));
  CHECK(rejectsNext({}));
  CHECK(rejectsNext(samples(1, 21)));  // future sample
  CHECK(rejectsNext(samples(6, 20)));  // missing first 25 ms
  auto bad = samples(1, 20);
  bad.erase(bad.begin() + 5, bad.begin() + 10);
  CHECK(rejectsNext(bad));             // 30 ms interior gap
  bad = samples(1, 20);
  bad[8].stamp = bad[7].stamp;
  CHECK(rejectsNext(bad));
  bad = samples(1, 20);
  bad[8].gyro.x() = std::numeric_limits<double>::quiet_NaN();
  CHECK(rejectsNext(bad));

  // A rejected batch must not change the output or consume any valid prefix.
  GyroHeading retry;
  pose.setIdentity();
  CHECK(retry.update(10., pose, samples(-100, 0), out));
  out.translation().x() = 3.;
  CHECK(!retry.update(10.1, pose, bad, out));
  CHECK(out.translation().x() == 3.);
  CHECK(retry.update(10.1, pose, samples(1, 20), out));
  CHECK(out.matrix().isIdentity(1.e-12));
  return 0;
}
