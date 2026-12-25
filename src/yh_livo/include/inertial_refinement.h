// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "loop_geometry.h"

namespace sa_loop {

struct TimedPose {
  double stamp;
  Pose pose;
};
struct AccelerationSample {
  double stamp;
  Eigen::Vector3d force;  // Specific force in the primary IMU axes, m/s².
};
struct InertialRefinement {
  Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
  std::vector<Pose> anchors;
  std::string reason;
};

// Operates on the finished graph. No partial update on invalid data.
InertialRefinement refineInertialAnchors(const std::vector<TimedPose>& trajectory,
    const std::vector<AccelerationSample>& samples, const std::vector<GraphNode>& anchors);

} // namespace sa_loop
