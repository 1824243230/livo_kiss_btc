// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <cstddef>
#include <vector>

namespace yh_livo {

// Rectified pinhole images only. The caller owns source IDs, pose covariance
// and event commits. Nothing here modifies the normal visual window.
class RecoveryVisual {
 public:
  struct Camera { double fx = 0., fy = 0., cx = 0., cy = 0.; };
  struct Track {
    Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
    Eigen::Vector3d point = Eigen::Vector3d::Zero(), normal = Eigen::Vector3d::Zero();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero(); // error from plane fit
    std::vector<std::size_t> support; // indices into supplied camera points
  };
  struct Reference {
    Camera camera;
    cv::Mat image;
    std::vector<Track> tracks;
  };
  struct Match {
    std::size_t index = 0;
    Eigen::Vector2d observed = Eigen::Vector2d::Zero(), predicted = Eigen::Vector2d::Zero();
    Eigen::Matrix2d pixel_covariance = Eigen::Matrix2d::Zero();
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero(); // includes plane
  };
  struct Constraint {
    bool valid = false;
    Eigen::Vector2d residual = Eigen::Vector2d::Zero();
    Eigen::Matrix<double, 2, 6> J_ref = Eigen::Matrix<double, 2, 6>::Zero();
    Eigen::Matrix<double, 2, 6> J_now = Eigen::Matrix<double, 2, 6>::Zero();
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  };
  struct Stats {
    std::size_t attempted = 0, invalid = 0, support = 0, masked = 0, occluded = 0;
    std::size_t ambiguous = 0, flow = 0, parallax = 0, inconsistent = 0, duplicate = 0, fixed = 0;
    cv::Mat next_stationary; // publish once per committed event, reset at a break
  };

  // Pass only unconsumed, independent laser points in reference camera
  // coordinates. One ring ID per point is required for multi-beam verification.
  // Exclude normal visual patches via the mask (nonzero = valid).
  static Reference create(const cv::Mat& image, Camera camera,
                          const std::vector<Eigen::Vector3d>& points, const cv::Mat& mask,
                          std::size_t budget, const std::vector<int>& rings, Stats* stats = nullptr);

  // R,t map reference camera points to the current camera. Current laser
  // returns are used exclusively to reject occlusions or inconsistent depth.
  static std::vector<Match> match(const Reference& ref, const cv::Mat& image,
                                  const Eigen::Matrix3d& R, const Eigen::Vector3d& t,
                                  const cv::Mat& mask, std::size_t budget,
                                  const std::vector<Eigen::Vector3d>& current_points = {},
                                  Stats* stats = nullptr, const cv::Mat& stationary = {});

  // Predicted minus measured pixels. Both poses are IMU-to-world with a
  // right rotation perturbation and an additive world position increment.
  static Constraint linearize(const Reference& ref, const Match& match,
                              const Eigen::Matrix3d& R_wi_ref, const Eigen::Vector3d& p_wi_ref,
                              const Eigen::Matrix3d& R_wi_now, const Eigen::Vector3d& p_wi_now,
                              const Eigen::Matrix3d& Rci, const Eigen::Vector3d& Pci);
};
}  // namespace yh_livo
