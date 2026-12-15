#pragma once
#include "inertial_refinement.h"
#include <ros/node_handle.h>
#include <memory>

namespace sa_loop {
struct FrontendSnapshot {
  double stamp=0;
  int64_t header_ns=-1, correction_ns=0;
  Pose pose=Pose::Identity();
  Matrix6 covariance=Matrix6::Identity(); // world rotation/world additive translation
  Cloud::ConstPtr cloud; // points in IMU coordinates at stamp; never mutated by worker
  Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
  double visual_quality=0;
  int visual_observations=0;
  bool admitted=true; // false retains time and pose but excludes all measurement evidence
  std::vector<int64_t> scan_ids; // original LiDAR scans contributing to cloud
};
struct LoopConfig {
  bool enabled=false, offline=false;
  std::string output_dir, btc_config;
  std::string btc_place_config;
  Pose T_imu_lidar = Pose::Identity();
  std::string odom_frame="camera_init", map_frame="map";
  int queue_limit=32; // Maximum queued, voxel-filtered submaps awaiting graph processing.
  int min_triangles=6;
  double submap_seconds=1, submap_distance=2, submap_angle_deg=20, voxel=.2;
  double exclusion_seconds=30, min_btc_score=.5;
  double consistency_distance=.5, consistency_angle_deg=5;
  double max_anchor_distance_m=0.; // A positive value defines a local revisit in this mapping profile.
  double btc_similarity=-1., btc_side_tolerance=-1., btc_track_seconds=0.;
  double gravity_sigma_deg=0.;
  bool dense_btc=false;
  bool btc_common_axes=false, dense_corner_proposals=false;
  VerificationConfig verification;
  double proximity_radius_m=0.; // Opt in to cloud registration with a nearby historical submap.
  bool btc_enabled=true, multi_source_en=false;
};
LoopConfig loadLoopConfig(const ros::NodeHandle &node,const std::string &output_dir,bool offline);
class LoopClosureBackend {
public:
  LoopClosureBackend(const LoopConfig &,const ros::NodeHandle &);
  ~LoopClosureBackend();
  void submit(const FrontendSnapshot &snapshot);
  void setAuxiliaryImu(std::vector<AccelerationSample> samples);
  Eigen::Vector3d refinedGravity() const; // After finish(), zero when unused.
  void finish(); // drain, optimize pending accepted constraints, export; propagates worker errors
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace sa_loop
