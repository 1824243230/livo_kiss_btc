/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.

Modified for ROS 2; immediate source: integralrobotics/FAST-LIVO2 commit
d4ad051 (2025-04-09).
Further modified for this SA-LIVO reproduction by Huashuijingying, 2026-08.
*/

#include "LIVMapper.h"
#include "corridor_mapping.h"
#include "ros_params.h"
#include "camera_loader.h"
#include "sparse_voxel_filter.h"
#include <openssl/sha.h>
#include <ros/serialization.h>
#include <rosbag/bag.h>
#include "corridor_recovery.h"
#include "corridor_lio.h"
#include <rosbag/view.h>
#include <boost/make_shared.hpp>
#include <filesystem>
#include <numeric>
#include <thread>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <opencv2/imgcodecs.hpp>

using Sophus::SE3d;
using Sophus::SO3d;
namespace {
bool finiteVector(const geometry_msgs::Vector3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool validPose(const geometry_msgs::Pose &pose)
{
  const auto &p = pose.position;
  const auto &q = pose.orientation;
  const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(norm2) && std::abs(norm2-1.) < 1e-3;
}

bool validOdometry(const nav_msgs::Odometry &message)
{
  const auto finite = [](double x) { return std::isfinite(x); };
  return !message.header.frame_id.empty() && !message.child_frame_id.empty() &&
    message.header.stamp.nsec < 1000000000u && validPose(message.pose.pose) &&
    finiteVector(message.twist.twist.linear) && finiteVector(message.twist.twist.angular) &&
    std::all_of(message.pose.covariance.begin(), message.pose.covariance.end(), finite) &&
    std::all_of(message.twist.covariance.begin(), message.twist.covariance.end(), finite);
}

void sanitizeLocalizationCloud(PointCloudXYZI& cloud)
{
  cloud.points.erase(std::remove_if(cloud.points.begin(),cloud.points.end(),[](const PointType& p) {
    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(p.curvature);
  }),cloud.points.end());
  cloud.width=cloud.points.size();cloud.height=1;cloud.is_dense=true;
}

double scanEnd(double header,const PointCloudXYZI& cloud)
{
  float last_ms=0.f;
  for(const auto& point:cloud) last_ms=std::max(last_ms,point.curvature);
  return header+last_ms/1000.;
}
}
LIVMapper::LIVMapper(const ros::NodeHandle &nh, const ros::NodeHandle &pnh)
    : extT(0, 0, 0),
      extR(M3D::Identity()), node(pnh), nh(nh)
{
  extrinT.assign(3, 0.0);
  extrinR.assign(9, 0.0);
  cameraextrinT.assign(3, 0.0);
  cameraextrinR.assign(9, 0.0);
  
  p_pre.reset(new Preprocess());
  p_imu.reset(new ImuProcess());

  readParameters(this->node);
  VoxelMapConfig voxel_config;
  loadVoxelConfig(this->node, voxel_config);
  if(localization_config_.enabled || voxel_config.force_lio_only_en_ ||
     !voxel_config.observability_en_ || use_dual_event_ || use_baseline_vio_frontend_) {
    scan_recovery_min_gate_=0.;
    sa_vio_cfg.reference_age_s=0.;
  }

  visual_sub_map.reset(new PointCloudXYZI());
  feats_undistort.reset(new PointCloudXYZI());
  feats_down_body.reset(new PointCloudXYZI());
  feats_down_world.reset(new PointCloudXYZI());
  pcl_w_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_pub.reset(new PointCloudXYZI());
  pcl_rgb_wait_pub.reset(new PointCloudXYZRGB());
  pcl_wait_save.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity.reset(new PointCloudXYZI());
  voxelmap_manager.reset(new VoxelMapManager(voxel_config, voxel_map));
  vio_manager.reset(new VIOManager());
  root_dir = ROOT_DIR;
  initializeFiles();
  initializeComponents(this->node);
  initializeLocalization();
  initializeLoopClosure();
  initializeCorridor(voxel_config);
  initializeRecovery(voxel_config);
  readRosParam<bool>(this->node, "gyro_heading/enabled", gyro_heading_en_, false);
  readRosParam<double>(this->node, "gyro_heading/corridor_tau_s", corridor_tau_s_, 0.);
  if(!std::isfinite(corridor_tau_s_) || corridor_tau_s_<0. ||
     (corridor_tau_s_>0. && !gyro_heading_en_))
    throw std::invalid_argument("corridor_tau_s must be finite and nonnegative and requires gyro heading when enabled");
  bool integrated=false, audit=false;
  readRosParam<bool>(this->node, "corridor_mapping/enabled", integrated, false);
  readRosParam<bool>(this->node, "corridor_mapping/audit", audit, false);
  if(audit && !integrated) throw std::invalid_argument("corridor_audit requires corridor_mapping");
  if(integrated) {
    if(corridor_tau_s_<=0. || !voxel_config.observability_en_ || loop_backend_ || imu_prop_enable ||
       corridor_ || recovery_ || pub_effect_point_en || voxel_config.is_pub_plane_map_ || pcd_save_en)
      throw std::invalid_argument("corridor_mapping requires positive corridor_tau_s, observability, "
        "single-joint mapping, no loop, IMU-rate odom, local plane/effect clouds or legacy PCD writer");
    corridor_field_=yh_livo::CorridorPoseField{yh_livo::CorridorPoseField::Profile::Mapping};
    corridor_mapping_=std::make_unique<yh_livo::CorridorMapping>(filter_size_pcd,evaluation_output_dir_,audit);
    if(evaluation_enabled_) {
      const auto path=evaluation_output_dir_+"/local_trajectory.tum";
      if(std::filesystem::exists(path)) throw std::runtime_error("Local trajectory already exists");
      local_trajectory_stream_.open(path);
      if(!local_trajectory_stream_) throw std::runtime_error("Cannot open local trajectory");
    }
  }
  if(gyro_heading_en_) {
    readRosParam<double>(this->node, "gyro_heading/inertial_tau_s", inertial_tau_s_, 0.);
    if(!std::isfinite(inertial_tau_s_) || inertial_tau_s_<0.)
      throw std::invalid_argument("gyro_heading/inertial_tau_s must be finite and nonnegative");
    if(!gravity_align_en || !imu_en || slam_mode_!=LIVO || localization_ || use_dual_event_ ||
       use_baseline_vio_frontend_ || lag_smooth_>0 || sa_ba_en_)
      throw std::invalid_argument("gyro_heading requires gravity-aligned single-joint LIVO mapping");
    if(evaluation_enabled_) {
      const auto file = evaluation_output_dir_+"/gyro_trajectory.tum";
      if(std::filesystem::exists(file)) throw std::runtime_error("Gyro trajectory already exists");
      heading_stream_.open(file);
      if(!heading_stream_) throw std::runtime_error("Cannot open gyro trajectory");
      if(corridor_tau_s_>0.) {
        const auto path=evaluation_output_dir_+"/corridor_trajectory.tum";
        if(std::filesystem::exists(path)) throw std::runtime_error("Corridor trajectory already exists");
        corridor_pose_stream_.open(path);
        if(!corridor_pose_stream_) throw std::runtime_error("Cannot open corridor trajectory");
      }
      if(inertial_tau_s_>0.) {
        const auto path=evaluation_output_dir_+"/inertial_trajectory.tum";
        if(std::filesystem::exists(path)) throw std::runtime_error("Inertial trajectory already exists");
        inertial_stream_.open(path);
        if(!inertial_stream_) throw std::runtime_error("Cannot open inertial trajectory");
      }
    }
  }
  readRosParam<bool>(this->node, "evaluation/accuracy_trace", accuracy_trace_, false);
  const auto* study_output = std::getenv("YH_LIVO_ACCURACY_OUTPUT");
  accuracy_trace_ = accuracy_trace_ && study_output && evaluation_output_dir_ == study_output;
  if (accuracy_trace_) {
    if (integrated) throw std::invalid_argument("Local constraint studies require corridor_mapping disabled");
    if (direct_bag_path_.empty() || !evaluation_enabled_)
      throw std::invalid_argument("accuracy trace requires offline evaluation");
    readRosParam<bool>(this->node, "evaluation/zero_visual", accuracy_zero_visual_, false);
    readRosParam<bool>(this->node, "evaluation/record_constraint_support",
                       voxelmap_manager->record_constraint_support_, false);
    if (voxelmap_manager->record_constraint_support_) {
      constraint_observations_.open(evaluation_output_dir_ + "/constraint_observations.csv");
      if (!constraint_observations_) throw std::runtime_error("cannot open NCD constraint observations");
      constraint_observations_ << "stamp,gx,gy,gz,wall,oblique,horizontal,wall_signed_sum,oblique_signed_sum,horizontal_signed_sum";
      for (const auto* matrix : {"info","cov"})
        for (int i=0; i<6; ++i) for (int j=0; j<6; ++j)
          constraint_observations_ << ',' << matrix << i << j;
      constraint_observations_ << '\n';
    }
    accuracy_camera_.open(evaluation_output_dir_ + "/camera.csv");
    accuracy_events_.open(evaluation_output_dir_ + "/events.csv");
    accuracy_state_.open(evaluation_output_dir_ + "/state.csv");
    if (!accuracy_camera_ || !accuracy_events_ || !accuracy_state_)
      throw std::runtime_error("cannot open NCD accuracy traces");
    accuracy_camera_ << "header_ns,sync_ns\n";
    accuracy_events_ << "exposure_ns,points,point_hash,imu_count,imu_hash\n";
    accuracy_state_ << "stamp,gx,gy,gz,bax,bay,baz,bgx,bgy,bgz,visual_matrix,visual_vector,q\n";
  }
  readRosParam<std::string>(this->node, "evaluation/pose_validity_session", pose_trace_session_, "");
  if (evaluation_enabled_ && !evaluation_output_dir_.empty() && !pose_trace_session_.empty()) {
    pose_trace_stream_.open(evaluation_output_dir_ + "/pose_validity.jsonl");
    if (!pose_trace_stream_) throw std::runtime_error("could not open evaluation pose trace");
    pose_trace_stream_ << "{\"kind\":\"begin\",\"version\":2,\"session\":"
                       << std::quoted(pose_trace_session_) << "}\n";
  }
  path.header.stamp = ros::Time::now();
  path.header.frame_id = world_frame_;
}

LIVMapper::~LIVMapper() {
  if(corridor_ || recovery_) {
    p_pre->recovery_inputs=nullptr;
    p_imu->recovery_echoes=nullptr;
  }
  // Finish image verification before destroying the owner of the camera model.
  localization_.reset();
}

void LIVMapper::readParameters(ros::NodeHandle &node)
{
  readRosParam<std::string>(node, "common/lid_topic", lid_topic, "/livox/lidar");
  readRosParam<std::string>(node, "common/imu_topic", imu_topic, "/livox/imu");
  readRosParam<bool>(node, "common/ros_driver_bug_fix", ros_driver_fix_en, false);
  
  readRosParam<int>(node, "common/img_en", img_en, 1);
  readRosParam<bool>(node, "common/img_compressed_en", img_compressed_en, false);
  readRosParam<double>(node, "common/img_rate_hz", img_rate_hz, 0.0);
  readRosParam<int>(node, "common/img_buffer_max", img_buffer_max, 60);
  readRosParam<int>(node, "common/max_lidar_buffer", max_lidar_buffer_, 400);
  readRosParam<int>(node, "common/max_imu_buffer", max_imu_buffer_, 16000);
  readRosParam<double>(node, "common/max_livo_gap_s", max_livo_gap_s_, 0.5);
  if(max_lidar_buffer_<1 || max_imu_buffer_<1 || !std::isfinite(max_livo_gap_s_) || max_livo_gap_s_<=0)
    throw std::invalid_argument("invalid mapping input buffer limits or LIVO gap");
  readRosParam<int>(node, "common/lidar_en", lidar_en, 1);
  readRosParam<std::string>(node, "common/img_topic", img_topic, "/left_camera/image");
  readRosParam<std::string>(node, "common/img2_topic", img2_topic_, "");

  readRosParam<bool>(node, "vio/normal_en", normal_en, true);
  readRosParam<bool>(node, "vio/inverse_composition_en", inverse_composition_en, false);
  readRosParam<int>(node, "vio/max_iterations", max_iterations, 5);
  readRosParam<int>(node, "vio/img_point_cov", IMG_POINT_COV, 100);
  readRosParam<bool>(node, "vio/raycast_en", raycast_en, false);
  readRosParam<bool>(node, "vio/exposure_estimate_en", exposure_estimate_en, true);
  readRosParam<double>(node, "vio/inv_expo_cov", inv_expo_cov, 0.1);
  readRosParam<int>(node, "vio/grid_size", grid_size, 5);
  readRosParam<int>(node, "vio/grid_n_height", grid_n_height, 17);
  readRosParam<int>(node, "vio/patch_pyrimid_level", patch_pyrimid_level, 4);
  readRosParam<int>(node, "vio/patch_size", patch_size, 8);
  readRosParam<int>(node, "vio/outlier_threshold", outlier_threshold, 100);
  readRosParam<double>(node, "time_offset/exposure_time_init", exposure_time_init, 0.0);
  readRosParam<double>(node, "time_offset/img_time_offset", img_time_offset, 0.0);
  double imu_offset_seconds = 0.;
  readRosParam<double>(node, "time_offset/imu_time_offset", imu_offset_seconds, 0.);
  if (!std::isfinite(imu_offset_seconds) ||
      std::abs(imu_offset_seconds) >= double(std::numeric_limits<uint32_t>::max()) + 1.)
    throw std::invalid_argument("time_offset/imu_time_offset must be finite seconds within the ROS time range");
  imu_time_offset_ns_ = std::llround(imu_offset_seconds * 1.e9);
  readRosParam<double>(node, "common/startup_warmup_s", startup_warmup_s_, 0.0);
  readRosParam<double>(node, "common/sync_lookahead_s", sync_lookahead_s_, 0.0);
  readRosParam<std::string>(node, "common/direct_bag_path", direct_bag_path_, "");
  {
    bool right_invariant_en = false;
    readRosParam<bool>(node, "state/right_invariant_en", right_invariant_en, false);
    g_right_invariant_en = right_invariant_en;
  }
  readRosParam<int>(node, "lio/map_insert_every", map_insert_every_, 1);
  readRosParam<int>(node, "lio/lag_smooth", lag_smooth_, 0);
  readRosParam<int>(node, "lio/lag_iters", lag_iters_, 3);
  readRosParam<double>(node, "lio/lag_odom_weight", lag_odom_weight_, 1.0);
  readRosParam<bool>(node, "common/velocity_init_en", velocity_init_en_, false);
  readRosParam<bool>(node, "common/dump_attitude_en", dump_attitude_en_, false);
  readRosParam<bool>(node, "common/zupt_en", zupt_en_, false);
  readRosParam<double>(node, "common/zupt_vel_thresh", zupt_vel_thresh_, 0.05);
  readRosParam<double>(node, "common/zupt_hold_s", zupt_hold_s_, 1.0);
  readRosParam<bool>(node, "uav/imu_rate_odom", imu_prop_enable, false);
  readRosParam<bool>(node, "uav/gravity_align_en", gravity_align_en, false);
  readRosParam<bool>(node, "saif/bootstrap_overlap_en", bootstrap_overlap_en_, false);

  // SA-LIVO information-form VIO (Sect. VI)
  readRosParam<bool>(node, "sa_vio/local_quality_en", sa_vio_cfg.local_quality_en, false);
  readRosParam<bool>(node, "sa_vio/patch_information_en", sa_vio_cfg.patch_information_en, false);
  readRosParam<bool>(node, "sa_vio/plane_patch_warp_en", sa_vio_cfg.plane_patch_warp_en, false);
  readRosParam<double>(node, "sa_vio/reference_age_s", sa_vio_cfg.reference_age_s, 0.);
  if(!(sa_vio_cfg.reference_age_s>=0.) || !std::isfinite(sa_vio_cfg.reference_age_s))
    throw std::invalid_argument("sa_vio/reference_age_s must be finite and nonnegative");
  readRosParam<int>(node, "sa_vio/window_size", sa_vio_cfg.window_size, 5);
  readRosParam<int>(node, "sa_vio/patch_spacing", sa_vio_cfg.patch_spacing, 8);
  readRosParam<int>(node, "sa_vio/max_obs_per_frame", sa_vio_cfg.max_obs_per_frame, 100);
  readRosParam<int>(node, "sa_vio/min_obs", sa_vio_cfg.min_obs, 30);
  readRosParam<double>(node, "sa_vio/depth_min", sa_vio_cfg.depth_min, 0.5);
  readRosParam<double>(node, "sa_vio/theta_max_deg", sa_vio_cfg.theta_max_deg, 80.0);
  readRosParam<double>(node, "sa_vio/parallax_min_px", sa_vio_cfg.parallax_min_px, 0.5);
  readRosParam<double>(node, "sa_vio/abs_res_max", sa_vio_cfg.abs_res_max, 15.0);
  readRosParam<double>(node, "sa_vio/chi2_thres", sa_vio_cfg.chi2_thres, 6.635);
  readRosParam<double>(node, "sa_vio/delta_rms", sa_vio_cfg.delta_rms, 12.0);
  readRosParam<double>(node, "sa_vio/sigma_rms", sa_vio_cfg.sigma_rms, 8.0);
  readRosParam<double>(node, "sa_vio/rho_min", sa_vio_cfg.rho_min, 0.3);
  readRosParam<double>(node, "sa_vio/rho_max", sa_vio_cfg.rho_max, 0.7);
  readRosParam<double>(node, "sa_vio/delta_alpha", sa_vio_cfg.delta_alpha, 0.2);
  readRosParam<double>(node, "sa_vio/sigma_px", sa_vio_cfg.sigma_px, 1.0);
  readRosParam<bool>(node, "sa_vio/photometric_huber_en", sa_vio_cfg.photometric_huber_en, false);
  readRosParam<bool>(node, "sa_vio/patch_mean_noise_en", sa_vio_cfg.patch_mean_noise_en, true);
  readRosParam<bool>(node, "sa_vio/adaptive_noise_en", sa_vio_cfg.adaptive_noise_en, false);
  readRosParam<double>(node, "sa_vio/adaptive_noise_min_sigma", sa_vio_cfg.adaptive_noise_min_sigma, 1.0);
  readRosParam<double>(node, "sa_vio/info_scale", sa_vio_cfg.info_scale, 1.0);
  readRosParam<double>(node, "sa_vio/lamv_max", sa_vio_cfg.lamv_max, 0.0);
  readRosParam<double>(node, "sa_vio/visual_start_s", sa_vio_cfg.visual_start_s, 0.0);
  readRosParam<double>(node, "sa_vio/point_image_cell_px", sa_vio_cfg.point_image_cell_px, 16.0);
  readRosParam<bool>(node, "sa_vio/point_select_image_grid", sa_vio_cfg.point_select_image_grid, false);
  readRosParam<bool>(node, "sa_vio/affine_equal_weight", sa_vio_cfg.affine_equal_weight, false);
  readRosParam<int>(node, "sa_vio/patch_search_px", sa_vio_cfg.patch_search_px, 0);
  readRosParam<bool>(node, "sa_vio/rrms_after_gates", sa_vio_cfg.rrms_after_gates, false);
  readRosParam<bool>(node, "sa_vio/debug_obs_gates", sa_vio_cfg.debug_obs_gates, false);
  readRosParam<bool>(node, "sa_vio/sigma2_sensor_only", sa_vio_cfg.sigma2_sensor_only, false);
  readRosParam<bool>(node, "sa_vio/visual_anchor_from_map", sa_vio_cfg.visual_anchor_from_map, false);
  readRosParam<bool>(node, "sa_vio/sigma2_live_cov", sa_vio_cfg.sigma2_live_cov, false);
  readRosParam<bool>(node, "sa_vio/dual_event_en", use_dual_event_, false);
  readRosParam<bool>(node, "sa_vio/use_baseline_vio_frontend", use_baseline_vio_frontend_, false);
  readRosParam<bool>(node, "sa_vio/baseline_vio_sequential", baseline_vio_sequential_, false);
  readRosParam<bool>(node, "sa_vio/baseline_lio_state_estimation", baseline_lio_state_estimation_, false);
  readRosParam<bool>(node, "sa_vio/seq_output_post_vio", seq_output_post_vio_, false);
  readRosParam<bool>(node, "sa_vio/seq_color_pre_vio", seq_color_pre_vio_, false);
  readRosParam<bool>(node, "sa_vio/seq_color_lag", seq_color_lag_, false);
  readRosParam<bool>(node, "saif/degenerate_attitude_hold", degenerate_attitude_hold_, false);
  readRosParam<double>(node, "sa_vio/dup_R_deg", sa_vio_cfg.dup_R_deg, 0.5);
  readRosParam<double>(node, "sa_vio/dup_t_m", sa_vio_cfg.dup_t_m, 0.05);
  readRosParam<double>(node, "sa_vio/alpha_min", sa_vio_cfg.alpha_min, 0.2);
  readRosParam<double>(node, "sa_vio/alpha_max", sa_vio_cfg.alpha_max, 3.0);
  readRosParam<double>(node, "sa_vio/beta_min", sa_vio_cfg.beta_min, -50.0);
  readRosParam<double>(node, "sa_vio/beta_max", sa_vio_cfg.beta_max, 50.0);

  readRosParam<std::string>(node, "evo/seq_name", seq_name, "01");
  readRosParam<bool>(node, "evo/pose_output_en", pose_output_en, false);
  readRosParam<double>(node, "imu/gyr_cov", gyr_cov, 1.0);
  readRosParam<double>(node, "imu/acc_cov", acc_cov, 1.0);
  readRosParam<double>(node, "imu/b_gyr_cov", b_gyr_cov, 0.0001);
  readRosParam<double>(node, "imu/b_acc_cov", b_acc_cov, 0.0001);
  readRosParam<double>(node, "imu/gravity_norm", G_m_s2, 9.81);
  if (!std::isfinite(G_m_s2) || G_m_s2 < 1 || G_m_s2 > 20)
    throw std::invalid_argument("imu/gravity_norm must be finite and between 1 and 20 m/s^2");
  readRosParam<bool>(node, "evaluation/record_observations", record_observations_, false);
  readRosParam<bool>(node, "evaluation/enabled", evaluation_enabled_, false);
  readRosParam<std::string>(node, "evaluation/output_dir", evaluation_output_dir_, "");
  readRosParam<std::string>(node, "common/image_valid_mask", image_valid_mask_, "");
  readRosParam<int>(node, "imu/imu_int_frame", imu_int_frame, 30);
  {
    bool midpoint=false;
    readRosParam<bool>(node,"lio/imu_midpoint_en",midpoint,false);
    p_imu->setImuMidpoint(midpoint);
    bool stationary_init=false;
    double duration=1.0, gyro_max=0.05, acc_std=0.10;
    readRosParam<bool>(node, "imu/stationary_init", stationary_init, false);
    readRosParam<double>(node, "imu/stationary_duration", duration, 1.0);
    readRosParam<double>(node, "imu/stationary_gyro_max", gyro_max, 0.05);
    readRosParam<double>(node, "imu/stationary_acc_std", acc_std, 0.10);
    p_imu->set_stationary_init(stationary_init,duration,gyro_max,acc_std);
  }
  {
    bool use_baseline_init = false;
    readRosParam<bool>(node, "imu/use_baseline_init", use_baseline_init, false);
    p_imu->set_use_baseline_init(use_baseline_init);
  }
  readRosParam<bool>(node, "imu/imu_en", imu_en, true);
  readRosParam<bool>(node, "imu/gravity_est_en", gravity_est_en, true);
  readRosParam<bool>(node, "imu/ba_bg_est_en", ba_bg_est_en, true);

  readRosParam<double>(node, "preprocess/blind", p_pre->blind, 0.01);
  readRosParam<double>(node, "preprocess/max_range", p_pre->max_range, 150.0);
  readRosParam<double>(node, "preprocess/velodyne_time_scale", p_pre->velodyne_time_scale, 1000.0);
  if (!std::isfinite(p_pre->max_range) || p_pre->max_range <= p_pre->blind ||
      !std::isfinite(p_pre->velodyne_time_scale) || p_pre->velodyne_time_scale <= 0)
    throw std::invalid_argument("Invalid preprocessing range or point time scale");
  readRosParam<double>(node, "preprocess/filter_size_surf", filter_size_surf_min, 0.5);
  readRosParam<double>(node, "saif/scan_recovery_min_gate", scan_recovery_min_gate_, 0.);
  if(scan_recovery_min_gate_!=0. && !(scan_recovery_min_gate_>=.05 && scan_recovery_min_gate_<=1.))
    throw std::invalid_argument("saif/scan_recovery_min_gate must be zero or in [0.05, 1]");
  readRosParam<int>(node, "preprocess/lidar_type", p_pre->lidar_type, AVIA);
  readRosParam<int>(node, "preprocess/scan_line", p_pre->N_SCANS, 6);
  readRosParam<int>(node, "preprocess/scan_rate", p_pre->SCAN_RATE, 10);
  readRosParam<int>(node, "preprocess/point_filter_num", p_pre->point_filter_num, 3);
  readRosParam<bool>(node, "preprocess/feature_extract_enabled", p_pre->feature_enabled, false);

  readRosParam<int>(node, "pcd_save/interval", pcd_save_interval, -1);
  readRosParam<bool>(node, "pcd_save/pcd_save_en", pcd_save_en, false);
  readRosParam<int>(node, "pcd_save/color_delay_frames", color_delay_frames_, 1);
  readRosParam<double>(node, "pcd_save/color_prev_mix", color_prev_mix_, 0.0);
  readRosParam<double>(node, "pcd_save/color_blur_sigma", color_blur_sigma_, 0.0);
  readRosParam<double>(node, "pcd_save/color_pose_shift_s", color_pose_shift_s_, 0.0);
  readRosParam<bool>(node, "pcd_save/color_baseline_pairing_en", color_baseline_pairing_en_, false);
  readRosParam<bool>(node, "pcd_save/color_future_pose_en", color_future_pose_en_, false);
  readRosParam<bool>(node, "pcd_save/color_fullres_en", color_fullres_en_, false);
  readRosParam<bool>(node, "sa_ba/en", sa_ba_en_, false);
  readRosParam<int>(node, "sa_ba/window_size", sa_ba_window_, 5);
  readRosParam<int>(node, "sa_ba/iters", sa_ba_iters_, 5);
  readRosParam<double>(node, "sa_ba/visual_weight", sa_ba_visual_weight_, 1.0);
  readRosParam<double>(node, "sa_ba/odom_weight", sa_ba_odom_weight_, 1.0);
  readRosParam<double>(node, "sa_ba/anchor_weight", sa_ba_anchor_weight_, 1e6);
  readRosParam<bool>(node, "sa_ba/photometric_en", sa_ba_photometric_en_, false);
  readRosParam<std::string>(node, "sa_ba/output", sa_ba_output_, "color");
  readRosParam<bool>(node, "pcd_save/colmap_output_en", colmap_output_en, false);
  readRosParam<double>(node, "pcd_save/filter_size_pcd", filter_size_pcd, 0.5);
  readRosParam<int>(node, "pcd_save/point_stride", pcd_point_stride, 1);
  readRosParam<vector<double>>(node, "extrin_calib/extrinsic_T", extrinT, vector<double>{});
  readRosParam<vector<double>>(node, "extrin_calib/extrinsic_R", extrinR, vector<double>{});
  readRosParam<vector<double>>(node, "extrin_calib/Pcl", cameraextrinT, vector<double>{});
  readRosParam<vector<double>>(node, "extrin_calib/Rcl", cameraextrinR, vector<double>{});
  readRosParam<vector<double>>(node, "extrin_calib/Pcl2", cameraextrinT2, vector<double>{});
  readRosParam<vector<double>>(node, "extrin_calib/Rcl2", cameraextrinR2, vector<double>{});
  readRosParam<double>(node, "debug/plot_time", plot_time, -10);
  readRosParam<int>(node, "debug/frame_cnt", frame_cnt, 6);

  readRosParam<double>(node, "publish/blind_rgb_points", blind_rgb_points, 0.01);
  readRosParam<int>(node, "publish/pub_scan_num", pub_scan_num, 1);
  readRosParam<bool>(node, "publish/pub_effect_point_en", pub_effect_point_en, false);
  readRosParam<bool>(node, "publish/dense_map_en", dense_map_en, false);

  auto requireSize = [](const std::vector<double> &values, size_t count, const char *name) {
    if (values.size() != count || !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
      throw std::invalid_argument(std::string("Invalid extrinsic parameter: ") + name);
  };
  requireSize(extrinT, 3, "extrin_calib/extrinsic_T");
  requireSize(extrinR, 9, "extrin_calib/extrinsic_R");
  if (img_en)
  {
    requireSize(cameraextrinT, 3, "extrin_calib/Pcl");
    requireSize(cameraextrinR, 9, "extrin_calib/Rcl");
    if (!img2_topic_.empty())
    {
      requireSize(cameraextrinT2, 3, "extrin_calib/Pcl2");
      requireSize(cameraextrinR2, 9, "extrin_calib/Rcl2");
    }
  }
  p_pre->blind_sqr = p_pre->blind * p_pre->blind;
  readLocalizationParameters();
}

void LIVMapper::initializeComponents(ros::NodeHandle &node) 
{
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
  
  // extrinT.assign({0.04165, 0.02326, -0.0284});
  // extrinR.assign({1, 0, 0, 0, 1, 0, 0, 0, 1});
  // cameraextrinT.assign({0.0194384, 0.104689,-0.0251952});
  // cameraextrinR.assign({0.00610193,-0.999863,-0.0154172,-0.00615449,0.0153796,-0.999863,0.999962,0.00619598,-0.0060598});

  extT << VEC_FROM_ARRAY(extrinT);
  extR << MAT_FROM_ARRAY(extrinR);

  voxelmap_manager->extT_ << VEC_FROM_ARRAY(extrinT);
  voxelmap_manager->extR_ << MAT_FROM_ARRAY(extrinR);

  if (img_en)
  {
    if (!yh_livo::loadCamera(this->node, "camera", vio_manager->cam)) throw std::runtime_error("Camera model not correctly specified.");

    vio_manager->grid_size = grid_size;
    vio_manager->patch_size = patch_size;
    vio_manager->outlier_threshold = outlier_threshold;
    vio_manager->setImuToLidarExtrinsic(extT, extR);
    vio_manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT);
    vio_manager->state = &_state;
    vio_manager->state_propagat = &state_propagat;
    vio_manager->max_iterations = max_iterations;
    vio_manager->img_point_cov = IMG_POINT_COV;
    vio_manager->normal_en = normal_en;
    vio_manager->inverse_composition_en = inverse_composition_en;
    vio_manager->raycast_en = raycast_en;
    vio_manager->grid_n_width = grid_n_width;
    vio_manager->grid_n_height = grid_n_height;
    vio_manager->patch_pyrimid_level = patch_pyrimid_level;
    vio_manager->exposure_estimate_en = exposure_estimate_en;
    vio_manager->colmap_output_en = colmap_output_en;
    vio_manager->initializeVIO();

    // SA-LIVO information-form VIO module (Sect. VI)
    // Extrinsics follow the VIOManager convention:
    //   p_L = Rli * p_I + Pli  (IMU -> LiDAR)
    //   p_C = Rcl * p_L + Pcl  (LiDAR -> camera)
    {
      M3D Rli = extR.transpose();
      V3D Pli = -extR.transpose() * extT;
      M3D Rcl;
      Rcl << MAT_FROM_ARRAY(cameraextrinR);
      V3D Pcl;
      Pcl << VEC_FROM_ARRAY(cameraextrinT);
      sa_vio.reset(new SAVioManager());
      // Preserve the bootstrap window until an actual visual update has
      // established tracking. A few isolated startup patches are not anchors.
      auto initial_cfg=sa_vio_cfg;
      initial_cfg.reference_age_s=0.;
      sa_vio->setConfig(initial_cfg);
      sa_vio->setCamera(vio_manager->cam);
      sa_vio->setExtrinsics(Rli, Pli, Rcl, Pcl);
      sa_vio->reset();

      if (!img2_topic_.empty() && !cameraextrinR2.empty() && !cameraextrinT2.empty())
      {
        sa_vio2.reset(new SAVioManager());
        sa_vio2->setConfig(initial_cfg);
        vk::AbstractCamera *cam2 = nullptr;
        if (!yh_livo::loadCamera(this->node, "camera2", cam2))
        {
          throw std::runtime_error("Second camera model not correctly specified (camera2).");
        }
        sa_vio2->setCamera(cam2);
        M3D Rcl2;
        Rcl2 << MAT_FROM_ARRAY(cameraextrinR2);
        V3D Pcl2;
        Pcl2 << VEC_FROM_ARRAY(cameraextrinT2);
        sa_vio2->setExtrinsics(Rli, Pli, Rcl2, Pcl2);
        sa_vio2->reset();
      }
    }

  }

  p_imu->set_extrinsic(extT, extR);
  p_imu->set_gyr_cov_scale(V3D(gyr_cov, gyr_cov, gyr_cov));
  p_imu->set_acc_cov_scale(V3D(acc_cov, acc_cov, acc_cov));
  p_imu->set_inv_expo_cov(inv_expo_cov);
  p_imu->set_gyr_bias_cov(V3D::Constant(b_gyr_cov));
  p_imu->set_acc_bias_cov(V3D::Constant(b_acc_cov));
  p_imu->set_imu_init_frame_num(imu_int_frame);

  if (!imu_en) p_imu->disable_imu();
  if (!gravity_est_en) p_imu->disable_gravity_est();
  if (!ba_bg_est_en) p_imu->disable_bias_est();
  if (!exposure_estimate_en) p_imu->disable_exposure_est();

  slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;
}

void LIVMapper::initializeFiles() 
{
  for (const auto *dir : {"Log/result", "Log/PCD", "Log/Colmap/sparse/0", "Log/Colmap/images", "Log/ref_cur_combine"})
    std::filesystem::create_directories(std::filesystem::path(ROOT_DIR) / dir);
  if(colmap_output_en) fout_points.open(std::string(ROOT_DIR) + "Log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if(pcd_save_interval > 0) fout_pcd_pos.open(std::string(ROOT_DIR) + "Log/PCD/scans_pos.json", std::ios::out);
  fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
  if (evaluation_enabled_) {
    evaluation_stream_.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + "_quality.csv");
    if (!evaluation_stream_) throw std::runtime_error("Cannot open evaluation quality output");
    evaluation_stream_ << "timestamp,points,matches,raw_rms,gated_rms,degenerate,map_blocked,finite,lio_ms\n";
  }
}

void LIVMapper::initializeSubscribersAndPublishers()
{
  if(gyro_heading_en_) heading_pub_=nh.advertise<geometry_msgs::PoseStamped>("gyro_heading/pose", 20);
  if(corridor_tau_s_>0.) corridor_pose_pub_=nh.advertise<geometry_msgs::PoseStamped>("corridor/pose", 20);
  if(inertial_tau_s_>0.) inertial_pub_=nh.advertise<geometry_msgs::PoseStamped>("inertial_offset/pose", 20);
  image_transport::ImageTransport it(nh);
  if (direct_bag_path_.empty())
  {
    const auto hints = ros::TransportHints().tcpNoDelay();
    if (lidar_en)
    {
      if (p_pre->lidar_type == AVIA)
        sub_pcl = nh.subscribe(lid_topic, 1000, &LIVMapper::livox_pcl_cbk, this, hints);
      else
        sub_pcl = nh.subscribe(lid_topic, 1000, &LIVMapper::standard_pcl_cbk, this, hints);
    }
    if (imu_en) sub_imu = nh.subscribe(imu_topic, 10000, &LIVMapper::imu_cbk, this, hints);
    if (img_en)
    {
      if (img_compressed_en)
        sub_img_comp = nh.subscribe(img_topic, 10, &LIVMapper::img_compressed_cbk, this, hints);
      else
        sub_img = nh.subscribe(img_topic, 10, &LIVMapper::img_cbk, this, hints);
      if (!img2_topic_.empty())
        sub_img2 = nh.subscribe(img2_topic_, 10, &LIVMapper::img2_cbk, this, hints);
    }
  }
  pubLaserCloudFullRes = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100);
  pubNormal = nh.advertise<visualization_msgs::MarkerArray>("/visualization_marker", 100);
  pubSubVisualMap = nh.advertise<sensor_msgs::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>("/cloud_effected", 100);
  pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>("/Laser_map", 100);
  pubOdomAftMapped = nh.advertise<nav_msgs::Odometry>("/aft_mapped_to_init", 10);
  pubPath = nh.advertise<nav_msgs::Path>("/path", 10);
  plane_pub = nh.advertise<visualization_msgs::Marker>("/planner_normal", 1);
  voxel_pub = nh.advertise<visualization_msgs::MarkerArray>("/voxels", 1);
  pubLaserCloudDyn = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj", 100);
  pubLaserCloudDynRmed = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj_removed", 100);
  pubLaserCloudDynDbg = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher = nh.advertise<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 10);
  pubImage = it.advertise("/rgb_img", 1);
  pubImuPropOdom = nh.advertise<nav_msgs::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer = nh.createWallTimer(ros::WallDuration(0.004), [this](const ros::WallTimerEvent &) { imu_prop_callback(); });
  voxelmap_manager->voxel_map_pub_= nh.advertise<visualization_msgs::MarkerArray>("/planes", 10000);
}

void LIVMapper::handleFirstFrame() 
{
  if (!is_first_frame)
  {
    _first_lidar_time = LidarMeasures.last_lio_update_time;
    p_imu->first_lidar_time = _first_lidar_time; // Only for IMU data log
    is_first_frame = true;
    cout << "FIRST LIDAR FRAME!" << endl;
  }
}

void LIVMapper::gravityAlignment() 
{
  if (!p_imu->imu_need_init && !gravity_align_finished) 
  {
    std::cout << "Gravity Alignment Starts" << std::endl;
    V3D ez(0, 0, -1), gz(_state.gravity);
    Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    _state.pos_end = G_R_I0 * _state.pos_end;
    _state.rot_end = G_R_I0 * _state.rot_end;
    _state.vel_end = G_R_I0 * _state.vel_end;
    _state.gravity = G_R_I0 * _state.gravity;
    gravity_align_finished = true;
    std::cout << "Gravity Alignment Finished" << std::endl;
  }
}

void LIVMapper::traceStateLocked()
{
  if (!pose_trace_stream_.is_open()) return;
  const uint64_t base_ns = corridor_mapping_ && corridor_mapping_->stampNs() >= 0
      ? static_cast<uint64_t>(corridor_mapping_->stampNs()) : sec2Stamp(latest_ekf_time).toNSec();
  std::ostringstream fields;
  fields << "\"session\":" << std::quoted(pose_trace_session_)
         << ",\"epoch\":" << image_time_epoch_
         << ",\"generation\":" << estimate_generation_
         << ",\"base_ns\":" << base_ns
         << ",\"valid\":" << (localizationOutputAllowed() && ekf_finish_once ? "true" : "false")
         << ",\"pending\":" << ((localization_clock_reset_ || localization_buffer_overrun_) ? "true" : "false")
         << ",\"continuous\":" << (!imu_discontinuous_ && !localization_clock_reset_ &&
                                        !localization_buffer_overrun_ ? "true" : "false");
  if (fields.str() == pose_trace_context_) return;
  pose_trace_context_ = fields.str();
  std::ostringstream line;
  line << "{\"kind\":\"state\",\"state_seq\":" << ++pose_trace_state_ << ',' << pose_trace_context_ << '}';
  if (pose_trace_pending_.size() < 16384) pose_trace_pending_.push_back(line.str());
  else ++pose_trace_dropped_;
}

template<class Message>
void LIVMapper::tracePoseLocked(const char *topic, const Message &native, const PredictionSupport *prediction)
{
  if (!pose_trace_stream_.is_open()) return;
  traceStateLocked();
  const auto publication_id = ++pose_trace_publications_;
  const auto stream_seq = ++pose_trace_by_topic_[topic];
  if (pose_trace_pending_.size() >= 16384) {
    ++pose_trace_dropped_;
    return;
  }
  Message canonical = native;
  canonical.header.seq = 0;
  if constexpr (std::is_same_v<Message, nav_msgs::Path>)
    for (auto &pose : canonical.poses) pose.header.seq = 0;
  const auto buffer = ros::serialization::serializeMessage(canonical);
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(buffer.message_start, buffer.num_bytes - (buffer.message_start-buffer.buf.get()), digest);
  std::ostringstream line;
  line << "{\"kind\":\"publish\",\"state_seq\":" << pose_trace_state_ << ',' << pose_trace_context_
       << ",\"topic\":" << std::quoted(topic) << ",\"publication_id\":" << publication_id
       << ",\"stream_seq\":" << stream_seq << ",\"source_ns\":" << native.header.stamp.toNSec()
       << ",\"output\":\"" << (prediction ? "prediction" : "estimate") << '\"';
  if (prediction)
    line << ",\"support_start_ns\":" << prediction->first_ns << ",\"support_end_ns\":" << prediction->last_ns
         << ",\"support_samples\":" << prediction->samples;
  line << ",\"digest\":\"";
  for (auto byte : digest) line << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
  line << "\"}";
  pose_trace_pending_.push_back(line.str());
}

void LIVMapper::flushPoseTrace(bool finished)
{
  if (!pose_trace_stream_.is_open()) return;
  std::vector<std::string> lines;
  uint64_t count, dropped;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    lines.swap(pose_trace_pending_);
    count = pose_trace_publications_;
    dropped = pose_trace_dropped_;
  }
  if (lines.empty() && !finished) return;
  for (const auto &line : lines) pose_trace_stream_ << line << '\n';
  if (finished)
    pose_trace_stream_ << "{\"kind\":\"end\",\"session\":" << std::quoted(pose_trace_session_)
                       << ",\"publications\":" << count << ",\"dropped\":" << dropped << "}\n";
  pose_trace_stream_.flush();
}

void LIVMapper::revokeImuLocked(const char *reason)
{
  ++propagation_revision_;
  imu_wait_reported_ = false;
  imu_buffer.clear();
  localization_boundary_.reset();
  imu_discontinuous_ = true;
  imu_rejection_reason_ = reason;
  ekf_finish_once = false;
  new_imu = false;
  prop_imu_buffer.clear();
  traceStateLocked();
  sig_buffer.notify_all();
}

ImuProcess::Result LIVMapper::processImu()
{
  std::unique_lock<std::mutex> lock(mtx_buffer);
  paired_vio_valid_ = false;
  const auto valid_event = [&] {
    return event_revision_ == propagation_revision_ && !imu_discontinuous_ &&
           !localization_clock_reset_ && !localization_buffer_overrun_;
  };
  if (!valid_event()) return ImuProcess::Result::Rejected;
  if(corridor_) prepareCorridor();
  if(recovery_) prepareRecovery();
  lock.unlock();

  const auto result = p_imu->Process2(LidarMeasures, _state, feats_undistort, [&] {
    lock.lock();
    return valid_event();
  });
  if (!lock.owns_lock()) lock.lock();
  if (!valid_event()) return ImuProcess::Result::Rejected;
  if(corridor_ && result!=ImuProcess::Result::Propagated) corridor_->reset();
  if(recovery_ && result!=ImuProcess::Result::Propagated) recovery_->reset();
  if (result == ImuProcess::Result::Rejected) {
    revokeImuLocked("inertial propagation rejected");
    return result;
  }
  if (gravity_align_en) gravityAlignment();
  state_propagat = _state;
  voxelmap_manager->state_ = _state;
  voxelmap_manager->feats_undistort_ = feats_undistort;
  paired_vio_valid_ = result == ImuProcess::Result::Propagated;
  return result;
}

void LIVMapper::estimateJoint(const InfoForm6* visual,double q)
{
  auto& m=*voxelmap_manager;
  if(m.config_setting_.adaptive_batches_en_)
    m.angular_speed_radps_=imu_en && p_imu ? p_imu->angularSpeedRadps() : 0.;
  const double t=LidarMeasures.last_lio_update_time;
  // Expire the entire tentative index before association. No slice may
  // match itself, cross a propagation break or seed arbitrarily old planes.
  constexpr double max_seed_age_s=.5;
  constexpr size_t max_seed_slices=32;
  if(provisional_map_) {
    const bool discontinuity=event_revision_!=provisional_revision_ || !(t>provisional_last_);
    if(discontinuity) weak_since_=-1.;
    if(discontinuity || t-provisional_start_>max_seed_age_s || provisional_slices_>=max_seed_slices)
      provisional_map_.reset();
  }
  // A new visual window first needs plane normals from LiDAR. It may
  // contribute early tracks without counting startup as a visual failure.
  const bool monitor_visual=m.fixed_map_ || visual_established_;
  if(!provisional_map_ || !m.config_setting_.observability_en_ || m.fixed_map_) {
    m.JointStateEstimation(state_propagat,visual,q,monitor_visual);
    return;
  }
  if(bootstrap_overlap_en_ && m.config_setting_.adaptive_support_en_ && m.adaptive_map_->size()>0) {
    // Prefer the permanent map during handoff. Only a deficient initial
    // association may use the bounded read-only seed for this solve.
    m.JointStateEstimation(state_propagat,visual,q,monitor_visual,true,provisional_map_.get());
    return;
  }
  // Borrow only the association index while evaluating the next independent
  // frame. Restore the persistent store even if a numerical check throws.
  auto swap_index=[&] {
    m.voxel_map_.swap(provisional_map_->voxel_map_);
    m.voxel_map_coarse_.swap(provisional_map_->voxel_map_coarse_);
    m.adaptive_map_.swap(provisional_map_->adaptive_map_);
  };
  swap_index();
  try { m.JointStateEstimation(state_propagat,visual,q,monitor_visual,true); }
  catch(...) { swap_index(); throw; }
  swap_index();
}

bool LIVMapper::confirmedGeometry(double stamp, bool healthy)
{
  const auto& m=*voxelmap_manager;
  const auto& cfg=m.config_setting_;
  const auto& f=m.fused_last_;
  // Narrow camera-time slices can alternate between textured and blank
  // sectors. Require confirmation from disjoint physical LiDAR scans.
  constexpr int64_t max_gap_ns=200000000;
  if(!healthy || !std::isfinite(stamp) || contributing_scans_.empty() ||
     !std::is_sorted(contributing_scans_.begin(),contributing_scans_.end()) ||
     contributing_scans_.front()<=0 || !(state_propagat.vel_end.norm()<=cfg.degenerate_velocity_warn_) ||
     !(m.state_.vel_end.norm()<=cfg.degenerate_velocity_warn_)) {
    recovery_scans_.clear();
    return false;
  }
  const auto& measures=LidarMeasures.measures;
  const int64_t stamp_ns=!measures.empty() && measures.back().image_header_ns>=0 ?
      measures.back().image_header_ns+measures.back().image_correction_ns : std::llround(stamp*1e9);
  const int64_t last_id=contributing_scans_.back();
  if(!recovery_scans_.empty()) {
    const auto& last=recovery_scans_.back();
    if(event_revision_!=last.revision || stamp_ns<=last.stamp_ns || last_id<last.last_id)
      recovery_scans_.clear();
  }
  while(!recovery_scans_.empty() && stamp_ns-recovery_scans_.front().stamp_ns>max_gap_ns)
    recovery_scans_.pop_front();
  if(!m.lastUpdateSucceeded() || !m.rejection_reason_.empty() ||
     !f.ok || f.geometric_rank!=6 || f.observable_rank!=6 || f.supports<6 ||
     f.gate_weights.size()!=6 || !(f.gate_weights.front()>=scan_recovery_min_gate_) ||
     !(f.mean_innovation>=0. && f.mean_innovation<=1.) ||
     m.effct_feat_num_<cfg.degenerate_min_survivors_ || m.feats_down_size_<=0 ||
     !(double(m.effct_feat_num_)/m.feats_down_size_>=cfg.degenerate_min_survivor_ratio_) ||
     !(f.minimumLidarGate(cfg.observability_tau_)>=scan_recovery_min_gate_))
    return false;
  const bool confirmed=!recovery_scans_.empty() && contributing_scans_.front()>recovery_scans_.front().last_id;
  if(!recovery_scans_.empty() && last_id==recovery_scans_.back().last_id)
    recovery_scans_.back().stamp_ns=stamp_ns;
  else
    recovery_scans_.push_back({stamp_ns,last_id,event_revision_});
  return confirmed;
}

void LIVMapper::admitFrame(bool insert)
{
  auto& m=*voxelmap_manager;
  if(m.fixed_map_) return;
  if(!m.config_setting_.observability_en_) {
    if(m.map_update_blocked_) m.rejection_reason_="degenerate_guard";
    else if(insert) m.UpdateVoxelMap(m.pv_list_);
    return;
  }
  const auto& f=m.fused_last_;
  const auto& P=m.state_.cov;
  const double t=LidarMeasures.last_lio_update_time;
  const bool empty=m.voxel_map_.empty() && m.adaptive_map_->size()==0;
  const bool weak=f.gate_weights.empty() || f.gate_weights.front()<.05;
  if(!weak) weak_since_=-1.;
  else if(weak_since_<0.) weak_since_=t;
  // A strong gain from a very loose prior alone does not justify mapping.
  // Bound the posterior uncertainty in the worst rotation / translation
  // direction, and reject persistent near-null directions.
  Eigen::SelfAdjointEigenSolver<M3D> attitude(P.block<3,3>(0,0)), position(P.block<3,3>(3,3));
  const bool uncertain=attitude.info()!=Eigen::Success || position.info()!=Eigen::Success ||
      attitude.eigenvalues().maxCoeff()>std::pow(5.*M_PI/180.,2) ||
      position.eigenvalues().maxCoeff()>.25*.25;
  // Keep the guard's downweighting and hysteresis. Only the current,
  // independently corroborated slice may pass the ordinary map checks.
  bool confirmed=false;
  if(scan_recovery_min_gate_>0. && !m.config_setting_.force_lio_only_en_ && slam_mode_==LIVO) {
    const bool healthy=LidarMeasures.lio_vio_flg==VIO && !lio_only_event_ && !use_dual_event_ &&
                       !use_baseline_vio_frontend_ && !empty && m.map_update_blocked_ &&
                       m.degenerate_guard_active_ && !uncertain &&
                       (m.rejection_reason_.empty() || m.rejection_reason_=="no_support");
    confirmed=confirmedGeometry(t,healthy);
  }
  if(m.rejection_reason_.empty()) {
    if(!m.lastUpdateSucceeded()) m.rejection_reason_="unsolved";
    else if(m.map_update_blocked_ && !confirmed) m.rejection_reason_="degenerate_guard";
    else if(!insert) m.rejection_reason_="insertion_schedule";
    else if(f.supports<6 || f.geometric_rank<3) m.rejection_reason_="insufficient_support";
    else if(f.observable_rank<6) m.rejection_reason_="unobserved_direction";
    else if(uncertain) m.rejection_reason_="high_variance";
    else if(weak && t-weak_since_>.5) m.rejection_reason_="persistent_weakness";
  }
  m.map_update_blocked_=!m.rejection_reason_.empty();
  if(!m.map_update_blocked_) {
    if(confirmed) {
      // A skipped insertion leaves the preceding scan available for the
      // next scheduled slice. An actual insertion consumes it exactly once.
      while(recovery_scans_.size()>1) recovery_scans_.pop_front();
      printf("[ SA-RECOVERY ] scan=%ld time=%.6f supports=%zu\n",
             long(contributing_scans_.back()),t,f.supports);
    }
    m.UpdateVoxelMap(m.pv_list_);
    // A first accepted slice can be too sparse for the next PCA query.
    // Keep the same bounded, read-only seed until a second slice qualifies.
    // Only independently admitted slices enter the persistent map.
    if(empty && bootstrap_overlap_en_ && !use_dual_event_ && provisional_map_ && m.config_setting_.adaptive_support_en_) {
      provisional_last_=t;
      ++provisional_slices_;
    } else {
      provisional_map_.reset();
    }
  } else if(!empty && provisional_map_) {
    // Even a rejected event must not extend the seed age or allow the next
    // association to reach back across a timestamp discontinuity.
    provisional_last_=t;
    ++provisional_slices_;
  } else if(empty && !m.pv_list_.empty() && (m.rejection_reason_=="no_support" ||
            m.rejection_reason_=="insufficient_support" || m.rejection_reason_=="unobserved_direction")) {
    // The current slice is added only after its solve. This index never
    // becomes the permanent map, even when a future slice passes every gate.
    if(!provisional_map_) {
      std::unordered_map<VOXEL_LOCATION,VoxelOctoTree*> blank;
      provisional_map_=std::make_unique<VoxelMapManager>(m.config_setting_,blank);
      provisional_start_=t;
      provisional_revision_=event_revision_;
      provisional_slices_=0;
    }
    provisional_map_->UpdateVoxelMap(m.pv_list_);
    provisional_last_=t;
    ++provisional_slices_;
    m.rejection_reason_="bootstrap";
  }
}

bool LIVMapper::commitEstimate()
{
  std::lock_guard<std::mutex> lock(mtx_buffer);
  // A numerical rejection need not change propagation_revision_. Neither
  // a partial visual confirmation nor scan evidence may cross that gap.
  const auto reject=[this] {
    recovery_scans_.clear();
    provisional_map_.reset();
    weak_since_=-1.;
    visual_ready_streak_=0;
    return false;
  };
  if (localizationSensorsStaleLocked() && !imu_discontinuous_)
    revokeImuLocked("LiDAR or IMU stream is stale");
  if (event_revision_ != propagation_revision_ || imu_discontinuous_ ||
      localization_clock_reset_ || localization_buffer_overrun_) {
    _state = voxelmap_manager->state_ = state_propagat;
    if (voxelmap_manager->config_setting_.observability_en_)
      voxelmap_manager->rejectEstimate("stale_prediction");
    return reject();
  }
  if (voxelmap_manager->config_setting_.observability_en_ &&
      (voxelmap_manager->rejection_reason_=="invalid_prior" ||
       voxelmap_manager->rejection_reason_=="invalid_update")) {
    _state = voxelmap_manager->state_ = state_propagat;
    if(localization_) {
      revokeImuLocked("invalid directional observation update");
      localization_->sensorWait(imu_rejection_reason_);
    }
    return reject();
  }
  if (!ImuProcess::validState(_state) || !std::isfinite(LidarMeasures.last_lio_update_time)) {
    _state = voxelmap_manager->state_ = state_propagat;
    revokeImuLocked("observation update produced an invalid estimate");
    return reject();
  }
  // A correction is a change of chart, not a second measurement of
  // the same IMU samples. Commit it once, under the same revision lock.
  if (corridor_mapping_) {
    if (!gyro_heading_en_ || lio_only_event_ || LidarMeasures.lio_vio_flg!=VIO ||
        LidarMeasures.measures.empty())
      throw std::runtime_error("Corridor mapping requires a continuous joint LIVO stream");
    Eigen::Isometry3d local=Eigen::Isometry3d::Identity();
    local.linear()=_state.rot_end;
    local.translation()=_state.pos_end;
    publishGyroHeadingLocked(LidarMeasures.measures.back().vio_time,local);
  } else {
    latest_ekf_state = _state;
  }
  ++estimate_generation_;
  if(!imu_en && degenerate_attitude_hold_ && voxelmap_manager->lastUpdateSucceeded()) {
    last_good_att_state_=_state;
    have_last_good_att_=true;
  }
  if (!localization_) lidar_map_inited = true;
  latest_ekf_time = LidarMeasures.last_lio_update_time;
  latest_ekf_acc_norm_ = p_imu->IMU_mean_acc_norm;
  ekf_finish_once = true;
  state_update_flg = true;
  while (!prop_imu_buffer.empty() && stamp2Sec(prop_imu_buffer.front().header.stamp) < latest_ekf_time)
    prop_imu_buffer.pop_front();
  traceStateLocked();
  return true;
}

void LIVMapper::stateEstimationAndMapping() 
{
  switch (LidarMeasures.lio_vio_flg) 
  {
    case VIO:
      handleVIO();
      break;
    case LIO:
    case LO:
      handleLIO();
      break;
  }
}

void LIVMapper::applyDegenerateAttitudeHold()
{
  if (!degenerate_attitude_hold_ || !voxelmap_manager->degenerate_update_ ||
      (!imu_en && !have_last_good_att_)) return;
  // Hold the inertial prediction at this timestamp. Restoring the last
  // measured rotation would undo real turns on every unsupported slice.
  const auto& reference=imu_en ? state_propagat : last_good_att_state_;
  _state.rot_end = reference.rot_end;
  _state.gravity = reference.gravity;
  _state.bias_g = reference.bias_g;
  voxelmap_manager->state_.rot_end = _state.rot_end;
  voxelmap_manager->state_.gravity = _state.gravity;
  voxelmap_manager->state_.bias_g = _state.bias_g;
}

void LIVMapper::updateVisualTracking(double q, double stamp)
{
  auto& m=*voxelmap_manager;
  const auto& cfg=m.config_setting_;
  if(visual_established_ || cfg.force_lio_only_en_) return;
  const bool good=m.lastUpdateSucceeded() && q>0. && q>=cfg.degenerate_visual_q_min_;
  if(sa_vio_cfg.reference_age_s<=0.) {
    visual_established_=good;
    return;
  }
  // An occasional visual-only solve is useful, but cannot establish
  // tracking. Require two consecutive spatially supported joint solves.
  const auto& f=m.fused_last_;
  if(!good || !std::isfinite(stamp) || !f.ok || f.geometric_rank<3 ||
     f.observable_rank!=6 || f.supports<6 ||
     (sa_vio_cfg.local_quality_en && sa_vio->localStats().blocks<3)) {
    visual_ready_streak_=0;
    return;
  }
  if(visual_revision_!=event_revision_ || stamp<=visual_last_good_ ||
     stamp-visual_last_good_>sa_vio_cfg.reference_age_s) visual_ready_streak_=0;
  visual_revision_=event_revision_;
  visual_last_good_=stamp;
  if(++visual_ready_streak_<2) return;
  visual_established_=true;
  sa_vio->setConfig(sa_vio_cfg);
  if(sa_vio2) sa_vio2->setConfig(sa_vio_cfg);
  printf("[ SA-VIO ] tracking established at %.6f, unsupported reference timeout %.3f s\n",
         stamp,sa_vio_cfg.reference_age_s);
}

void LIVMapper::handleVIO()
{
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << std::endl;

  if (!feats_undistort || feats_undistort->empty())
  {
    std::cout << "[ SA-LIVO ] No point!!!" << std::endl;
    recordRejectedFrame("empty_lidar");
    checkLocalizationQuality(true, false);
    return;
  }
    
  double t0 = omp_get_wtime();

  // ---- 1. downsample + world transform (LiDAR scan aligned at the camera
  //         capture time, undistorted by IMU backward propagation) -----------
  downSizeFilterSurf.setClosestToCenter(voxelmap_manager->config_setting_.closest_to_center_en_ &&
                                         voxelmap_manager->refinementReady(state_propagat));
  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);
  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;


  const cv::Mat &img_cur = LidarMeasures.measures.back().img;
  // ---- 2. pre-loop visual information form (ΛV, bV, q) frozen across the
  //         joint InEKF iterations (Algorithm 2 step 1, Sect. VI) -----------
  InfoForm6 LambdaV;
  double q = 0.0;
  if (use_baseline_vio_frontend_ && !baseline_vio_sequential_)
  {
    // Diagnostic front-end: original FAST-LIVO2 VIOManager tracking/Jacobians,
    // accumulated into an information form at the propagated state x0 and
    // fused through SAIF.
    StatesGroup *saved_vio_state = vio_manager->state;
    vio_manager->state = &state_propagat;
    vio_manager->beginInfoForm();
    cv::Mat img_copy = img_cur;
    vio_manager->prepareVisualInfoForm(img_copy, _pv_list, voxelmap_manager->voxel_map_,
                                       LidarMeasures.measures.back().vio_time);
    vio_manager->state = saved_vio_state;
    LambdaV.Lambda = vio_manager->vioLambda();
    LambdaV.b = vio_manager->viob();
    LambdaV.Lambda *= sa_vio_cfg.info_scale;
    LambdaV.b *= sa_vio_cfg.info_scale;
    q = 1.0;
    vio_manager->endInfoForm();
    printf("[ SA-VIO-BASELINE ] |ΛV|=%.4e |bV|=%.4e\n", LambdaV.Lambda.norm(), LambdaV.b.norm());
    // VIOManager keeps the colour image resized to the camera-model
    // resolution (img_rgb); the raw full-res img_cur would be sampled with
    // scaled projection coordinates and offset every pixel by 2x.
    sa_vio->setDebugImage(vio_manager->img_rgb);
  }
  else
  {
    img2_cur_ = cv::Mat();
    const double vio_rel =
        first_lidar_header_time_ > 0.0
            ? (LidarMeasures.measures.back().vio_time - first_lidar_header_time_)
            : 0.0;
    const bool vision_on =
        (sa_vio_cfg.visual_start_s <= 0.0) || (vio_rel >= sa_vio_cfg.visual_start_s);
    if (vision_on && !(corridor_ && corridor_->mode.zero_visual))
    {
      sa_vio->buildVisualInfoForm(img_cur, _state, LambdaV, q, LidarMeasures.measures.back().vio_time);
      // Dual-camera visual fusion (SA extension): sum the second camera's
      // frozen information form into ΛV and gate q by both cameras.
      if (sa_vio2 && popImg2AtTime(LidarMeasures.measures.back().vio_time, img2_cur_))
      {
        InfoForm6 LambdaV2;
        double q2 = 0.0;
        sa_vio2->buildVisualInfoForm(img2_cur_, _state, LambdaV2, q2, LidarMeasures.measures.back().vio_time);
        LambdaV.Lambda += LambdaV2.Lambda;
        LambdaV.b += LambdaV2.b;
        q *= q2;
      }
    }
  }

  if (color_fullres_en_ && !img_cur.empty())
    sa_vio->setDebugImage(img_cur.clone());

  // ---- 3. unified single-loop joint InEKF update (Algorithm 2, Sect. VII) --
  StatesGroup seq_pre_vio_state;
  StatesGroup joint_pre_state;
  bool have_seq_pre_vio_state = false;
  if (use_baseline_vio_frontend_ && baseline_vio_sequential_)
  {
    // Milestone-1 diagnostic: the preceding LIO event already applied the
    // LiDAR update at the camera time; here only the original FAST-LIVO2
    // VIOManager visual update runs (baseline LIVO ordering).
    state_propagat = _state;
    const StatesGroup state_before_vio = _state;
    seq_pre_vio_state = state_before_vio;
    have_seq_pre_vio_state = true;
    cv::Mat img_copy = img_cur;
    vio_manager->processFrame(img_copy, _pv_list, voxelmap_manager->voxel_map_,
                              LidarMeasures.measures.back().vio_time);
    sa_vio->setDebugImage(vio_manager->img_rgb);
  }
  else
  {
    joint_pre_state = state_propagat;
    if (dump_attitude_en_ && !att_dump_opened_)
    {
      att_dump_.open(std::string(ROOT_DIR) + "Log/att_dump_" + seq_name + ".txt");
      att_dump_opened_ = true;
    }
    const V3D att_prop0 = dump_attitude_en_ ? RotMtoEuler(state_propagat.rot_end) : V3D::Zero();
    if (accuracy_zero_visual_) { LambdaV.Lambda.setZero(); LambdaV.b.setZero(); q = 0.; }
    if(corridor_) gateCorridorVision(LambdaV,q);
    estimateJoint(&LambdaV,q);
    if(corridor_) solveCorridor();
    if(recovery_) solveRecovery(accuracy_zero_visual_ || LambdaV.Lambda.isZero() ? 0. : q);
    if (accuracy_trace_) {
      const auto &s = voxelmap_manager->state_;
      accuracy_state_ << std::setprecision(17) << LidarMeasures.measures.back().vio_time;
      for (const V3D* value : {&s.gravity, &s.bias_a, &s.bias_g})
        for (int i=0; i<3; ++i) accuracy_state_ << ',' << (*value)[i];
      accuracy_state_ << ',' << LambdaV.Lambda.norm() << ',' << LambdaV.b.norm() << ',' << q << '\n';
    }
    _state = voxelmap_manager->state_;
    _pv_list = voxelmap_manager->pv_list_;
    applyDegenerateAttitudeHold();
    if (dump_attitude_en_)
    {
      const V3D att_corr0 = RotMtoEuler(_state.rot_end);
      att_dump_ << std::fixed << std::setprecision(6)
                << LidarMeasures.measures.back().vio_time - first_lidar_header_time_ << " "
                << (att_prop0 * 57.2957795).transpose() << " "
                << (att_corr0 * 57.2957795).transpose() << " "
                << ((att_corr0 - att_prop0) * 57.2957795).transpose() << std::endl;
    }
    // One-time velocity bootstrap: the filter starts at zero velocity while the
    // platform is already walking; seed the velocity from the displacement of
    // the first two LiDAR-registered poses to remove the startup ramp bias.
    if (velocity_init_en_ && !velocity_init_done_)
    {
      const double t = LidarMeasures.measures.back().vio_time;
      if (vinit_t0_ < 0.0)
      {
        vinit_t0_ = t;
        vinit_p0_ = _state.pos_end;
      }
      else if (vinit_t1_ < 0.0 && t - vinit_t0_ > 0.05)
      {
        vinit_t1_ = t;
        vinit_p1_ = _state.pos_end;
        const double dt = vinit_t1_ - vinit_t0_;
        if (dt > 1e-3)
        {
          _state.vel_end = (vinit_p1_ - vinit_p0_) / dt;
          _state.cov.block<3, 3>(StateIndex::Velocity, StateIndex::Velocity) =
              Eigen::Matrix3d::Identity() * (0.1 * 0.1);
          printf("[ INIT ] velocity seeded: %.3f %.3f %.3f m/s (dt=%.2f)\n",
                 _state.vel_end[0], _state.vel_end[1], _state.vel_end[2], dt);
        }
        velocity_init_done_ = true;
      }
    }

    // Zero-velocity update: when the estimated speed stays below threshold
    // for a hold window (platform stationary), damp the velocity toward zero
    // so the position does not explode during the stationary corridor end.
    if (zupt_en_)
    {
      const double v = _state.vel_end.norm();
      const double t = LidarMeasures.measures.back().vio_time;
      if (v < zupt_vel_thresh_)
      {
        if (zupt_since_ < 0.0) zupt_since_ = t;
        else if (t - zupt_since_ > zupt_hold_s_)
        {
          _state.vel_end *= 0.8;
          _state.cov.block<3, 3>(StateIndex::Velocity, StateIndex::Velocity) *= 0.8;
        }
      }
      else
      {
        zupt_since_ = -1.0;
      }
    }
  }

  // The per-point lists are populated by the LIO solve (JointStateEstimation
  // / StateEstimation).  In sequential baseline-VIO mode the first image frame
  // can arrive before any LIO event (exp11 bag timing), leaving them empty;
  // guard the map update so the first frame is simply deferred to the next
  // LIO event instead of indexing out of bounds.
  const bool have_lio_lists =
      (voxelmap_manager->pv_list_.size() >= feats_down_body->size()) &&
      (voxelmap_manager->cross_mat_list_.size() >= feats_down_body->size()) &&
      (voxelmap_manager->body_cov_list_.size() >= feats_down_body->size());
  if (corridor_mapping_ && !have_lio_lists)
    throw std::runtime_error("Cannot pair the corridor pose with its LiDAR slice");

  if (!commitEstimate()) {
    if(corridor_) finishCorridor(false);
    if(recovery_) finishRecovery(false);
    const auto& why=voxelmap_manager->rejection_reason_;
    recordRejectedFrame(why.empty()?"commit_failed":why);
    return;
  }
  if(recovery_) recovery_->committed=ros::SteadyTime::now().toNSec();
  if(corridor_) corridor_->committed=ros::SteadyTime::now().toNSec();
  if(!corridor_ || !corridor_->mode.zero_visual) updateVisualTracking(q,LidarMeasures.last_lio_update_time);
  if (!checkLocalizationQuality(true)) {
    recordRejectedFrame("localization_quality");
    return;
  }
  if (!have_seq_pre_vio_state && sa_ba_en_ && sa_ba_output_ == "color")
    baAppendFrame(LambdaV, q);

  if (have_seq_pre_vio_state && pose_output_en && localizationOutputAllowed())
  {
    // Default: baseline saves the LIO pose at the camera time (before the
    // VIO correction); reproduce that semantics so the comparison is
    // apples-to-apples when the baseline trajectory is used as GT.
    // Diagnostic: seq_output_post_vio=true saves the VIO-corrected state
    // at the camera time instead (SA-side A/B only).
    static bool pos_opened_seq = false;
    std::ofstream evoFile;
    if (!pos_opened_seq)
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opened_seq = true;
    }
    else
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
    }
    const StatesGroup &out_state = seq_output_post_vio_ ? _state : seq_pre_vio_state;
    const double out_time = seq_output_post_vio_
                                ? LidarMeasures.measures.back().vio_time
                                : LidarMeasures.last_lio_update_time;
    Eigen::Quaterniond q_(out_state.rot_end);
    evoFile << std::fixed;
    evoFile << out_time << " " << out_state.pos_end[0] << " " << out_state.pos_end[1] << " " << out_state.pos_end[2] << " "
            << q_.x() << " " << q_.y() << " " << q_.z() << " " << q_.w() << std::endl;
  }

  // Colour diagnostic: in sequential mode the VIO-corrected _state can be
  // noisier than the pre-VIO LIO pose (see seq_output_post_vio A/B). Keep the
  // colour projection on the same pose as the saved trajectory when enabled.
  StatesGroup lag_color_state;
  if (seq_color_lag_ && lag_smooth_ > 0 && !lag_poses_.empty())
  {
    lag_color_state.rot_end = lag_poses_.back().R;
    lag_color_state.pos_end = lag_poses_.back().p;
  }
  StatesGroup color_pose_shifted;
  const double t_now = LidarMeasures.last_lio_update_time;
  const bool use_shift = color_pose_shift_s_ != 0.0 && have_prev_color_pose_ &&
                         prev_color_t_ > 0.0 && t_now - prev_color_t_ > 1e-6;
  if (use_shift)
  {
    const double a = std::clamp(color_pose_shift_s_ / (t_now - prev_color_t_), 0.0, 1.0);
    const Sophus::SO3d R0(prev_color_R_), R1(_state.rot_end);
    const Sophus::SO3d dR(R0.inverse() * R1);
    color_pose_shifted.rot_end =
        (R0 * Sophus::SO3d::exp(a * dR.log())).matrix();
    color_pose_shifted.pos_end = prev_color_p_ + a * (_state.pos_end - prev_color_p_);
  }
  const StatesGroup &color_pose =
      use_shift ? color_pose_shifted :
      (seq_color_pre_vio_ && have_seq_pre_vio_state) ? seq_pre_vio_state :
      (seq_color_lag_ && lag_smooth_ > 0 && !lag_poses_.empty()) ? lag_color_state : _state;
  if (pose_output_en && localizationOutputAllowed() && !(use_baseline_vio_frontend_ && baseline_vio_sequential_))
  {
    const auto& output = primaryState();
    Eigen::Quaterniond q_(output.rot_end);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << LidarMeasures.last_lio_update_time << " "
        << output.pos_end[0] << " " << output.pos_end[1] << " " << output.pos_end[2] << " "
        << q_.x() << " " << q_.y() << " " << q_.z() << " " << q_.w();
    traj_lines_.push_back(oss.str());
    traj_times_.push_back(LidarMeasures.last_lio_update_time);
  }

  // ---- fixed-lag sliding-window smoothing (SA extension) -------------------
  if (lag_smooth_ > 0)
  {
    LagPose lp;
    lp.t = LidarMeasures.last_lio_update_time;
    lp.R = _state.rot_end;
    lp.p = _state.pos_end;
    lp.pI.reserve(feats_down_size);
    lp.planes.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
      V3D p_b(feats_down_body->points[i].x, feats_down_body->points[i].y,
              feats_down_body->points[i].z);
      lp.pI.push_back(extR * p_b + extT);
      lp.planes.push_back(voxelmap_manager->plane_cache_[i]);
    }
    lag_poses_.push_back(lp);
    if (lag_poses_.size() >= 2)
    {
      const int n = static_cast<int>(lag_poses_.size());
      Sophus::SE3d T_prev(lag_poses_[n - 2].R, lag_poses_[n - 2].p);
      Sophus::SE3d T_cur(lag_poses_[n - 1].R, lag_poses_[n - 1].p);
      lag_rel0_.push_back(T_prev.inverse() * T_cur);
    }
    while (static_cast<int>(lag_poses_.size()) > lag_smooth_)
    {
      lag_poses_.pop_front();
      lag_rel0_.pop_front();
    }
    lagSmooth();
    // Update the buffered trajectory with the smoothed recent poses.
    const int W = static_cast<int>(lag_poses_.size());
    if (traj_lines_.size() >= static_cast<size_t>(W))
    {
      for (int i = 0; i < W; i++)
      {
        const LagPose &sp = lag_poses_[i];
        Eigen::Quaterniond qs(sp.R);
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6)
            << sp.t << " " << sp.p[0] << " " << sp.p[1] << " " << sp.p[2] << " "
            << qs.x() << " " << qs.y() << " " << qs.z() << " " << qs.w();
        traj_lines_[traj_lines_.size() - W + i] = oss.str();
      }
    }
    writeTrajectory();
  }
  else if (pose_output_en && localizationOutputAllowed() && !(use_baseline_vio_frontend_ && baseline_vio_sequential_))
  {
    writeTrajectory();
  }

  if (!corridor_mapping_) {
    euler_cur = RotMtoEuler(_state.rot_end);
    geoQuat = yh_livo::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));
    publish_odometry(pubOdomAftMapped);
  }

  // ---- 4. Update the local matching map in its continuous chart. ----------
  const M3D R_map = (lag_smooth_ > 0 && !lag_poses_.empty()) ? lag_poses_.back().R : _state.rot_end;
  const V3D p_map = (lag_smooth_ > 0 && !lag_poses_.empty()) ? lag_poses_.back().p : _state.pos_end;
  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(R_map, p_map, feats_down_body, world_lidar);
  if (have_lio_lists)
  {
    for (size_t i = 0; i < world_lidar->points.size(); i++)
    {
      voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
      M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
      const M3D body_cov = voxelmap_manager->body_cov_list_[i];
      const M3D Rwl = R_map * extR;
      const M3D sensor_cov = Rwl * body_cov * Rwl.transpose();
      const M3D full_cov = sensor_cov +
            R_map * point_crossmat * _state.cov.block<3, 3>(0, 0) * point_crossmat.transpose() * R_map.transpose() +
            _state.cov.block<3, 3>(3, 3);
      voxelmap_manager->pv_list_[i].var_nostate = sensor_cov;
      voxelmap_manager->pv_list_[i].var = full_cov;
    }
    map_insert_counter_++;
    const double insert_min_vel = voxelmap_manager->config_setting_.map_insert_min_vel_;
    const double vel_norm = _state.vel_end.norm();
    const bool vel_ok =
        (insert_min_vel <= 0.0) || (vel_norm >= insert_min_vel);
    admitFrame(vel_ok && (map_insert_every_ <= 1 || (map_insert_counter_ % map_insert_every_) == 0));
    if (voxelmap_manager->map_update_blocked_)
    {
      printf("[ MAP-GUARD ] skipped voxel insertion under degeneracy guard\n");
    }
  }
  _pv_list = voxelmap_manager->pv_list_;
  if (use_baseline_vio_frontend_ && !baseline_vio_sequential_)
  {
    vio_manager->updateFrameState(_state);
    cv::Mat img_copy = img_cur;
    vio_manager->finalizeVisualFrame(img_copy, _pv_list, voxelmap_manager->voxel_map_);
  }

  if(!voxelmap_manager->fixed_map_ && voxelmap_manager->config_setting_.map_sliding_en)
  {
    voxelmap_manager->mapSliding();
  }

  // ---- 5. advance the visual sliding window with the current frame ---------
  // Diagnostic: anchor visual observations on accumulated map planes (averaged
  // over scans) instead of the current frame's LiDAR points, which inherit the
  // per-frame pose bias.  Map planes are world-grid sampled to bound the count.
  std::vector<pointWithVar> map_anchor_pv;
  const std::vector<pointWithVar> *visual_pv = &_pv_list;
  if (sa_vio_cfg.visual_anchor_from_map)
  {
    std::vector<VoxelPlane> map_planes;
    voxelmap_manager->collectMapPlanes(map_planes);
    std::unordered_map<int64_t, uint8_t> seen_cell;
    const double grid = 0.8;
    for (const auto &pl : map_planes)
    {
      if (!pl.is_plane_) continue;
      const int64_t cx = static_cast<int64_t>(std::floor(pl.center_[0] / grid));
      const int64_t cy = static_cast<int64_t>(std::floor(pl.center_[1] / grid));
      const int64_t cz = static_cast<int64_t>(std::floor(pl.center_[2] / grid));
      const int64_t key = (cx * 73856093) ^ (cy * 19349663) ^ (cz * 83492791);
      if (seen_cell.count(key)) continue;
      seen_cell[key] = 1;
      pointWithVar pv;
      pv.point_w = pl.center_;
      pv.normal = pl.normal_;
      pv.var = pl.plane_var_.block<3, 3>(0, 0);
      pv.var_nostate = pv.var;
      pv.body_var = pv.var;
      map_anchor_pv.push_back(pv);
    }
    printf("[ SA-VIO-MAP ] visual_anchor_from_map: map_planes=%zu anchor_pts=%zu\n",
           map_planes.size(), map_anchor_pv.size());
    visual_pv = &map_anchor_pv;
  }
  if(!corridor_ || corridor_->mode.mode=="shadow" || (!corridor_->mode.zero_visual && !voxelmap_manager->map_update_blocked_ && voxelmap_manager->lastUpdateSucceeded()))
    sa_vio->advanceWindow(img_cur, _state, *visual_pv, LidarMeasures.measures.back().vio_time);
  sa_vio->printStatus();
  if (sa_vio2 && !img2_cur_.empty())
  {
    sa_vio2->advanceWindow(img2_cur_, _state, *visual_pv, LidarMeasures.measures.back().vio_time);
    sa_vio2->printStatus();
  }
  // Make any new visual reference available to the BA pose at this timestamp.
  if (sa_ba_en_ && static_cast<int>(ba_window_.size()) >= 2)
    ba_ok_ = baRun();
  else
    ba_ok_ = false;
  ++processed_vio_frames_;
  ROS_INFO("[ PIPELINE ] processed VIO frame: %zu time: %.9f",
              processed_vio_frames_, LidarMeasures.measures.back().vio_time);

  // ---- 6. publishing -------------------------------------------------------
  if (corridor_mapping_) {
    // Publish the global scan, TF and odometry together after admission.
    const Eigen::Quaterniond q(primaryState().rot_end);
    geoQuat.x=q.x(); geoQuat.y=q.y(); geoQuat.z=q.z(); geoQuat.w=q.w();
    publish_odometry(pubOdomAftMapped);
  } else {
    PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
    if(voxelmap_manager->map_update_blocked_)
      laserCloudFullRes.reset(new PointCloudXYZI);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
      const auto &point_l = laserCloudFullRes->points[i];
      const V3D p_i = extR * V3D(point_l.x, point_l.y, point_l.z) + extT;
      const V3D p_w = color_pose.rot_end * p_i + color_pose.pos_end;
      auto &po = laserCloudWorld->points[i];
      po.x = p_w(0); po.y = p_w(1); po.z = p_w(2); po.intensity = point_l.intensity;
    }
    *pcl_w_wait_pub = *laserCloudWorld;

    // Exactly one colour attempt and one append for this immutable frame block.
    ColorFrameSnapshot color_frame;
    color_frame.lidar_cloud = laserCloudFullRes;
    color_frame.world_point_pose = color_baseline_pairing_en_ ? joint_pre_state : color_pose;
    color_frame.camera_projection_pose = color_pose;
    color_frame.image_time = LidarMeasures.measures.back().vio_time;
    color_frame.cloud_time = LidarMeasures.last_lio_update_time;
    if (pcd_save_en && color_delay_frames_ < 0)
    {
      // Opposite temporal alignment: colour the current LiDAR frame with the
      // previous camera image (equivalent to a -1 frame colour delay).
      const cv::Mat current_image = sa_vio->debugImage();
      if (prev_color_image_.empty())
      {
        color_frame.image = current_image.clone();
      }
      else if (color_prev_mix_ > 0.0)
      {
        cv::addWeighted(prev_color_image_, 1.0 - color_prev_mix_,
                        current_image, color_prev_mix_, 0.0, color_frame.image);
      }
      else
      {
        color_frame.image = prev_color_image_;
      }
      prev_color_image_ = current_image.clone();
    }
    else if (pcd_save_en && color_delay_frames_ > 0)
    {
      applyBaColorPose(color_frame);
      // Reference FAST-LIVO2 uses img_time_offset=+0.1 s, i.e. each LiDAR
      // frame is coloured with the following camera image. Delay the previous
      // frame until the next image arrives, keeping the estimator at 0 offset.
      if (pending_color_frame_.lidar_cloud)
      {
        pending_color_frame_.image = sa_vio->debugImage().clone();
        if (color_future_pose_en_)
          pending_color_frame_.camera_projection_pose = color_frame.camera_projection_pose;
        colorizeAndSave(pending_color_frame_);
      }
      pending_color_frame_ = color_frame;
    }
    else if (pcd_save_en)
    {
      color_frame.image = sa_vio->debugImage().clone();
    }

    // Bound the delay even when sparse scans do not enter the BA window.
    if (pcd_save_en && sa_ba_en_ && sa_ba_window_>=2 && color_delay_frames_ <= 0)
    {
      // feats_undistort is mutated in place by the next event; deep-copy the
      // cloud so queued frames keep their own point set.
      color_frame.lidar_cloud =
          PointCloudXYZI::Ptr(new PointCloudXYZI(*color_frame.lidar_cloud));
      ba_color_queue_.push_back(color_frame);
      while (static_cast<int>(ba_color_queue_.size()) >= sa_ba_window_)
      {
        ColorFrameSnapshot f = ba_color_queue_.front();
        ba_color_queue_.pop_front();
        applyBaColorPose(f);
        colorizeAndSave(f);
      }
    }
    else if (color_delay_frames_ <= 0)
    {
      colorizeAndSave(color_frame);
    }

    // Save the current (post-joint) pose for the next frame's colour-pose shift.
    prev_color_R_ = _state.rot_end;
    prev_color_p_ = _state.pos_end;
    prev_color_t_ = t_now;
    have_prev_color_pose_ = true;

    publish_frame_world(pubLaserCloudFullRes, sa_vio);
  }
  publish_img_rgb(pubImage, sa_vio);
  if (pub_effect_point_en) publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_);
  if (voxelmap_manager->config_setting_.is_pub_plane_map_) voxelmap_manager->pubVoxelMap();
  publish_path(pubPath);
  publish_mavros(mavros_pose_publisher);

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (omp_get_wtime() - t0) / frame_num;

  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                      SA-LIVO Joint Update Time            |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Total (incl. VIO pre-loop)", omp_get_wtime() - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
  if(corridor_) finishCorridor(true);
  if(recovery_) finishRecovery(true);
  recordLivoFrame(LambdaV, q, (omp_get_wtime()-t0)*1000.0);
}

void LIVMapper::handleLIO() 
{    
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << endl;
           
  if (!feats_undistort || feats_undistort->empty())
  {
    std::cout << "[ LIO ]: No point!!!" << std::endl;
    checkLocalizationQuality(false, false);
    return;
  }

  double t0 = omp_get_wtime();

  downSizeFilterSurf.setClosestToCenter(voxelmap_manager->config_setting_.closest_to_center_en_ &&
                                         voxelmap_manager->refinementReady(state_propagat));
  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);
  
  double t_down = omp_get_wtime();

  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;
  

  double t1 = omp_get_wtime();

  if (baseline_vio_sequential_ && baseline_lio_state_estimation_)
    voxelmap_manager->StateEstimation(state_propagat);  // original FAST-LIVO2 LIO
  else
  {
    if (dump_attitude_en_ && !att_dump_opened_)
    {
      att_dump_.open(std::string(ROOT_DIR) + "Log/att_dump_" + seq_name + ".txt");
      att_dump_opened_ = true;
    }
    const V3D att_prop1 = dump_attitude_en_ ? RotMtoEuler(state_propagat.rot_end) : V3D::Zero();
    estimateJoint(nullptr,0.);  // SA-LIVO: LIO-only joint update (SAIF-gated)
    if (dump_attitude_en_)
    {
      const V3D att_corr1 = RotMtoEuler(voxelmap_manager->state_.rot_end);
      att_dump_ << std::fixed << std::setprecision(6)
                << LidarMeasures.last_lio_update_time - first_lidar_header_time_ << " "
                << (att_prop1 * 57.2957795).transpose() << " "
                << (att_corr1 * 57.2957795).transpose() << " "
                << ((att_corr1 - att_prop1) * 57.2957795).transpose() << std::endl;
    }
  }
  _state = voxelmap_manager->state_;
  _pv_list = voxelmap_manager->pv_list_;
  applyDegenerateAttitudeHold();
  if (!commitEstimate() || !checkLocalizationQuality(false)) return;

  double t2 = omp_get_wtime();

  if (pose_output_en && localizationOutputAllowed() && slam_mode_ != LIVO)
  {
    static bool pos_opend = false;
    static int ocount = 0;
    std::ofstream outFile, evoFile;
    if (!pos_opend) 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opend = true;
      if (!evoFile.is_open()) ROS_ERROR("open fail\n");
    } 
    else 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
      if (!evoFile.is_open()) ROS_ERROR("open fail\n");
    }
    Eigen::Matrix4d outT;
    Eigen::Quaterniond q(_state.rot_end);
    evoFile << std::fixed;
    evoFile << LidarMeasures.last_lio_update_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }
  
  euler_cur = RotMtoEuler(_state.rot_end);
  geoQuat = yh_livo::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));
  publish_odometry(pubOdomAftMapped);

  double t3 = omp_get_wtime();

  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);
  for (size_t i = 0; i < world_lidar->points.size(); i++) 
  {
    voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
    const M3D body_cov = voxelmap_manager->body_cov_list_[i];
    const M3D Rwl = _state.rot_end * extR;
    const M3D sensor_cov = Rwl * body_cov * Rwl.transpose();
    const M3D full_cov = sensor_cov +
          _state.rot_end * point_crossmat * _state.cov.block<3, 3>(0, 0) * point_crossmat.transpose() * _state.rot_end.transpose() +
          _state.cov.block<3, 3>(3, 3);
    voxelmap_manager->pv_list_[i].var_nostate = sensor_cov;
    voxelmap_manager->pv_list_[i].var = full_cov;
  }
  admitFrame();
  if (!voxelmap_manager->fixed_map_ && !voxelmap_manager->map_update_blocked_)
  {
    std::cout << "[ LIO ] Update Voxel Map" << std::endl;
  }
  else
  {
    std::cout << "[ MAP-GUARD ] skipped voxel insertion under degeneracy guard" << std::endl;
  }
  _pv_list = voxelmap_manager->pv_list_;
  
  double t4 = omp_get_wtime();

  if(!voxelmap_manager->fixed_map_ && voxelmap_manager->config_setting_.map_sliding_en)
  {
    voxelmap_manager->mapSliding();
  }
  
  PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
  if(voxelmap_manager->map_update_blocked_)
    laserCloudFullRes.reset(new PointCloudXYZI);
  int size = laserCloudFullRes->points.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) 
  {
    RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
  }
  *pcl_w_wait_pub = *laserCloudWorld;

  // Do not colour an LIO frame with sa_vio->debugImage(): in LIVO mode that
  // image belongs to the previous VIO event, so image/pose/point timestamps
  // differ.  FAST-LIVO2 likewise colours only from handleVIO().  LIO-only
  // operation keeps the intensity-map save path below.

  if (!img_en || lio_only_event_) publish_frame_world(pubLaserCloudFullRes, sa_vio);
  if (pub_effect_point_en) publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_);
  if (voxelmap_manager->config_setting_.is_pub_plane_map_) voxelmap_manager->pubVoxelMap();
  publish_path(pubPath);
  publish_mavros(mavros_pose_publisher);

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;
  if (evaluation_enabled_) {
    const auto q = getTrackingQuality(false);
    if (accuracy_trace_ && slam_mode_ == ONLY_LIO) {
      sa_loop::Pose pose = sa_loop::Pose::Identity();
      pose.linear() = _state.rot_end; pose.translation() = _state.pos_end;
      sa_loop::writePose(livo_trajectory_stream_, q.stamp, pose);
      accuracy_state_ << std::setprecision(17) << q.stamp;
      for (const V3D* v : {&_state.gravity, &_state.bias_a, &_state.bias_g})
        for (int i=0; i<3; ++i) accuracy_state_ << ',' << (*v)[i];
      accuracy_state_ << ",0,0,0\n";
    }
    evaluation_stream_ << std::fixed << std::setprecision(9) << q.stamp << ',' << q.points << ','
      << q.matches << ',' << q.raw_rms << ',' << q.gated_rms << ',' << q.degenerate << ','
      << voxelmap_manager->map_update_blocked_ << ',' << q.finite << ',' << (t4-t0)*1000 << '\n';
  }

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp, aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n",
  //         t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::savePCD() 
{
  if (corridor_mapping_) { corridor_mapping_->save(); return; }
  // Flush any BA-delayed colour frames still in the queue at shutdown.
  if (sa_ba_en_)
  {
    while (!ba_color_queue_.empty())
    {
      ColorFrameSnapshot f = ba_color_queue_.front();
      ba_color_queue_.pop_front();
      applyBaColorPose(f);
      colorizeAndSave(f);
    }
  }
  if (color_delay_frames_ > 0 && pending_color_frame_.lidar_cloud)
  {
    // Flush the last delayed frame with the final image (no next frame exists).
    pending_color_frame_.image = sa_vio->debugImage().clone();
    colorizeAndSave(pending_color_frame_);
    pending_color_frame_.lidar_cloud.reset();
  }
  if (pcd_save_en && (pcl_wait_save->points.size() > 0 || pcl_wait_save_intensity->points.size() > 0) && pcd_save_interval < 0) 
  {
    // File names carry the seq_name so different runs (LIVO vs LIO-only,
    // different offsets/ablation configs) do not overwrite each other.
    std::string raw_points_dir = std::string(ROOT_DIR) + "Log/PCD/" + seq_name + "_all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "Log/PCD/" + seq_name + "_all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en)
    {
      // Write the raw (strided) cloud first so the deliverable exists even if
      // the voxel filter is slow on very large maps.
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save);
      saveMapMetadata(raw_points_dir);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir
                << " with point count: " << pcl_wait_save->points.size() << RESET << std::endl;
      const auto downsampled_cloud = yh_livo::sparseVoxelFilter(*pcl_wait_save, filter_size_pcd);

      pcd_writer.writeBinary(downsampled_points_dir, downsampled_cloud);
      saveMapMetadata(downsampled_points_dir); // Save the downsampled point cloud data
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir 
                << " with point count after filtering: " << downsampled_cloud.size() << RESET << std::endl;

      if(colmap_output_en)
      {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud.size(); ++i)
        {
            const auto& point = downsampled_cloud[i];
            fout_points << i << " "
                        << std::fixed << std::setprecision(6)
                        << point.x << " " << point.y << " " << point.z << " "
                        << static_cast<int>(point.r) << " "
                        << static_cast<int>(point.g) << " "
                        << static_cast<int>(point.b) << " "
                        << 0 << std::endl;
        }
      }
    }
    else
    {      
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity);
      saveMapMetadata(raw_points_dir);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save_intensity->points.size() << RESET << std::endl;
    }
  }
}

void LIVMapper::run()
{
  bool wait_for_observer = false;
  readRosParam<bool>(node, "evaluation/pose_validity_wait_for_observer", wait_for_observer, false);
  if (wait_for_observer && pose_trace_stream_.is_open()) {
    const auto deadline = ros::WallTime::now() + ros::WallDuration(5.);
    ros::WallRate connection_rate(50.);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      std::string ready;
      if (node.getParam("evaluation/pose_validity_observer_ready", ready) && ready == pose_trace_session_) break;
      ros::spinOnce();
      connection_rate.sleep();
    }
  }
  ros::WallRate rate(5000);
  std::thread direct_feeder;
  struct JoinFeeder
  {
    std::thread &thread;
    std::atomic<bool> &stop;
    ~JoinFeeder() { stop = true; if (thread.joinable()) thread.join(); }
  } join_feeder{direct_feeder, direct_stop_};
  int tail_sync_fail = 0;
  if (!direct_bag_path_.empty())
  {
    ROS_INFO("[ DIRECT BAG ] in-process replay: %s", direct_bag_path_.c_str());
    direct_feeder = std::thread([this]() { feedDirectBag(); });
  }
  while (ros::ok()) 
  {
    ros::spinOnce();
    flushPoseTrace();
    if (!localization_ && imu_discontinuous_) {
      std::lock_guard<std::mutex> lock(mtx_buffer);
      if (lidar_map_inited) {
        if (corridor_mapping_)
          throw std::runtime_error(std::string("Corridor mapping interrupted: ") + imu_rejection_reason_);
        if (!imu_wait_reported_) ROS_ERROR("IMU continuity lost in mapping; restart to establish a new map session");
        imu_wait_reported_ = true;
        if (!direct_bag_path_.empty()) break;
      } else {
        p_imu->Reset();
        _state = state_propagat = StatesGroup();
        voxelmap_manager->state_ = _state;
        feats_undistort->clear();
        gravity_align_finished = false;
        heading_samples_.clear();
        gyro_heading_=yh_livo::GyroHeading{};
        inertial_offset_=yh_livo::InertialOffset{};
        corridor_offset_=yh_livo::InertialOffset{yh_livo::InertialOffset::Profile::Corridor};
        using Profile=yh_livo::CorridorPoseField::Profile;
        corridor_field_=yh_livo::CorridorPoseField{corridor_mapping_ ? Profile::Mapping : Profile::Diagnostic};
        is_first_frame = false;
        paired_vio_valid_ = false;
        imu_discontinuous_ = false;
        LidarMeasures = LidarMeasureGroup();
        lidar_pushed = false;
      }
    }
    if (!localization_ && imu_discontinuous_) {
      if (direct_done_) break;
      rate.sleep();
      continue;
    }
    if (processLocalization())
    {
      if (direct_done_ && !localization_->workerBusy())
      {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        if (lid_raw_data_buffer.empty() || imu_buffer.empty()) break;
        double scan_end=lid_header_time_buffer.front();
        for(const auto& point:*lid_raw_data_buffer.front())
          if(std::isfinite(point.curvature))
            scan_end=std::max(scan_end,lid_header_time_buffer.front()+double(point.curvature)/1000.);
        if(last_timestamp_imu<scan_end) {
          ROS_WARN("[ DIRECT BAG ] trailing LiDAR scan has no IMU coverage; replay finished");
          break;
        }
      }
      rate.sleep();
      continue;
    }
    if (!sync_packages(LidarMeasures)) 
    {
      // Deterministic batch replay: once the feeder has finished and all
      // buffered data has been drained, exit the run loop so savePCD() runs.
      if (direct_done_)
      {
        size_t n_lid = 0, n_img = 0;
        {
          std::lock_guard<std::mutex> lk(mtx_buffer);
          n_lid = lid_raw_data_buffer.size();
          n_img = img_buffer.size();
        }
        // Once the feeder is done, an event needs both a LiDAR scan and an
        // image. If either stream is exhausted, no further LIO/VIO event can
        // occur; trailing data in the other stream (or leftover IMU) is
        // unprocessable and must not block the final save.
        if ((lidar_en && n_lid == 0) || (img_en && n_img == 0)) break;
        // Feeder done but both streams still have data that cannot be paired
        // (e.g. trailing camera frames ahead of the last LiDAR scan). Give the
        // sync a short window, then finalise so PCD saving is not blocked.
        if (++tail_sync_fail >= 10000) break;  // ~2 s at 5000 Hz
      }
      else
      {
        tail_sync_fail = 0;
      }
      rate.sleep();
      continue;
    }
    handleFirstFrame();

    if (slam_mode_ == LIVO && LidarMeasures.lio_vio_flg == VIO)
    {
      // The immediately preceding LIO event already propagated the state and
      // undistorted the camera-time cloud. Keep that immutable cloud/state and
      // perform the one joint LiDAR-visual update now.
      if (paired_vio_valid_ && !imu_discontinuous_ && !localization_clock_reset_ && !localization_buffer_overrun_)
        stateEstimationAndMapping();
      else recordRejectedFrame("invalid_pair");
      paired_vio_valid_ = false;
    }
    else
    {
      const auto imu_result=processImu();
      if (imu_result != ImuProcess::Result::Propagated) {
        recordRejectedFrame(imu_result==ImuProcess::Result::Initializing?"initializing":"imu_rejected");
        if (!LidarMeasures.measures.empty()) LidarMeasures.measures.back().img.release();
        LidarMeasures.lio_vio_flg = WAIT;
        lidar_pushed = false;
        continue;
      }
      if (slam_mode_ == LIVO && LidarMeasures.lio_vio_flg == LIO && !use_dual_event_ && !lio_only_event_)
        continue;  // single-joint mode: LIO event is preprocessing only
      stateEstimationAndMapping();
    }
  }
  direct_stop_ = true;
  if (direct_feeder.joinable()) direct_feeder.join();
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    auto log_headers = [](const char* stream, const InputHeaders& headers) {
      std::cout << "[ SENSOR INPUT ] " << stream << " count=" << headers.count
                << " first_ns=" << headers.first_ns << " last_ns=" << headers.last_ns
                << " stamp_hash=" << headers.stamp_hash << '\n';
    };
    log_headers("camera", camera_headers_);
    log_headers("lidar", lidar_headers_);
    log_headers("imu", imu_headers_);
    std::cout << "[ CAMERA INPUT ] queued=" << primary_images_queued_
              << " rate_filtered=" << rate_filtered_images_
              << " queue_evictions=" << camera_queue_evictions_ << std::endl;
  }
  // The direct feeder can revoke the last frame between the loop's
  // continuity check and EOF. Do not mark a truncated run as complete.
  if (corridor_mapping_ && (direct_failed_ || (lidar_map_inited && imu_discontinuous_)))
    throw std::runtime_error(direct_failed_ ? "Direct corridor replay failed" :
                             std::string("Corridor mapping interrupted: ") + imu_rejection_reason_);
  if (loop_backend_) {
    loop_backend_->finish();
    const auto optimized_map = evaluation_output_dir_ + "/optimized_map.pcd";
    if (!p_imu->imu_need_init && std::filesystem::exists(optimized_map)) {
      const auto gravity=loop_backend_->refinedGravity();
      saveMapMetadata(optimized_map,gravity.isZero() ? nullptr : &gravity);
    }
  }
  livo_quality_stream_.flush();
  livo_trajectory_stream_.flush();
  if(heading_stream_.is_open()) heading_stream_.flush();
  if(inertial_stream_.is_open()) inertial_stream_.flush();
  savePCD();
  if (!direct_failed_) {
    flushPoseTrace(true);
    // Leave the publishers alive until the validation subscriber has drained
    // the final enqueue. An incomplete run is still visible in its ledger.
    if (wait_for_observer && pose_trace_stream_.is_open()) {
      const auto deadline = ros::WallTime::now() + ros::WallDuration(3.);
      ros::WallRate drain_rate(50.);
      while (ros::ok() && ros::WallTime::now() < deadline) {
        std::string drained;
        if (node.getParam("evaluation/pose_validity_observer_drained", drained) &&
            drained == pose_trace_session_) break;
        drain_rate.sleep();
      }
    }
  }
  if (direct_failed_) throw std::runtime_error("Direct bag replay failed; see the error above.");
}

namespace {
template <typename MessageT, typename CallbackT>
void dispatchBagMessage(const rosbag::MessageInstance &record, CallbackT callback)
{
  const auto message = record.instantiate<MessageT>();
  if (!message)
    throw std::runtime_error("Unexpected message type on " + record.getTopic() + ": " + record.getDataType());
  callback(message);
}
}

void LIVMapper::feedDirectBag()
{
  try
  {
    rosbag::Bag bag(direct_bag_path_, rosbag::bagmode::Read);
    std::vector<std::string> topics;
    if (imu_en) topics.push_back(imu_topic);
    if (lidar_en) topics.push_back(lid_topic);
    if (img_en) topics.push_back(img_topic);
    if (img_en && !img2_topic_.empty()) topics.push_back(img2_topic_);
    std::string auxiliary_topic;
    std::vector<sa_loop::AccelerationSample> auxiliary;
    if (loop_backend_) node.getParam("loop_closure/lidar_imu_topic",auxiliary_topic);
    if (!auxiliary_topic.empty()) {
      if (auxiliary_topic==imu_topic) throw std::invalid_argument("auxiliary IMU must be independent");
      topics.push_back(auxiliary_topic);
    }
    rosbag::View view(bag, rosbag::TopicQuery(topics));
    size_t n_imu = 0, n_lid = 0, n_img = 0;
    for (const auto &record : view)
    {
      if (!ros::ok() || direct_stop_) break;
      while(ros::ok() && !direct_stop_)
      {
        bool full;
        { std::lock_guard<std::mutex> lock(mtx_buffer);
          const size_t lidar_limit=localization_config_.enabled ? localization_config_.max_lidar_buffer : 40;
          const size_t imu_limit=localization_config_.enabled ? localization_config_.max_imu_buffer : 4000;
          // Permit IMUs to reach a pending scan end even when the LiDAR queue
          // is full. Only the incoming stream applies its own queue bound.
          full=(record.getTopic()==lid_topic && lid_raw_data_buffer.size()>=lidar_limit) ||
               (record.getTopic()==imu_topic && imu_buffer.size()>=imu_limit); }
        if(!(localization_config_.enabled && direct_localization_pause_) && !full) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if(direct_stop_) break;
      const auto &topic = record.getTopic();
      if (topic == imu_topic && imu_en)
      {
        dispatchBagMessage<sensor_msgs::Imu>(record, [this](const auto &m) { imu_cbk(m); });
        ++n_imu;
      }
      else if (topic == auxiliary_topic)
      {
        dispatchBagMessage<sensor_msgs::Imu>(record,[&](const auto& m){
          const auto& a=m->linear_acceleration;
          auxiliary.push_back({m->header.stamp.toSec(),extR*Eigen::Vector3d(a.x,a.y,a.z)});
        });
      }
      else if (topic == lid_topic && lidar_en)
      {
        if (p_pre->lidar_type == AVIA)
          dispatchBagMessage<livox_ros_driver2::CustomMsg>(record, [this](const auto &m) { livox_pcl_cbk(m); });
        else
          dispatchBagMessage<sensor_msgs::PointCloud2>(record, [this](const auto &m) { standard_pcl_cbk(m); });
        ++n_lid;
      }
      else if (topic == img_topic && img_en)
      {
        if (img_compressed_en)
          dispatchBagMessage<sensor_msgs::CompressedImage>(record, [this](const auto &m) { img_compressed_cbk(m); });
        else
          dispatchBagMessage<sensor_msgs::Image>(record, [this](const auto &m) { img_cbk(m); });
        ++n_img;
      }
      else if (topic == img2_topic_ && img_en)
      {
        dispatchBagMessage<sensor_msgs::Image>(record, [this](const auto &m) { img2_cbk(m); });
        ++n_img;
      }
    }
    if (!auxiliary_topic.empty()) {
      if(auxiliary.empty()) ROS_WARN("No LiDAR IMU samples on %s, using original graph",auxiliary_topic.c_str());
      else loop_backend_->setAuxiliaryImu(std::move(auxiliary));
    }
    ROS_INFO("[ DIRECT BAG ] finished: imu=%zu lidar=%zu img=%zu", n_imu, n_lid, n_img);
  }
  catch (const std::exception &error)
  {
    ROS_ERROR("[ DIRECT BAG ] %s", error.what());
    direct_failed_ = true;
  }
  direct_done_ = true;
}

ros::Time LIVMapper::measurementStamp() const
{
  if (!LidarMeasures.measures.empty())
  {
    const auto &measure = LidarMeasures.measures.back();
    if (corridor_mapping_ && LidarMeasures.lio_vio_flg == VIO) {
      const int64_t header = measure.image_header_ns;
      const int64_t shift = measure.image_correction_ns;
      constexpr int64_t end = (int64_t(std::numeric_limits<uint32_t>::max())+1)*1000000000LL;
      if (header < 0 || header >= end || shift < -header || shift >= end-header)
        throw std::invalid_argument("Corridor image time outside ROS clock range");
      ros::Time stamp;
      stamp.fromNSec(static_cast<uint64_t>(header+shift));
      return stamp;
    }
    return sec2Stamp(std::max(measure.lio_time, measure.vio_time));
  }
  return sec2Stamp(std::max(0.0, LidarMeasures.last_lio_update_time));
}

void LIVMapper::writeTrajectory()
{
  if (!pose_output_en || traj_lines_.empty()) return;
  std::ofstream f(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
  if (!f.is_open()) return;
  for (const auto &line : traj_lines_) f << line << "\n";
}

void LIVMapper::lagSmooth()
{
  const int W = static_cast<int>(lag_poses_.size());
  if (W < 2 || lag_smooth_ <= 0 || lag_iters_ <= 0) return;
  const int dim = 6 * W;
  const double eps = 1e-6;

  for (int it = 0; it < lag_iters_; it++)
  {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(dim, dim);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(dim);

    // LiDAR point-to-plane residuals against the shared map planes.
    for (int i = 0; i < W; i++)
    {
      LagPose &lp = lag_poses_[i];
      for (size_t j = 0; j < lp.pI.size(); j++)
      {
        if (!lp.planes[j].valid) continue;
        const V3D &n = lp.planes[j].normal;
        const double d = lp.planes[j].d;
        const double sig = std::max(lp.planes[j].sigma2, 1e-6);
        const V3D A = lp.R * lp.pI[j];
        const double r0 = n.dot(A + lp.p) + d;
        Eigen::Matrix<double, 1, 6> J;
        for (int k = 0; k < 3; k++)
        {
          V3D e = V3D::Zero();
          e[k] = 1.0;
          V3D A2 = (lp.R * Exp(e, eps)) * lp.pI[j];
          J(0, k) = ((n.dot(A2 + lp.p) + d) - r0) / eps;
          V3D p2 = lp.p + eps * e;
          J(0, k + 3) = ((n.dot(A + p2) + d) - r0) / eps;
        }
        const double w = 1.0 / sig;
        H.block<6, 6>(6 * i, 6 * i) += w * J.transpose() * J;
        g.segment<6>(6 * i) += w * J.transpose() * r0;
      }
    }

    // Odometry priors: keep relative transforms at the filter's original values.
    for (int i = 0; i + 1 < W; i++)
    {
      const Sophus::SE3d rel0 = lag_rel0_[i];
      const double w = lag_odom_weight_;
      auto eof = [&](const M3D &Ra, const V3D &pa, const M3D &Rb, const V3D &pb)
      {
        Sophus::SE3d Ta(Ra, pa);
        Sophus::SE3d Tb(Rb, pb);
        return (Ta.inverse() * Tb * rel0.inverse()).log();
      };
      const M3D &Ra = lag_poses_[i].R;
      const V3D &pa = lag_poses_[i].p;
      const M3D &Rb = lag_poses_[i + 1].R;
      const V3D &pb = lag_poses_[i + 1].p;
      Eigen::Matrix<double, 6, 1> e0 = eof(Ra, pa, Rb, pb);
      Eigen::Matrix<double, 6, 12> J = Eigen::Matrix<double, 6, 12>::Zero();
      for (int k = 0; k < 6; k++)
      {
        V3D e = V3D::Zero();
        e[k] = 1.0;
        if (k < 3)
        {
          J.col(k) = (eof(Ra * Exp(e, eps), pa, Rb, pb) - e0) / eps;
          J.col(6 + k) = (eof(Ra, pa, Rb * Exp(e, eps), pb) - e0) / eps;
        }
        else
        {
          J.col(k) = (eof(Ra, pa + eps * e, Rb, pb) - e0) / eps;
          J.col(6 + k) = (eof(Ra, pa, Rb, pb + eps * e) - e0) / eps;
        }
      }
      H.block<12, 12>(6 * i, 6 * i) += w * J.transpose() * J;
      g.segment<12>(6 * i) += w * J.transpose() * e0;
    }

    Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
    if (ldlt.info() != Eigen::Success) break;
    const Eigen::VectorXd dx = -ldlt.solve(g);
    if (!dx.allFinite()) break;
    for (int i = 0; i < W; i++)
    {
      const Eigen::Matrix<double, 6, 1> d = dx.segment<6>(6 * i);
      lag_poses_[i].R = lag_poses_[i].R * Exp(V3D(d.head<3>()));
      lag_poses_[i].p += d.tail<3>();
    }
  }
}

bool LIVMapper::applyBaColorPose(ColorFrameSnapshot &frame) const
{
  if (!sa_ba_en_ || !ba_ok_) return false;
  // A skipped BA pose must keep its original pose, including at shutdown.
  for (const auto &pose:ba_window_) {
    if (pose.t!=frame.cloud_time) continue;
    frame.world_point_pose.rot_end=frame.camera_projection_pose.rot_end=pose.R;
    frame.world_point_pose.pos_end=frame.camera_projection_pose.pos_end=pose.p;
    return true;
  }
  return false;
}

void LIVMapper::baAppendFrame(const InfoForm6 &info, double q)
{
  if (feats_down_size < 8) return;
  BaFrame f;
  f.t = LidarMeasures.last_lio_update_time;
  f.R0 = _state.rot_end;
  f.p0 = _state.pos_end;
  f.R = f.R0;
  f.p = f.p0;
  f.pI.reserve(feats_down_size);
  f.planes.reserve(feats_down_size);
  for (int i = 0; i < feats_down_size; i++)
  {
    V3D p_b(feats_down_body->points[i].x, feats_down_body->points[i].y,
            feats_down_body->points[i].z);
    f.pI.push_back(extR * p_b + extT);
    f.planes.push_back(voxelmap_manager->plane_cache_[i]);
  }
  f.q = q;
  f.has_vis = (q > 0.0);
  if (f.has_vis)
  {
    // The joint filter already moved away from the frozen visual tangent.
    // Anchor the remaining gradient at the committed pose. BA always uses
    // body-frame rotation increments, including with a world-frame filter.
    f.info = rebaseFrozenInfo(info, (_state - state_propagat).head<6>());
    if (g_right_invariant_en)
    {
      Eigen::Matrix<double,6,6> basis=Eigen::Matrix<double,6,6>::Identity();
      basis.topLeftCorner<3,3>()=f.R0;
      f.info.Lambda=basis.transpose()*f.info.Lambda*basis;
      f.info.b=basis.transpose()*f.info.b;
    }
  }
  if (!ba_window_.empty())
  {
    const BaFrame &prev = ba_window_.back();
    Sophus::SE3d Ta(prev.R0, prev.p0);
    Sophus::SE3d Tb(f.R0, f.p0);
    ba_rel0_.push_back(Ta.inverse() * Tb);
  }
  ba_window_.push_back(std::move(f));
  if (static_cast<int>(ba_window_.size()) > sa_ba_window_)
  {
    ba_window_.pop_front();
    ba_rel0_.pop_front();
  }
}

bool LIVMapper::baRun()
{
  const int W = static_cast<int>(ba_window_.size());
  if (W < 2 || sa_ba_iters_ <= 0) return false;
  const int dim = 6 * W;
  const double eps = 1e-6;
  const double tau_L = voxelmap_manager->config_setting_.chi2_thres_;
  const double anchor_w = std::max(sa_ba_anchor_weight_, 0.0);

  // Both timestamps come from the same camera event. Duplicate suppression,
  // expiry and sparse LiDAR slices can make the windows skip different frames.
  std::vector<const SAWindowFrame *> references(W, nullptr);
  if (sa_ba_photometric_en_ && sa_vio)
  {
    const auto &window = sa_vio->window();
    for (int i = 0; i < W; ++i)
    {
      const double stamp = ba_window_[i].t;
      const auto match = std::find_if(window.begin(), window.end(),
          [stamp](const SAWindowFrame &frame) { return frame.t == stamp; });
      if (match != window.end()) references[i] = &*match;
    }
  }

  for (int it = 0; it < sa_ba_iters_; it++)
  {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(dim, dim);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(dim);

    // (1) LiDAR point-to-plane residuals against the cached map planes.
    for (int i = 0; i < W; i++)
    {
      BaFrame &f = ba_window_[i];
      for (size_t j = 0; j < f.pI.size(); j++)
      {
        if (!f.planes[j].valid) continue;
        const V3D &n = f.planes[j].normal;
        const double d = f.planes[j].d;
        const double sig = std::max(f.planes[j].sigma2, 1e-6);
        const V3D A = f.R * f.pI[j];
        const double r0 = n.dot(A + f.p) + d;
        if (r0 * r0 / sig > tau_L) continue;  // χ² gate
        Eigen::Matrix<double, 1, 6> J;
        for (int k = 0; k < 3; k++)
        {
          V3D e = V3D::Zero();
          e[k] = 1.0;
          V3D A2 = (f.R * Exp(e, eps)) * f.pI[j];
          J(0, k) = ((n.dot(A2 + f.p) + d) - r0) / eps;
          V3D p2 = f.p + eps * e;
          J(0, k + 3) = ((n.dot(A + p2) + d) - r0) / eps;
        }
        const double w = 1.0 / sig;
        H.block<6, 6>(6 * i, 6 * i) += w * J.transpose() * J;
        g.segment<6>(6 * i) += w * J.transpose() * r0;
      }
    }

    // (2) Odometry priors: keep relative transforms at the filter values.
    for (int i = 0; i + 1 < W; i++)
    {
      const Sophus::SE3d rel0 = ba_rel0_[i];
      const double w = sa_ba_odom_weight_;
      auto eof = [&](const M3D &Ra, const V3D &pa, const M3D &Rb, const V3D &pb)
      {
        Sophus::SE3d Ta(Ra, pa);
        Sophus::SE3d Tb(Rb, pb);
        return (Ta.inverse() * Tb * rel0.inverse()).log();
      };
      const M3D &Ra = ba_window_[i].R;
      const V3D &pa = ba_window_[i].p;
      const M3D &Rb = ba_window_[i + 1].R;
      const V3D &pb = ba_window_[i + 1].p;
      Eigen::Matrix<double, 6, 1> e0 = eof(Ra, pa, Rb, pb);
      Eigen::Matrix<double, 6, 12> J = Eigen::Matrix<double, 6, 12>::Zero();
      for (int k = 0; k < 6; k++)
      {
        V3D e = V3D::Zero();
        e[k] = 1.0;
        if (k < 3)
        {
          J.col(k) = (eof(Ra * Exp(e, eps), pa, Rb, pb) - e0) / eps;
          J.col(6 + k) = (eof(Ra, pa, Rb * Exp(e, eps), pb) - e0) / eps;
        }
        else
        {
          J.col(k) = (eof(Ra, pa + eps * e, Rb, pb) - e0) / eps;
          J.col(6 + k) = (eof(Ra, pa, Rb, pb + eps * e) - e0) / eps;
        }
      }
      H.block<12, 12>(6 * i, 6 * i) += w * J.transpose() * J;
      g.segment<12>(6 * i) += w * J.transpose() * e0;
    }

    // (3) Use the frozen prior if no matching image or usable residual remains.
    for (int i = 0; i < W; ++i)
    {
      const BaFrame &f = ba_window_[i];
      if (references[i])
      {
        StatesGroup x;
        x.rot_end = f.R;
        x.pos_end = f.p;
        std::vector<SAVioManager::PhotoResid> res;
        sa_vio->collectFramePhotometric(*references[i], x, res);
        for (const auto &pr : res)
        {
          H.block<6, 6>(6 * i, 6 * i) +=
              sa_ba_visual_weight_ * pr.w * pr.J.transpose() * pr.J;
          g.segment<6>(6 * i) +=
              sa_ba_visual_weight_ * pr.w * pr.J.transpose() * pr.r;
        }
        if (!res.empty()) continue;
      }
      if (f.has_vis)
      {
        const double w = sa_ba_visual_weight_ * f.q;
        if (!(w > 0.0)) continue;
        // Include corrections from earlier iterations and earlier windows.
        Eigen::Matrix<double,6,1> delta;
        delta << Log(M3D(f.R0.transpose()*f.R)), f.p-f.p0;
        H.block<6, 6>(6 * i, 6 * i) += w * f.info.Lambda;
        g.segment<6>(6 * i) -= w * rebaseFrozenInfo(f.info, delta).b;
      }
    }

    // (4) First-frame anchor (anti-drift gauge fixation).
    if (anchor_w > 0.0)
      H.block<6, 6>(0, 0) += anchor_w * Eigen::Matrix<double, 6, 6>::Identity();

    Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
    if (ldlt.info() != Eigen::Success) return false;
    const Eigen::VectorXd dx = -ldlt.solve(g);
    if (!dx.allFinite()) return false;
    double dmax = 0.0;
    for (int i = 0; i < W; i++)
    {
      const Eigen::Matrix<double, 6, 1> d = dx.segment<6>(6 * i);
      ba_window_[i].R = ba_window_[i].R * Exp(V3D(d.head<3>()));
      ba_window_[i].p += d.tail<3>();
      dmax = std::max(dmax, std::max(d.head<3>().norm(), d.tail<3>().norm()));
    }
    if (dmax < 1e-4) break;
  }
  return true;
}

bool LIVMapper::prop_imu_once(StatesGroup &state, double dt, double mean_acc_norm, V3D acc, V3D gyro)
{
  if (!std::isfinite(dt) || dt <= 0. || !std::isfinite(mean_acc_norm) || mean_acc_norm < 1e-6 ||
      !acc.allFinite() || !gyro.allFinite()) return false;
  acc = acc * G_m_s2 / mean_acc_norm - state.bias_a;
  gyro -= state.bias_g;
  if (!acc.allFinite() || !gyro.allFinite()) return false;
  state.rot_end *= Exp(gyro, dt);
  const V3D acceleration = state.rot_end * acc + state.gravity;
  state.pos_end += state.vel_end * dt + 0.5 * acceleration * dt * dt;
  state.vel_end += acceleration * dt;
  return ImuProcess::validState(state);
}

void LIVMapper::imu_prop_callback()
{
  StatesGroup candidate;
  std::vector<sensor_msgs::Imu> pending;
  double base, elapsed, mean_acc_norm;
  uint64_t revision, generation;
  PredictionSupport support{};
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (!imu_prop_enable || !localizationOutputAllowed() || p_imu->imu_need_init ||
        !new_imu || !ekf_finish_once || prop_imu_buffer.empty()) return;
    base = latest_ekf_time;
    revision = propagation_revision_;
    generation = estimate_generation_;
    candidate = state_update_flg ? latest_ekf_state : imu_propagate;
    elapsed = state_update_flg ? 0. : last_imu_prop_dt_;
    support.first_ns = state_update_flg ? sec2Stamp(base).toNSec() : last_imu_prop_stamp_.toNSec();
    mean_acc_norm = latest_ekf_acc_norm_;
    for (auto it = prop_imu_buffer.rbegin(); it != prop_imu_buffer.rend(); ++it) {
      if (stamp2Sec(it->header.stamp) - base <= elapsed) break;
      pending.push_back(*it);
    }
    new_imu = false;
  }
  if (pending.empty()) return;
  bool valid = ImuProcess::validState(candidate);
  for (auto it = pending.rbegin(); it != pending.rend() && valid; ++it) {
    const auto &acc = it->linear_acceleration;
    const auto &gyro = it->angular_velocity;
    const double time = stamp2Sec(it->header.stamp) - base;
    valid = prop_imu_once(candidate, time-elapsed, mean_acc_norm,
                         V3D(acc.x,acc.y,acc.z), V3D(gyro.x,gyro.y,gyro.z));
    elapsed = time;
    support.last_ns = it->header.stamp.toNSec();
    ++support.samples;
  }

  std::lock_guard<std::mutex> lock(mtx_buffer);
  if (revision != propagation_revision_ || generation != estimate_generation_ ||
      !localizationOutputAllowed()) return;
  if (localizationSensorsStaleLocked()) {
    revokeImuLocked("LiDAR or IMU stream is stale");
    return;
  }
  if (!valid) {
    revokeImuLocked("invalid predicted state");
    return;
  }
  nav_msgs::Odometry message;
  message.header.frame_id = world_frame_;
  message.child_frame_id = "aft_mapped";
  message.header.stamp = pending.front().header.stamp;
  auto &pose = message.pose.pose;
  pose.position.x = candidate.pos_end.x(); pose.position.y = candidate.pos_end.y(); pose.position.z = candidate.pos_end.z();
  const Eigen::Quaterniond rotation(candidate.rot_end);
  pose.orientation.x = rotation.x(); pose.orientation.y = rotation.y();
  pose.orientation.z = rotation.z(); pose.orientation.w = rotation.w();
  auto &velocity = message.twist.twist.linear;
  velocity.x = candidate.vel_end.x(); velocity.y = candidate.vel_end.y(); velocity.z = candidate.vel_end.z();
  if (!validOdometry(message)) {
    revokeImuLocked("invalid predicted pose message");
    return;
  }
  imu_propagate = candidate;
  last_imu_prop_dt_ = elapsed;
  last_imu_prop_stamp_ = message.header.stamp;
  state_update_flg = false;
  pubImuPropOdom.publish(message);
  tracePoseLocked("/LIVO2/imu_propagate", message, &support);
}

void LIVMapper::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR * p + extT) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LIVMapper::pointBodyToWorld(const PointType &pi, PointType &po)
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T> void LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T> Matrix<T, 3, 1> LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi)
{
  V3D p(pi[0], pi[1], pi[2]);
  p = (_state.rot_end * (extR * p + extT) + _state.pos_end);
  Eigen::Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LIVMapper::RGBpointBodyToWorld(PointType const *const pi, PointType *const po)
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LIVMapper::standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  if (!lidar_en) return;
  mtx_buffer.lock();
  lidar_headers_.observe(msg->header.stamp);
  if (first_lidar_header_time_ < 0.0) first_lidar_header_time_ = stamp2Sec(msg->header.stamp);
  // cout<<"got feature"<<endl;
  if (stamp2Sec(msg->header.stamp) < last_timestamp_lidar)
  {
    ROS_ERROR("lidar loop back, clear buffer");
    if(corridor_) {corridor_->inputs.clear(); ++corridor_->input_epoch;}
    if(recovery_) {recovery_->inputs.clear(); ++recovery_->input_epoch;}
    lid_raw_data_buffer.clear();
    lid_header_time_buffer.clear();
    independent_echoes_.clear();
    if(localization_config_.enabled) localization_clock_reset_=true;
  }
  // ROS_INFO("get point cloud at time: %.6f", stamp2Sec(msg->header.stamp));
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  EchoBuffer evidence;
  const bool split=localization_config_.enabled && localization_config_.direction_check_en;
  auto* trace=p_pre->recovery_inputs;
  const auto mark=trace ? trace->checkpoint() : 0;
  p_pre->process(msg,ptr,split ? &evidence.points : nullptr);
  if(localization_config_.enabled) sanitizeLocalizationCloud(*ptr);
  if(!ptr || ptr->size()<2) { if(trace) { trace->rollback(mark); trace->regular.erase(msg->header.stamp.toNSec()); } mtx_buffer.unlock(); return; }
  if(!localization_config_.enabled && direct_bag_path_.empty() && lid_raw_data_buffer.size()>=size_t(max_lidar_buffer_)) {
    mtx_buffer.unlock();
    throw std::runtime_error("LiDAR input backlog exceeded common/max_lidar_buffer; slow rosbag play or use common/direct_bag_path for lossless replay");
  }
  if(localization_config_.enabled && direct_bag_path_.empty())
    while(lid_raw_data_buffer.size()>=size_t(localization_config_.max_lidar_buffer))
    { ++localization_queues_.lidar_drops; lid_raw_data_buffer.pop_front(); lid_header_time_buffer.pop_front(); localization_buffer_overrun_=true; }
  if(split) {
    if(lid_header_time_buffer.empty()) independent_echoes_.clear();
    else independent_echoes_.erase(independent_echoes_.begin(),independent_echoes_.lower_bound(lid_header_time_buffer.front()));
    evidence.header_ns=msg->header.stamp.toNSec();
    independent_echoes_.emplace(stamp2Sec(msg->header.stamp),std::move(evidence));
  }
  if(((record_observations_ || recovery_ || corridor_ || collect_scan_ids_) && slam_mode_==LIVO) ||
     localization_config_.full_scan_quality_en || localization_config_.async_verify_en) {
    if(lid_header_time_buffer.empty()) scan_source_ns_.clear();
    else scan_source_ns_.erase(scan_source_ns_.begin(),scan_source_ns_.lower_bound(lid_header_time_buffer.front()));
    scan_source_ns_[stamp2Sec(msg->header.stamp)]=msg->header.stamp.toNSec();
  }
  lid_raw_data_buffer.push_back(ptr);
  localization_queues_.lidar=std::max(localization_queues_.lidar,lid_raw_data_buffer.size());
  lid_header_time_buffer.push_back(stamp2Sec(msg->header.stamp));
  last_timestamp_lidar = stamp2Sec(msg->header.stamp);

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver2::CustomMsg::ConstPtr &msg_in)
{
  if (!lidar_en) return;
  mtx_buffer.lock();
  lidar_headers_.observe(msg_in->header.stamp);
  if (first_lidar_header_time_ < 0.0) first_lidar_header_time_ = stamp2Sec(msg_in->header.stamp);
  livox_ros_driver2::CustomMsg::Ptr msg(new livox_ros_driver2::CustomMsg(*msg_in));
  // if ((abs(stamp2Sec(msg->header.stamp) - last_timestamp_lidar) > 0.2 && last_timestamp_lidar > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("lidar jumps %.3f\n", stamp2Sec(msg->header.stamp) - last_timestamp_lidar);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_lidar + 0.1);
  // }
  double cur_head_time = stamp2Sec(msg->header.stamp);
  ROS_INFO("Get LiDAR, its header time: %.6f", cur_head_time);
  if (cur_head_time < last_timestamp_lidar)
  {
    ROS_ERROR("lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
    lid_header_time_buffer.clear();
    if(localization_config_.enabled) localization_clock_reset_=true;
  }
  ROS_INFO("get point cloud at time: %.6f", stamp2Sec(msg->header.stamp));
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);

  if(localization_config_.enabled) sanitizeLocalizationCloud(*ptr);
  if (!ptr || ptr->empty()) {
    ROS_ERROR("Received an empty point cloud");
    mtx_buffer.unlock();
    return;
  }

  if(!localization_config_.enabled && direct_bag_path_.empty() && lid_raw_data_buffer.size()>=size_t(max_lidar_buffer_)) {
    mtx_buffer.unlock();
    throw std::runtime_error("LiDAR input backlog exceeded common/max_lidar_buffer; slow rosbag play or use common/direct_bag_path for lossless replay");
  }


  if(localization_config_.enabled && direct_bag_path_.empty())
    while(lid_raw_data_buffer.size()>=size_t(localization_config_.max_lidar_buffer))
    { lid_raw_data_buffer.pop_front(); lid_header_time_buffer.pop_front(); localization_buffer_overrun_=true; }
  if(((record_observations_ || collect_scan_ids_) && slam_mode_==LIVO) ||
     localization_config_.full_scan_quality_en || localization_config_.async_verify_en) {
    if(lid_header_time_buffer.empty()) scan_source_ns_.clear();
    else scan_source_ns_.erase(scan_source_ns_.begin(),scan_source_ns_.lower_bound(lid_header_time_buffer.front()));
    scan_source_ns_[stamp2Sec(msg->header.stamp)]=msg->header.stamp.toNSec();
  }
  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::imu_cbk(const sensor_msgs::Imu::ConstPtr &input)
{
  if (!imu_en || !input) return;
  std::lock_guard<std::mutex> lock(mtx_buffer);
  imu_headers_.observe(input->header.stamp);
  if (ros_driver_fix_en && last_timestamp_lidar < 0.) return;

  const auto original = input->header.stamp;
  const double corrected_sec = original.sec + (ros_driver_fix_en ?
                             std::round(last_timestamp_lidar - stamp2Sec(original)) : 0.);
  if (!ImuProcess::validMeasurement(*input) || !std::isfinite(corrected_sec) ||
      corrected_sec < 0. || corrected_sec > double(std::numeric_limits<uint32_t>::max())) {
    ++imu_rejections_;
    ROS_WARN_STREAM_THROTTLE(1., "Rejected IMU sample at " << input->header.stamp
                             << " (nonfinite measurement or invalid time), count=" << imu_rejections_);
    revokeImuLocked("invalid IMU measurement");
    return;
  }
  // Keep the input header diagnostics above unmodified. Preserve nanosecond
  // precision for epoch-sized stamps, including corrections crossing a second.
  const int64_t corrected_ns = static_cast<int64_t>(corrected_sec) * 1000000000LL +
                               original.nsec + imu_time_offset_ns_;
  constexpr int64_t ros_time_end_ns = (int64_t(std::numeric_limits<uint32_t>::max()) + 1) * 1000000000LL;
  if (corrected_ns < 0 || corrected_ns >= ros_time_end_ns) {
    ++imu_rejections_;
    revokeImuLocked("IMU offset outside ROS time range");
    return;
  }
  ros::Time corrected;
  corrected.fromNSec(static_cast<uint64_t>(corrected_ns));
  const double stamp = stamp2Sec(corrected);
  if (last_timestamp_imu >= 0. && corrected < last_imu_stamp_) {
    if (localization_) localization_clock_reset_ = true;
    revokeImuLocked("IMU clock rollback");
    if (!localization_ && !lidar_map_inited) {
      lid_raw_data_buffer.clear(); lid_header_time_buffer.clear();
      img_buffer.clear(); img_time_buffer.clear(); img2_buffer.clear(); img2_time_buffer.clear();
      last_timestamp_lidar=last_timestamp_imu=last_timestamp_img=last_timestamp_img2=-1.;
      first_lidar_header_time_=last_img_kept_time_=-1.;
      image_slot_=-1;
      ++image_time_epoch_;
    }
    return;
  }
  if (last_timestamp_imu >= 0. && corrected == last_imu_stamp_) return;
  if (last_timestamp_imu >= 0. &&
      (corrected.toNSec()-last_imu_stamp_.toNSec()) * 1e-9 > localization_config_.sensor_timeout)
    revokeImuLocked("IMU stream has a gap");

  auto sample = boost::make_shared<sensor_msgs::Imu>(*input);
  sample->header.stamp = corrected;
  if (direct_bag_path_.empty()) {
    const size_t limit = localization_ ? localization_config_.max_imu_buffer : max_imu_buffer_;
    if (imu_buffer.size() >= limit) {
      if (!localization_) {
        revokeImuLocked("IMU input queue overrun");
        throw std::runtime_error("IMU input backlog exceeded common/max_imu_buffer; slow rosbag play or use common/direct_bag_path for lossless replay");
      }
      localization_buffer_overrun_ = true;
      localization_queues_.imu_drops+=imu_buffer.size();
      revokeImuLocked("IMU input queue overrun");
      imu_buffer.clear();
    }
    if (prop_imu_buffer.size() >= limit) revokeImuLocked("IMU prediction queue overrun");
  }
  last_timestamp_imu = stamp;
  last_imu_stamp_ = corrected;
  if (!localization_ && !imu_discontinuous_) p_imu->cache_init_imu(sample);
  imu_buffer.push_back(sample);
  localization_queues_.imu=std::max(localization_queues_.imu,imu_buffer.size());
  if (imu_prop_enable && !imu_discontinuous_) {
    if (!p_imu->imu_need_init) prop_imu_buffer.push_back(*sample);
    newest_imu = *sample;
    new_imu = true;
  }
  sig_buffer.notify_all();
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::Image::ConstPtr &img_msg)
{
  cv::Mat img;
  img = cv_bridge::toCvShare(img_msg, "bgr8")->image;
  return img;
}

void LIVMapper::img_compressed_cbk(const sensor_msgs::CompressedImage::ConstPtr &msg_in)
{
  if (!img_en) return;
  queueCameraImage(msg_in->header.stamp, [&] {
    return cv::imdecode(cv::Mat(msg_in->data), cv::IMREAD_COLOR);
  });
}

void LIVMapper::img_cbk(const sensor_msgs::Image::ConstPtr &msg_in)
{
  if (!img_en) return;
  // cv_bridge can alias the callback's storage. imdecode already owns its pixels.
  queueCameraImage(msg_in->header.stamp, [&] { return getImageFromMsg(msg_in).clone(); });
}

void LIVMapper::queueCameraImage(const ros::Time& stamp, const std::function<cv::Mat()>& decode)
{
  const double msg_header_time = stamp2Sec(stamp) + img_time_offset;
  // Called only with mtx_buffer held, including after waiting for queue space.
  auto admissible = [&]() {
    // Camera and LiDAR travel over independent ROS connections. The synchronizer
    // decides coverage from their timestamps once the first scan is available.
    if (std::abs(msg_header_time-last_timestamp_img)<0.001) return false;
    if (msg_header_time<last_timestamp_img) {
      if(localization_config_.enabled) localization_clock_reset_=true;
      ROS_ERROR("image loop back.");
      if(corridor_) {corridor_->inputs.clear(); ++corridor_->input_epoch;}
      if(recovery_) ++recovery_->input_epoch;
      return false;
    }
    if (img_rate_hz>0.0) {
      const auto slot=static_cast<long long>(std::floor(msg_header_time*img_rate_hz+1e-6));
      if (slot<=image_slot_) {
        last_timestamp_img=msg_header_time;
        ++rate_filtered_images_;
        return false;
      }
    }
    return true;
  };
  uint64_t epoch;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    camera_headers_.observe(stamp);
    if (!admissible()) return;
    epoch=image_time_epoch_;
  }

  // Do not hold the input lock while the replay feeder waits for the consumer.
  while (!direct_bag_path_.empty() && img_buffer_max>0 && ros::ok() && !direct_stop_) {
    {
      std::lock_guard<std::mutex> lock(mtx_buffer);
      if (epoch!=image_time_epoch_) return;
      // The serialized feeder has to reach the first scan even if the bag
      // begins with more camera records than the bounded startup buffer.
      if ((last_timestamp_lidar<0 || (imu_discontinuous_ && localization_)) &&
          img_buffer.size()>=static_cast<size_t>(img_buffer_max)) {
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        ++camera_queue_evictions_;
        ++localization_queues_.image_drops;
      }
      if (img_buffer.size()<static_cast<size_t>(img_buffer_max)) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (direct_stop_) return;
  cv::Mat image = decode();
  if (image.empty()) return;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (epoch!=image_time_epoch_ || !admissible()) return;
    if (direct_bag_path_.empty() && img_buffer_max>0 &&
        img_buffer.size()>=static_cast<size_t>(img_buffer_max)) {
      img_buffer.pop_front();img_time_buffer.pop_front();
      ++camera_queue_evictions_;
      ++localization_queues_.image_drops;
    }
    img_buffer.push_back(std::move(image));img_time_buffer.emplace_back(msg_header_time, stamp.toNSec());
    ++primary_images_queued_;
    localization_queues_.image=std::max(localization_queues_.image,img_buffer.size());
    if (accuracy_trace_)
      accuracy_camera_ << stamp.toNSec() << ',' << ros::Time(img_time_buffer.back()).toNSec() << '\n';
    last_timestamp_img=msg_header_time;
    if (img_rate_hz>0.0) {
      image_slot_=static_cast<long long>(std::floor(msg_header_time*img_rate_hz+1e-6));
      last_img_kept_time_=msg_header_time;
    }
  }
  sig_buffer.notify_all();
}

void LIVMapper::img2_cbk(const sensor_msgs::Image::ConstPtr &msg_in)
{
  if (!img_en) return;
  sensor_msgs::Image::Ptr msg(new sensor_msgs::Image(*msg_in));
  double msg_header_time = stamp2Sec(msg->header.stamp) + img_time_offset;
  if (abs(msg_header_time - last_timestamp_img2) < 0.001) return;
  if (msg_header_time < last_timestamp_img2)
  {
    ROS_ERROR("image2 loop back. \n");
    return;
  }
  mtx_buffer.lock();
  cv::Mat img_cur = getImageFromMsg(msg);
  img_cur = img_cur.clone();
  img2_buffer.push_back(img_cur);
  img2_time_buffer.push_back(msg_header_time);
  last_timestamp_img2 = msg_header_time;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

bool LIVMapper::popImg2AtTime(double t, cv::Mat &out)
{
  std::lock_guard<std::mutex> lk(mtx_buffer);
  while (!img2_time_buffer.empty() && img2_time_buffer.front() + 0.06 < t)
  {
    img2_buffer.pop_front();
    img2_time_buffer.pop_front();
  }
  if (img2_buffer.empty()) return false;
  if (std::fabs(img2_time_buffer.front() - t) > 0.04) return false;
  out = img2_buffer.front();
  img2_buffer.pop_front();
  img2_time_buffer.pop_front();
  return true;
}

bool LIVMapper::sync_packages(LidarMeasureGroup &meas)
{
  std::unique_lock<std::mutex> buffer_lock(mtx_buffer);
  if (imu_discontinuous_ || localization_clock_reset_ || localization_buffer_overrun_) return false;
  // Complete the image paired with the preceding LIO event before inspecting
  // queues: callbacks may have evicted their front, or EOF may have drained them.
  if(slam_mode_==LIVO && meas.lio_vio_flg==LIO && !meas.measures.empty() &&
     !meas.measures.back().img.empty()) {
    MeasureGroup image_event;
    image_event.vio_time=meas.measures.back().lio_time;
    image_event.image_header_ns=meas.measures.back().image_header_ns;
    image_event.image_correction_ns=meas.measures.back().image_correction_ns;
    image_event.lio_time=meas.measures.back().lio_time;
    image_event.img=meas.measures.back().img;
    meas.measures.clear();meas.measures.push_back(std::move(image_event));
    meas.lio_vio_flg=VIO;lidar_pushed=false;
    return true;
  }
  event_revision_ = propagation_revision_;
  const bool has_tail=slam_mode_==LIVO && !meas.pcl_proc_next->empty() && !img_time_buffer.empty();
  if (lid_raw_data_buffer.empty() && lidar_en && !has_tail) return false;
  bool lidar_only=false;
  if (localization_ && slam_mode_==LIVO)
    // Immediately consuming a full scan between two camera callbacks leaves
    // the next image with an empty (or millisecond-long) LiDAR slice. Keep
    // the tail until a camera cut, unless the camera actually stops arriving.
    lidar_only=localization_->state()==sa_localization::State::RECOVERING ||
      (img_buffer.empty() && (last_timestamp_img<0. ||
       last_timestamp_lidar-last_timestamp_img>localization_config_.sensor_timeout)) ||
      (!lid_header_time_buffer.empty() && !img_time_buffer.empty() &&
       lid_header_time_buffer.front()-img_time_buffer.back()>localization_config_.sensor_timeout);
  if(!localization_ && direct_bag_path_.empty() && slam_mode_==LIVO && last_timestamp_img>=0) {
    // Camera frames can be dropped by ROS or by the bounded image queue. Keep
    // LiDAR/IMU updates at scan rate instead of integrating that entire gap once.
    if(img_time_buffer.empty()) lidar_only=last_timestamp_lidar-last_timestamp_img>max_livo_gap_s_;
    else if(!lid_raw_data_buffer.empty()) {
      const double scan_end=scanEnd(lid_header_time_buffer.front(),*lid_raw_data_buffer.front());
      lidar_only=img_time_buffer.front()+exposure_time_init>scan_end+max_livo_gap_s_;
    }
  }
  if(lidar_only && lid_raw_data_buffer.empty()) return false;
  if (lidar_only!=lio_only_event_)
  {
    // A delayed camera may resume before IMU coverage of the merged scan.
    // Never bridge a recovery confirmation across that mode switch.
    recovery_scans_.clear();
    combined_tail_=false;
    complete_scans_={};
    const double last=meas.last_lio_update_time;
    if(lidar_only && last>=0 && !meas.pcl_proc_next->empty()) {
      combined_tail_=true;
      // Preserve the already-dequeued scan tail and merge the next real scan.
      // A standalone tiny tail can end between IMUs without a new sample.
      PointCloudXYZI::Ptr merged(new PointCloudXYZI(*meas.pcl_proc_next));
      for(auto& point:*merged) point.curvature+=(pending_cloud_time_-last)*1000.;
      const double offset_ms=(lid_header_time_buffer.front()-last)*1000.;
      merged->reserve(merged->size()+lid_raw_data_buffer.front()->size());
      for(auto point:*lid_raw_data_buffer.front()) {
        point.curvature+=offset_ms;merged->push_back(point);
      }
      lid_raw_data_buffer.front()=std::move(merged);
      lid_header_time_buffer.front()=last;
      if(collect_scan_ids_) scan_source_ns_.erase(last);
    }
    meas=LidarMeasureGroup(); meas.last_lio_update_time=last; lidar_pushed=false;
  }
  lio_only_event_=lidar_only;
  if (img_buffer.empty() && img_en && !lidar_only) return false;
  if (imu_buffer.empty() && imu_en) return false;

  auto retainHeadingSample=[&] {
    // Consume from the synchronized interval. The feeder can be seconds
    // ahead of this pose, so never use its most recent sample directly.
    if(gyro_heading_en_) {
      const auto& sample=*imu_buffer.front();
      const auto& w=sample.angular_velocity;
      const auto& a=sample.linear_acceleration;
      heading_samples_.push_back({stamp2Sec(sample.header.stamp), {w.x,w.y,w.z}, {a.x,a.y,a.z}});
      // During startup the pose stream can be absent indefinitely.
      if(heading_samples_.size()>1024) {
        if(gyro_heading_.quietWindows()==0)
          heading_samples_.erase(heading_samples_.begin(),heading_samples_.begin()+512);
        else {
          ROS_WARN("Gyro heading output stopped after missing LIVO poses");
          gyro_heading_en_=false;
          heading_samples_.clear();
        }
      }
    }
  };
  switch (lidar_only ? ONLY_LIO : slam_mode_)
  {
  case ONLY_LIO:
  {
    if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();
    if (!lidar_pushed)
    {
      // If not push the lidar into measurement data buffer
      meas.lidar = lid_raw_data_buffer.front(); // push the first lidar topic
      if (meas.lidar->empty()) return false;

      meas.lidar_frame_beg_time = lid_header_time_buffer.front();                                                // generate lidar_frame_beg_time
      const auto source=scan_source_ns_.find(meas.lidar_frame_beg_time);
      full_lio_scan_ns_=source==scan_source_ns_.end()?0:source->second;
      meas.lidar_frame_end_time = scanEnd(meas.lidar_frame_beg_time,*meas.lidar);
      meas.pcl_proc_cur.reset(new PointCloudXYZI(*meas.lidar));
      // UndistortPcl's pose offsets start at the previous propagation time,
      // while raw point offsets start at this scan header.
      const double offset_ms=(meas.lidar_frame_beg_time-meas.last_lio_update_time)*1000.;
      for(auto& point:*meas.pcl_proc_cur) point.curvature+=offset_ms;
      lidar_pushed = true;                                                                                       // flag
    }

    if (imu_en && last_timestamp_imu < meas.lidar_frame_end_time)
    { // waiting imu message needs to be
      // larger than _lidar_frame_end_time,
      // make sure complete propagate.
      // ROS_ERROR("out sync");
      return false;
    }

    struct MeasureGroup m; // standard method to keep imu message.

    m.imu.clear();
    m.lio_time = meas.lidar_frame_end_time;
    while (!imu_buffer.empty())
    {
      if (stamp2Sec(imu_buffer.front()->header.stamp) > meas.lidar_frame_end_time) break;
      retainHeadingSample();
      m.imu.push_back(imu_buffer.front());
      imu_buffer.pop_front();
    }
    if (!imu_buffer.empty()) m.imu_after_end = imu_buffer.front();
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    sig_buffer.notify_all();

    if(localization_)
      while(!img_time_buffer.empty() && img_time_buffer.front()+exposure_time_init<=meas.lidar_frame_end_time)
      { img_time_buffer.pop_front(); img_buffer.pop_front(); }
    meas.lio_vio_flg = LIO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.clear();meas.measures.push_back(std::move(m));
    // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
    lidar_pushed = false; // sync one whole lidar scan.
    return true;

    break;
  }

  case LIVO:
  {
    /*** For LIVO mode, the time of LIO update is set to be the same as VIO, LIO
     * first than VIO imediatly ***/
    EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
    // double t0 = omp_get_wtime();
    switch (last_lio_vio_flg)
    {
    // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
    case WAIT:
    case VIO:
    {
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      double img_capture_time = img_time_buffer.front() + exposure_time_init;
      // Deterministic startup: drop images before the configured warmup window
      // so the first LIO/VIO event always starts after the same number of
      // LiDAR scans have been buffered (fixes replay-order nondeterminism).
      if (startup_warmup_s_ > 0.0 && first_lidar_header_time_ >= 0.0 &&
          img_capture_time < first_lidar_header_time_ + startup_warmup_s_)
      {
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        return false;
      }
      /*** has img topic, but img topic timestamp larger than lidar end time,
       * process lidar topic. After LIO update, the meas.lidar_frame_end_time
       * will be refresh. ***/
      if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();
      // printf("[ Data Cut ] wait \n");
      // printf("[ Data Cut ] last_lio_update_time: %lf \n",
      // meas.last_lio_update_time);

      double lid_newest_time = has_tail ? scanEnd(pending_cloud_time_,*meas.pcl_proc_next) : -1.;
      if(!lid_raw_data_buffer.empty())
        lid_newest_time=std::max(lid_newest_time,scanEnd(lid_header_time_buffer.back(),*lid_raw_data_buffer.back()));
      double imu_newest_time = stamp2Sec(imu_buffer.back()->header.stamp);

      if (img_capture_time < meas.last_lio_update_time + 0.00001)
      {
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        ROS_ERROR("[ Data Cut ] Throw one image frame! \n");
        return false;
      }

      // Startup lookahead: during the first ~lookahead seconds the event waits
      // for a fixed data horizon so the first LIO/VIO event is independent of
      // transport arrival timing. After that, stream normally (no end-of-bag loss).
      const bool startup_phase =
          meas.last_lio_update_time < first_lidar_header_time_ + sync_lookahead_s_ + 0.1;
      const double need = startup_phase ? sync_lookahead_s_ : 0.0;
      if (img_capture_time + need > lid_newest_time ||
          img_capture_time + need > imu_newest_time)
      {
        // ROS_ERROR("lost first camera frame");
        // printf("img_capture_time, lid_newest_time, imu_newest_time: %lf , %lf
        // , %lf \n", img_capture_time, lid_newest_time, imu_newest_time);
        return false;
      }

      // Live BTC recovery can hand off several scans behind the incoming
      // stream. While catching up, combine cuts over at most half of the
      // backlog (capped at 200 ms). Only retire an image if its replacement is
      // covered by both sensors. The normal split below still consumes
      // every LiDAR point and IMU sample, including a previous scan's tail.
      if (localization_ && direct_bag_path_.empty() && prior_map_->btcPlaceCount())
      {
        const double delay = ros::Time::now().toSec() - img_capture_time;
        if (delay > .4 * localization_config_.sensor_timeout)
        {
          const double span = std::min({.2, .5 * delay, max_livo_gap_s_});
          const double covered = std::min(lid_newest_time, imu_newest_time) - need;
          const double latest = std::min(covered, meas.last_lio_update_time + span);
          while (img_time_buffer.size() > 1 && img_time_buffer[1] + exposure_time_init <= latest)
          {
            img_time_buffer.pop_front();
            img_buffer.pop_front();
            ++camera_queue_evictions_;
            ++localization_queues_.image_drops;
          }
          img_capture_time = img_time_buffer.front() + exposure_time_init;
        }
      }

      struct MeasureGroup m;

      // printf("[ Data Cut ] LIO \n");
      // printf("[ Data Cut ] img_capture_time: %lf \n", img_capture_time);
      m.imu.clear();
      m.lio_time = img_capture_time;
      camera_lidar_interval_start_ = meas.last_lio_update_time;
      while (!imu_buffer.empty())
      {
        if (stamp2Sec(imu_buffer.front()->header.stamp) > m.lio_time) break;

        retainHeadingSample();
        if (stamp2Sec(imu_buffer.front()->header.stamp) > meas.last_lio_update_time) m.imu.push_back(imu_buffer.front());

        imu_buffer.pop_front();
        // printf("[ Data Cut ] imu time: %lf \n",
        // stamp2Sec(imu_buffer.front()->header.stamp));
      }
      if (!imu_buffer.empty()) m.imu_after_end = imu_buffer.front();
      sig_buffer.notify_all();

      PointCloudXYZI carry;
      carry.swap(*meas.pcl_proc_next);
      meas.pcl_proc_cur->clear();
      const bool full=localization_ && localization_config_.full_scan_quality_en;
      const bool hash_inputs=accuracy_trace_ || record_observations_;
      const bool trace_sources=hash_inputs || collect_scan_ids_ || full || recovery_ || corridor_;
      quality_points_.clear();
      contributing_scans_.clear();
      // The next tail is a subsequence of the old tail followed by new
      // scans. Compact IDs in place, keeping capacity across camera cuts.
      size_t retained_ids=0;
      uint64_t current_hash=0;
      size_t event_capacity=carry.size();
      for(size_t i=0;i<lid_raw_data_buffer.size() && lid_header_time_buffer[i]<=img_capture_time;++i) {
        const size_t count=lid_raw_data_buffer[i]->size();
        if(count>meas.pcl_proc_cur->points.max_size()-event_capacity)
          throw std::length_error("synchronized LiDAR event exceeds point capacity");
        event_capacity+=count;
      }
      meas.pcl_proc_cur->reserve(event_capacity);
      meas.pcl_proc_next->reserve(event_capacity);
      auto split=[&](PointType point,double time_origin,uint64_t scan,size_t index) {
        // Half-open event intervals leave a point exactly at the cut for the next camera.
        if(point.curvature < float((m.lio_time-time_origin)*1000.)) {
          point.curvature+=(time_origin-meas.last_lio_update_time)*1000.;
          meas.pcl_proc_cur->push_back(point);
          if(full || recovery_ || corridor_) quality_points_.emplace_back(scan,index);
          if(collect_scan_ids_ && (contributing_scans_.empty() || uint64_t(contributing_scans_.back())!=scan))
            contributing_scans_.push_back(scan);
          if(hash_inputs)
            current_hash=((current_hash*1099511628211ULL ^ scan)*1099511628211ULL)^index;
        } else {
          point.curvature+=(time_origin-m.lio_time)*1000.;
          // The comparison uses the float cut, but the subtraction uses
          // double. A return rounded onto the cut belongs at offset zero.
          if(point.curvature<0.f) point.curvature=0.f;
          meas.pcl_proc_next->push_back(point);
          if(trace_sources) {
            if(retained_ids<accuracy_pending_points_.size()) accuracy_pending_points_[retained_ids]={scan,index};
            else accuracy_pending_points_.emplace_back(scan,index);
            ++retained_ids;
          }
        }
      };
      for(size_t i=0;i<carry.size();++i) {
        const auto id=trace_sources ? accuracy_pending_points_.at(i) : std::pair<uint64_t,size_t>{};
        split(carry[i],pending_cloud_time_,id.first,id.second);
      }
      pending_cloud_time_=m.lio_time;

      while (!lid_raw_data_buffer.empty())
      {
        if (lid_header_time_buffer.front() > img_capture_time) break;
        const auto& pcl=lid_raw_data_buffer.front()->points;
        double frame_header_time(lid_header_time_buffer.front());
        const auto source=scan_source_ns_.find(frame_header_time);
        // A synthetic header on a merged tail is not a physical scan ID.
        // Preserve the zero sentinel through all subsequent camera cuts.
        const uint64_t scan=source!=scan_source_ns_.end()?source->second:
                            (trace_sources && !collect_scan_ids_)?ros::Time(frame_header_time).toNSec():0;
        if(full) {
          scan_sizes_[scan]=pcl.size();
          while(scan_sizes_.size()>32) scan_sizes_.erase(scan_sizes_.begin());
        }
        for(size_t i=0;i<pcl.size();++i) split(pcl[i],frame_header_time,scan,i);
        lid_raw_data_buffer.pop_front();
        lid_header_time_buffer.pop_front();
      }

      if(full || recovery_ || corridor_) {
        // Use the same stable permutation as ImuProcess::UndistortPcl.
        std::vector<size_t> order(quality_points_.size());
        std::iota(order.begin(),order.end(),size_t(0));
        auto earlier=[&](size_t i,size_t j){return (*meas.pcl_proc_cur)[i].curvature<(*meas.pcl_proc_cur)[j].curvature;};
        if(!std::is_sorted(order.begin(),order.end(),earlier)) {
          std::stable_sort(order.begin(),order.end(),earlier);
          auto source=quality_points_;
          for(size_t i=0;i<order.size();++i) quality_points_[i]=source[order[i]];
        }
      }
      accuracy_pending_points_.resize(retained_ids);
      if (hash_inputs) {
        uint64_t hash = 0;
        for (const auto& sample : m.imu) hash = (hash * 1099511628211ULL) ^ sample->header.stamp.toNSec();
        if (m.imu_after_end) hash = (hash * 1099511628211ULL) ^ m.imu_after_end->header.stamp.toNSec();
        event_point_hash_=current_hash;
        event_point_count_=meas.pcl_proc_cur->size();
        event_imu_hash_=hash;
        event_imu_count_=m.imu.size();
        if (accuracy_trace_) accuracy_events_ << ros::Time(img_capture_time).toNSec() << ',' << meas.pcl_proc_cur->size()
          << ',' << current_hash << ',' << m.imu.size() << ',' << hash << '\n';
      }
      m.image_header_ns=img_time_buffer.front().header_ns;
      m.image_correction_ns=std::llround(img_time_offset*1e9)+std::llround(exposure_time_init*1e9);
      m.img=img_buffer.front();
      img_buffer.pop_front();img_time_buffer.pop_front();
      meas.measures.clear();meas.measures.push_back(std::move(m));
      sig_buffer.notify_all();
      meas.lio_vio_flg = LIO;
      // printf("[ Data Cut ] LIO process time: %lf \n", omp_get_wtime() - t0);
      return true;
    }

    case LIO:
    {
      return false; // a valid pending pair is completed before the queue guards
    }

    default:
    {
      // printf("!! WRONG EKF STATE !!");
      return false;
    }
      // return false;
    }
    break;
  }

  case ONLY_LO:
  {
    if (!lidar_pushed) 
    { 
      // If not in lidar scan, need to generate new meas
      if (lid_raw_data_buffer.empty())  return false;
      meas.lidar = lid_raw_data_buffer.front(); // push the first lidar topic
      meas.lidar_frame_beg_time = lid_header_time_buffer.front(); // generate lidar_beg_time
      meas.lidar_frame_end_time=scanEnd(meas.lidar_frame_beg_time,*meas.lidar);
      lidar_pushed = true;             
    }
    struct MeasureGroup m; // standard method to keep imu message.
    m.lio_time = meas.lidar_frame_end_time;
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    sig_buffer.notify_all();
    lidar_pushed = false; // sync one whole lidar scan.
    meas.lio_vio_flg = LO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(m);
    return true;
    break;
  }

  default:
  {
    printf("!! WRONG SLAM TYPE !!");
    return false;
  }
  }
  ROS_ERROR("out sync");
}

void LIVMapper::publish_img_rgb(const image_transport::Publisher &pubImage, SAVioManagerPtr sa_vio)
{
  if(!sa_vio || sa_vio->debugImage().empty()) return;
  if(localization_ && !pubImage.getNumSubscribers()) return;
  cv::Mat img_rgb = sa_vio->featureImage(_state);
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = measurementStamp();
  // out_msg.header.frame_id = world_frame_;
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb;
  pubImage.publish(out_msg.toImageMsg());
}

void LIVMapper::colorizeAndSave(const ColorFrameSnapshot &frame)
{
  if (!(pcd_save_en && img_en) || frame.image.empty() || !frame.lidar_cloud)
  {
    return;
  }
  cv::Mat color_image = frame.image;
  if (color_blur_sigma_ > 0.0)
  {
    cv::GaussianBlur(frame.image, color_image, cv::Size(0, 0),
                     color_blur_sigma_, color_blur_sigma_);
  }
  if (std::fabs(frame.image_time - frame.cloud_time) > 1e-4)
  {
    ROS_WARN("Skip colour frame: image/cloud mismatch %.6f ms",
                (frame.image_time - frame.cloud_time) * 1e3);
    return;
  }
  for (std::size_t i = 0; i < frame.lidar_cloud->size(); ++i)
  {
    if (pcd_point_stride > 1 && (i % static_cast<std::size_t>(pcd_point_stride)) != 0) continue;
    const auto &point_l = frame.lidar_cloud->points[i];
    const V3D p_l(point_l.x, point_l.y, point_l.z);
    const V3D p_i_at_world_pose = extR * p_l + extT;
    const V3D p_w = frame.world_point_pose.rot_end * p_i_at_world_pose +
                    frame.world_point_pose.pos_end;
    const V3D p_i_at_camera = frame.camera_projection_pose.rot_end.transpose() *
                              (p_w - frame.camera_projection_pose.pos_end);
    const V3D pf = sa_vio->Rci() * p_i_at_camera + sa_vio->Pci();
    if (pf.z() <= 0.0) continue;
    const V2D pc = sa_vio->cam()->world2cam(pf);
    if (!sa_vio->cam()->isInFrame(pc.cast<int>(), 3)) continue;
    const double color_scale =
        (color_fullres_en_ && sa_vio->cam()->width() > 0)
            ? static_cast<double>(color_image.cols) / sa_vio->cam()->width()
            : 1.0;
    V3F pixel = sa_vio->getInterpolatedPixelForViz(color_image, pc * color_scale);
    pcl::PointXYZRGB pr;
    pr.x = static_cast<float>(p_w.x());
    pr.y = static_cast<float>(p_w.y());
    pr.z = static_cast<float>(p_w.z());
    pr.r = pixel[0];
    pr.g = pixel[1];
    pr.b = pixel[2];
    pcl_wait_save->push_back(pr);
  }
}

void LIVMapper::publish_frame_world(const ros::Publisher &pubLaserCloudFullRes, SAVioManagerPtr sa_vio)
{
  if (!localizationOutputAllowed()) return;
  if (pcl_w_wait_pub->empty()) return;
  if (localization_ && !pcd_save_en && !pubLaserCloudFullRes.getNumSubscribers())
  {
    pcl_w_wait_pub->clear();
    pcl_rgb_wait_pub->clear();
    return;
  }
  PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());
  const bool color_available=img_en && sa_vio && !lio_only_event_ && !sa_vio->debugImage().empty();
  if (color_available)
  {
    static int pub_num = 1;
    const cv::Mat img_rgb = sa_vio->debugImage();
    PointCloudXYZRGB current_rgb;
    current_rgb.reserve(pcl_w_wait_pub->size());
    for (const auto &point : pcl_w_wait_pub->points)
    {
      const V3D p_w(point.x, point.y, point.z);
      const V3D p_i = _state.rot_end.transpose() * (p_w - _state.pos_end);
      const V3D pf = sa_vio->Rci() * p_i + sa_vio->Pci();
      if (pf.z() <= 0.0) continue;
      const V2D pc = sa_vio->cam()->world2cam(pf);
      if (sa_vio->cam()->isInFrame(pc.cast<int>(), 3) && pf.norm() > blind_rgb_points)
      {
        PointTypeRGB pointRGB;
        pointRGB.x = point.x; pointRGB.y = point.y; pointRGB.z = point.z;
        const V3F pixel = sa_vio->getInterpolatedPixelForViz(img_rgb, pc);
        pointRGB.r = pixel[0]; pointRGB.g = pixel[1]; pointRGB.b = pixel[2];
        current_rgb.push_back(pointRGB);
      }
    }
    *pcl_rgb_wait_pub += current_rgb;
    if (pub_num >= std::max(pub_scan_num, 1))
    {
      *laserCloudWorldRGB = *pcl_rgb_wait_pub;
      PointCloudXYZRGB().swap(*pcl_rgb_wait_pub);
      pub_num = 1;
    }
    else
    {
      pub_num++;
    }
  }

  /*** Publish Frame ***/
  sensor_msgs::PointCloud2 laserCloudmsg;
  if (color_available)
  {
    // cout << "RGB pointcloud size: " << laserCloudWorldRGB->size() << endl;
    pcl::toROSMsg(*laserCloudWorldRGB, laserCloudmsg);
  }
  else 
  { 
    pcl::toROSMsg(*pcl_w_wait_pub, laserCloudmsg); 
  }
  laserCloudmsg.header.stamp = measurementStamp(); //.fromSec(last_timestamp_lidar);
  laserCloudmsg.header.frame_id = world_frame_;
  pubLaserCloudFullRes.publish(laserCloudmsg);

  /**************** save map ****************/
  /* 1. make sure you have enough memories
  /* 2. noted that pcd save will influence the real-time performences **/
  if (pcd_save_en)
  {
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));
    static int scan_wait_num = 0;

    if (!img_en)
    {
      *pcl_wait_save_intensity += *pcl_w_wait_pub;
    }
    scan_wait_num++;

    if ((pcl_wait_save->size() > 0 || pcl_wait_save_intensity->size() > 0) && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
    {
      pcd_index++;
      string all_points_dir(string(string(ROOT_DIR) + "Log/PCD/") + to_string(pcd_index) + string(".pcd"));
      pcl::PCDWriter pcd_writer;
      if (pcd_save_en)
      {
        cout << "current scan saved to /PCD/" << all_points_dir << endl;
        if (img_en)
        {
          pcd_writer.writeBinary(all_points_dir, *pcl_wait_save); // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
          PointCloudXYZRGB().swap(*pcl_wait_save);
        }
        else
        {
          pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity);
          PointCloudXYZI().swap(*pcl_wait_save_intensity);
        }
        saveMapMetadata(all_points_dir);
        Eigen::Quaterniond q(_state.rot_end);
        fout_pcd_pos << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " " << q.w() << " " << q.x() << " " << q.y()
                     << " " << q.z() << " " << endl;
        scan_wait_num = 0;
      }
    }
  }
  PointCloudXYZI().swap(*pcl_w_wait_pub);
}

void LIVMapper::publish_visual_sub_map(const ros::Publisher &pubSubVisualMap)
{
  if (!localizationOutputAllowed()) return;
  PointCloudXYZI::Ptr laserCloudFullRes(visual_sub_map);
  int size = laserCloudFullRes->points.size(); if (size == 0) return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laserCloudFullRes;
  if (1)
  {
    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = measurementStamp();
    laserCloudmsg.header.frame_id = world_frame_;
    pubSubVisualMap.publish(laserCloudmsg);
  }
}

void LIVMapper::publish_effect_world(const ros::Publisher &pubLaserCloudEffect, const std::vector<PointToPlane> &ptpl_list)
{
  if (!localizationOutputAllowed()) return;
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++)
  {
    laserCloudWorld->points[i].x = ptpl_list[i].point_w_[0];
    laserCloudWorld->points[i].y = ptpl_list[i].point_w_[1];
    laserCloudWorld->points[i].z = ptpl_list[i].point_w_[2];
  }
  sensor_msgs::PointCloud2 laserCloudFullRes3;
  pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
  laserCloudFullRes3.header.stamp = measurementStamp();
  laserCloudFullRes3.header.frame_id = world_frame_;
  pubLaserCloudEffect.publish(laserCloudFullRes3);
}

template <typename T> void LIVMapper::set_posestamp(T &out)
{
  out.position.x = primaryState().pos_end(0);
  out.position.y = primaryState().pos_end(1);
  out.position.z = primaryState().pos_end(2);
  out.orientation.x = geoQuat.x;
  out.orientation.y = geoQuat.y;
  out.orientation.z = geoQuat.z;
  out.orientation.w = geoQuat.w;
}

void LIVMapper::publish_odometry(const ros::Publisher &pubOdomAftMapped)
{
  std::lock_guard<std::mutex> lock(mtx_buffer);
  if (!localizationOutputAllowed() || !ekf_finish_once || event_revision_ != propagation_revision_ ||
      !ImuProcess::validState(primaryState()) || localizationSensorsStaleLocked()) {
    if (corridor_mapping_) throw std::runtime_error("Corridor posterior revoked before publication");
    return;
  }
  odomAftMapped.header.frame_id = world_frame_;
  odomAftMapped.child_frame_id = "aft_mapped";
  odomAftMapped.header.stamp = measurementStamp(); //.ros::Time()fromSec(last_timestamp_lidar);
  set_posestamp(odomAftMapped.pose.pose);
  Eigen::Matrix<double,6,6> pose_cov=primaryState().cov.block<6,6>(0,0);
  if(!g_right_invariant_en)
  {
    Eigen::Matrix<double,6,6> tangent=Eigen::Matrix<double,6,6>::Identity();
    tangent.topLeftCorner<3,3>()=primaryState().rot_end;
    pose_cov=tangent*pose_cov*tangent.transpose();
  }
  if (!pose_cov.allFinite()) {
    if (corridor_mapping_) throw std::runtime_error("Invalid corridor pose covariance");
    return;
  }
  for(int row=0;row<6;++row) for(int col=0;col<6;++col)
    odomAftMapped.pose.covariance[row*6+col]=pose_cov((row+3)%6,(col+3)%6);
  if (!validOdometry(odomAftMapped)) {
    if (corridor_mapping_) throw std::runtime_error("Invalid corridor odometry");
    return;
  }
  // Keep the revision lock until both pose and registered scan have been
  // enqueued. A concurrent IMU reset must not invalidate just one of them.
  sensor_msgs::PointCloud2 registered;
  if (corridor_mapping_) {
    Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
    imu_from_lidar.linear() = extR;
    imu_from_lidar.translation() = extT;
    const bool admitted = !voxelmap_manager->map_update_blocked_ && voxelmap_manager->lastUpdateSucceeded();
    const auto scan = corridor_mapping_->insert(odomAftMapped.header.stamp.toNSec(), *feats_down_body,
                                               imu_from_lidar, admitted);
    if (!scan.empty()) {
      pcl::toROSMsg(scan, registered);
      registered.header = odomAftMapped.header;
    }
  }
  if(localization_)
  {
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.header=odomAftMapped.header; pose.pose=odomAftMapped.pose;
    localization_pose_pub_.publish(pose);
    tracePoseLocked("/localization/pose", pose);
  }

  tf2::Transform transform;
  tf2::Quaternion q;
  transform.setOrigin(tf2::Vector3(primaryState().pos_end(0), primaryState().pos_end(1), primaryState().pos_end(2)));
  q.setW(geoQuat.w);
  q.setX(geoQuat.x);
  q.setY(geoQuat.y);
  q.setZ(geoQuat.z);
  transform.setRotation(q);
  const auto transform_message = createTransformStamped(transform, odomAftMapped.header.stamp, world_frame_, "aft_mapped");
  tf_broadcaster.sendTransform(transform_message);
  tracePoseLocked("/tf", transform_message);
  pubOdomAftMapped.publish(odomAftMapped);
  tracePoseLocked("/aft_mapped_to_init", odomAftMapped);
  if (!registered.data.empty()) pubLaserCloudFullRes.publish(registered);
}

void LIVMapper::publish_mavros(const ros::Publisher &mavros_pose_publisher)
{
  std::lock_guard<std::mutex> lock(mtx_buffer);
  if (!localizationOutputAllowed() || !ekf_finish_once || event_revision_ != propagation_revision_ ||
      !ImuProcess::validState(primaryState()) || localizationSensorsStaleLocked()) return;
  msg_body_pose.header.stamp = measurementStamp();
  msg_body_pose.header.frame_id = world_frame_;
  set_posestamp(msg_body_pose.pose);
  if (msg_body_pose.header.frame_id.empty() || !validPose(msg_body_pose.pose)) return;
  mavros_pose_publisher.publish(msg_body_pose);
  tracePoseLocked("/mavros/vision_pose/pose", msg_body_pose);
}

void LIVMapper::publish_path(const ros::Publisher &pubPath)
{
  std::lock_guard<std::mutex> lock(mtx_buffer);
  if (!localizationOutputAllowed() || !ekf_finish_once || event_revision_ != propagation_revision_ ||
      !ImuProcess::validState(primaryState()) || localizationSensorsStaleLocked()) return;
  set_posestamp(msg_body_pose.pose);
  msg_body_pose.header.stamp = measurementStamp();
  msg_body_pose.header.frame_id = world_frame_;
  if (world_frame_.empty() || path.header.frame_id != world_frame_ || !validPose(msg_body_pose.pose) ||
      std::any_of(path.poses.begin(), path.poses.end(), [&](const auto &pose) {
        return pose.header.frame_id != world_frame_ || pose.header.stamp.nsec >= 1000000000u ||
               pose.header.stamp > msg_body_pose.header.stamp || !validPose(pose.pose);
      })) return;
  path.header.stamp = msg_body_pose.header.stamp;
  path.poses.push_back(msg_body_pose);
  pubPath.publish(path);
  tracePoseLocked("/path", path);
}
