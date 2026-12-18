// SPDX-License-Identifier: GPL-2.0-only
#include "LIVMapper.h"
#include "localization_state.h"
#include <opencv2/imgcodecs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <filesystem>
#include <set>

void LIVMapper::readLocalizationParameters()
{
#define LOC_PARAM(field) node.param("localization/" #field,localization_config_.field,localization_config_.field)
  LOC_PARAM(enabled); LOC_PARAM(map_path); LOC_PARAM(metadata_path); LOC_PARAM(calibration_id); LOC_PARAM(frame_id);
  LOC_PARAM(async_verify_en); LOC_PARAM(direction_check_en); LOC_PARAM(cross_view_en);
  LOC_PARAM(evidence_path); LOC_PARAM(evidence_sha256);
  LOC_PARAM(full_scan_quality_en); LOC_PARAM(full_scan_max_age);
  LOC_PARAM(map_sigma); LOC_PARAM(kiss_resolution); LOC_PARAM(fine_resolution); LOC_PARAM(query_radius);
  LOC_PARAM(tile_size); LOC_PARAM(tile_stride); LOC_PARAM(min_inliers); LOC_PARAM(min_query_points); LOC_PARAM(threads);
  LOC_PARAM(whole_map_max_voxels);
  LOC_PARAM(correspondence_distance); LOC_PARAM(overlap_min); LOC_PARAM(rmse_max); LOC_PARAM(gravity_max_deg);
  LOC_PARAM(observability_ratio); LOC_PARAM(verify_translation); LOC_PARAM(verify_rotation_deg);
  LOC_PARAM(ambiguity_overlap); LOC_PARAM(ambiguity_rmse); LOC_PARAM(match_timeout); LOC_PARAM(retry_delay); LOC_PARAM(max_attempts);
  LOC_PARAM(stationary_seconds); LOC_PARAM(stationary_frames); LOC_PARAM(stationary_translation); LOC_PARAM(stationary_rotation_deg);
  LOC_PARAM(motion_query);
  LOC_PARAM(multi_hypothesis_en); LOC_PARAM(map_index_path);
  LOC_PARAM(btc_index_path); LOC_PARAM(btc_top_k);
  LOC_PARAM(motion_imu_gap); LOC_PARAM(motion_local_scale); LOC_PARAM(motion_parallax);
  LOC_PARAM(query_image_capacity); LOC_PARAM(query_image_seconds);
  LOC_PARAM(continue_after_motion); LOC_PARAM(gravity_search);
  bool save_queries=false;
  node.param("evaluation/save_relocalization_queries",save_queries,false);
  if(save_queries) node.getParam("evaluation/output_dir",localization_config_.query_record_dir);
  LOC_PARAM(gyro_max); LOC_PARAM(gyro_std_max); LOC_PARAM(acc_std_max); LOC_PARAM(sensor_timeout);
  LOC_PARAM(bad_seconds); LOC_PARAM(no_observation_seconds); LOC_PARAM(low_lidar_seconds); LOC_PARAM(good_seconds);
  LOC_PARAM(tracking_support_seconds);
  LOC_PARAM(recovering_seconds); LOC_PARAM(recovering_frames); LOC_PARAM(tracking_min_matches); LOC_PARAM(good_min_matches);
  LOC_PARAM(tracking_min_ratio); LOC_PARAM(good_min_ratio); LOC_PARAM(bad_rms); LOC_PARAM(visual_q_min);
  LOC_PARAM(max_position_variance); LOC_PARAM(max_rotation_variance); LOC_PARAM(reset_rotation_std_deg);
  LOC_PARAM(reset_position_std); LOC_PARAM(reset_velocity_std); LOC_PARAM(reset_exposure_std);
  LOC_PARAM(reset_gyro_bias_std); LOC_PARAM(reset_acc_bias_std); LOC_PARAM(reset_gravity_std);
  LOC_PARAM(max_lidar_buffer); LOC_PARAM(max_imu_buffer);
#undef LOC_PARAM
  if(!localization_config_.enabled) return;
  localization_config_.validate();
  if(!lidar_en || !imu_en) throw std::invalid_argument("fixed-map localization requires LiDAR and IMU");
  if(localization_config_.map_path.empty() || localization_config_.metadata_path.empty())
    throw std::invalid_argument("localization/map_path and metadata_path are required");
  if(lag_smooth_>0) throw std::invalid_argument("fixed-map localization requires lio/lag_smooth=0");
  world_frame_=localization_config_.frame_id;
  pcd_save_en=false;
  velocity_init_en_=false;
  gravity_align_en=false;
}

void LIVMapper::initializeLocalization()
{
  if(!localization_config_.enabled) return;
  if(!localization_config_.query_record_dir.empty()) {
    const auto path=std::filesystem::path(localization_config_.query_record_dir)/"sensor_queues.csv";
    std::filesystem::create_directories(path.parent_path());
    if(std::filesystem::exists(std::filesystem::symlink_status(path))) throw std::runtime_error("queue log exists");
    localization_queue_log_.exceptions(std::ios::badbit|std::ios::failbit);
    localization_queue_log_.open(path);
    localization_queue_log_<<"ros_ns,processed_ns,lidar_peak,imu_peak,image_peak,lidar_drops,imu_drops,image_drops\n";
  }
  const auto map_prepare_start=std::chrono::steady_clock::now();
  prior_map_=sa_localization::PriorMapManager::load(localization_config_);
  localization_config_.retry_by_stamp=!direct_bag_path_.empty() && prior_map_->btcPlaceCount()>0;
  ROS_INFO("[ LOCALIZATION ] query-independent map preparation: %.3f s",
    std::chrono::duration<double>(std::chrono::steady_clock::now()-map_prepare_start).count());
  std::vector<V3D> points;
  points.reserve(prior_map_->cloud().size());
  for(const auto& p:prior_map_->cloud()) points.push_back(p.getVector3fMap().cast<double>());
  voxelmap_manager->loadPriorMap(points,localization_config_.map_sigma);
  voxelmap_manager->world_frame_=world_frame_;
  lidar_map_inited=true;
  if(localization_config_.multi_hypothesis_en && img_en && vio_manager->cam) {
    auto camera=std::make_shared<sa_localization::QueryCamera>();
    auto* model=vio_manager->cam;
    camera->T_camera_lidar.linear()<<MAT_FROM_ARRAY(cameraextrinR);
    camera->T_camera_lidar.translation()<<VEC_FROM_ARRAY(cameraextrinT);
    camera->width=model->width();camera->height=model->height();
    camera->focal=std::max(model->fx(),model->fy());
    camera->project=[model](const Eigen::Vector3d& X){return model->world2cam(X);};
    camera->ray=[model](const Eigen::Vector2d& uv){return model->cam2world(uv);};
    if(!image_valid_mask_.empty()) {
      auto mask=cv::imread(image_valid_mask_,cv::IMREAD_GRAYSCALE);
      if(mask.empty() || mask.cols!=camera->width || mask.rows!=camera->height)
        throw std::invalid_argument("invalid localization camera mask");
      camera->mask=std::make_shared<const cv::Mat>(std::move(mask));
    }
    localization_config_.query_camera=std::move(camera);
  }
  localization_.reset(new sa_localization::RelocalizationManager(localization_config_,prior_map_,extR));
  localization_base_seq_=seq_name;
  localization_status_pub_=nh.advertise<sa_livo::LocalizationStatus>("/localization/status",10,true);
  localization_progress_pub_=nh.advertise<sa_livo::LocalizationProgress>("/localization/progress",100,true);
  localization_pose_pub_=nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/localization/pose",10);
  prior_map_pub_=nh.advertise<sensor_msgs::PointCloud2>("/localization/prior_map",1,true);
  relocalize_service_=nh.advertiseService("/localization/relocalize",&LIVMapper::requestRelocalization,this);
  sensor_msgs::PointCloud2 message;
  pcl::toROSMsg(prior_map_->cloud(),message);
  message.header.frame_id=world_frame_;
  message.header.stamp=ros::Time::now();
  prior_map_pub_.publish(message);
  publishLocalizationStatus(true);
  ROS_INFO("[ LOCALIZATION ] loaded %zu map points, %zu BTC places, %zu search tiles, version=%s",
    points.size(),prior_map_->btcPlaceCount(),prior_map_->tiles().size(),prior_map_->metadata().version.c_str());
}

bool LIVMapper::requestRelocalization(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& response)
{
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    revokeImuLocked("manual relocalization request");
    imu_wait_reported_ = true; // The explicit manual request already reset the state machine.
    localization_->request("manual relocalization request");
    if(localization_config_.multi_hypothesis_en) {
      ++image_time_epoch_; // Also reject callbacks still decoding an old image.
      img_buffer.clear();img_time_buffer.clear();img2_buffer.clear();img2_time_buffer.clear();
    }
    LidarMeasures=LidarMeasureGroup(); lidar_pushed=false;
  }
  response.success=true; response.message="request accepted; completion is reported on /localization/status";
  publishLocalizationStatus(true);
  return true;
}

void LIVMapper::publishLocalizationStatus(bool force)
{
  if(!localization_) return;
  publishLocalizationProgress();
  const double wall=ros::WallTime::now().toSec();
  if(!force && wall-localization_status_wall_<0.2) return;
  localization_status_wall_=wall;
  sa_livo::LocalizationStatus message;
  message.header.stamp=ros::Time::now(); message.header.frame_id=world_frame_;
  message.state=static_cast<uint8_t>(localization_->state());
  message.state_name=sa_localization::stateName(localization_->state());
  message.valid=localizationOutputAllowed(); message.stop_required=!message.valid;
  message.reason=localization_->reason(); message.map_version=prior_map_->metadata().version;
  if(localization_->valid() && !message.valid && !imu_discontinuous_ &&
     !localization_clock_reset_ && !localization_buffer_overrun_)
    message.reason="tracking estimate is delayed";
  message.attempt_id=localization_->attemptId(); message.attempts=localization_->attempts();
  const auto& q=localization_->quality();
  message.source_stamp=sec2Stamp(std::max(0.,q.stamp));
  message.points=std::max(q.points,0); message.matches=std::max(q.matches,0); message.match_ratio=q.ratio();
  message.raw_residual_rms=q.raw_rms; message.gated_residual_rms=q.gated_rms;
  message.visual_quality=q.visual_q; message.visual_observations=std::max(q.visual_observations,0);
  message.position_variance=q.position_variance; message.rotation_variance=q.rotation_variance;
  message.correction_translation=q.correction_translation; message.correction_rotation=q.correction_rotation;
  message.degenerate=q.degenerate; message.information_eigenvalues=q.eigenvalues;
  localization_status_pub_.publish(message);
}

void LIVMapper::publishLocalizationProgress()
{
  if(!localization_ || !localization_progress_pub_ || localization_->processedStamp()<0) return;
  sa_livo::LocalizationProgress message;
  message.header.stamp=sec2Stamp(localization_->processedStamp());message.header.frame_id=world_frame_;
  message.epoch=localization_->sensorEpoch();
  message.state=static_cast<uint8_t>(localization_->state());
  message.state_name=sa_localization::stateName(localization_->state());
  message.valid=localizationOutputAllowed();message.attempt_id=localization_->attemptId();
  const auto& previous=localization_progress_last_;
  if(localization_progress_initialized_ && message.header.stamp==previous.header.stamp &&
     message.epoch==previous.epoch && message.state==previous.state &&
     message.valid==previous.valid && message.attempt_id==previous.attempt_id) return;
  localization_progress_last_=message;localization_progress_initialized_=true;
  localization_progress_pub_.publish(message);
}

bool LIVMapper::localizationSensorsStaleLocked() const
{
  if (!localization_) return false;
  const double ros_now = ros::Time::now().toSec();
  if (localization_ros_time_ >= 0. && ros_now < localization_ros_time_) return true;
  if (last_timestamp_lidar < 0. || last_timestamp_imu < 0.) return false;
  const double now = direct_bag_path_.empty() ? ros_now
                                             : std::max(last_timestamp_lidar,last_timestamp_imu);
  return now > 0. && (now-last_timestamp_lidar > localization_config_.sensor_timeout ||
                      now-last_timestamp_imu > localization_config_.sensor_timeout);
}

bool LIVMapper::localizationOutputAllowed() const
{
  if(imu_discontinuous_ || localization_clock_reset_ || localization_buffer_overrun_) return false;
  if(!localization_) return true;
  if(!localization_->valid()) return false;
  if(!direct_bag_path_.empty()) return true; // offline replay has no live ROS clock deadline
  const double now=ros::Time::now().toSec();
  return localization_->validAt(now) && now>=localization_ros_time_ &&
         now-localization_->quality().stamp<=2*localization_config_.sensor_timeout;
}

bool LIVMapper::processLocalization()
{
  if(!localization_) return false;
  const double ros_now=ros::Time::now().toSec();
  if(localization_ros_time_>=0 && ros_now<localization_ros_time_) localization_clock_reset_=true;
  localization_ros_time_=ros_now;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if(localization_queue_log_.is_open() &&
       (ros_now<last_queue_report_ || ros_now-last_queue_report_>.05 || localization_buffer_overrun_)) {
      const auto& q=localization_queues_;
      localization_queue_log_<<std::llround(ros_now*1e9)<<','<<std::llround(localization_->processedStamp()*1e9)
        <<','<<q.lidar<<','<<q.imu<<','<<q.image<<','<<q.lidar_drops<<','<<q.imu_drops<<','<<q.image_drops<<std::endl;
      last_queue_report_=ros_now;
    }
    if (localization_clock_reset_.exchange(false)) {
      revokeImuLocked("clock rollback");
      localization_->clockReset();
      imu_wait_reported_ = true;
      independent_echoes_.clear();
      lid_raw_data_buffer.clear(); lid_header_time_buffer.clear(); imu_buffer.clear();
      img_buffer.clear(); img_time_buffer.clear(); img2_buffer.clear(); img2_time_buffer.clear();
      LidarMeasures=LidarMeasureGroup(); lidar_pushed=false; localization_boundary_.reset();
      last_timestamp_lidar=last_timestamp_imu=last_timestamp_img=last_timestamp_img2=-1;
      first_lidar_header_time_=last_img_kept_time_=-1;
      image_slot_=-1;
      ++image_time_epoch_;
      path.poses.clear();
    }
    if (localization_buffer_overrun_.exchange(false)) {
      independent_echoes_.clear();
      revokeImuLocked("sensor queue overrun; discarded integration continuity");
    }
    if (imu_discontinuous_ && !imu_wait_reported_) {
      localization_->sensorWait(imu_rejection_reason_);
      LidarMeasures=LidarMeasureGroup();
      lidar_pushed=false;
      imu_wait_reported_ = true;
    }
  }
  localization_->poll();
  direct_localization_pause_=localization_->state()==sa_localization::State::RELOCALIZING;
  double lidar_stamp,imu_stamp;
  uint64_t boundary_revision;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    lidar_stamp=last_timestamp_lidar; imu_stamp=last_timestamp_imu;
    boundary_revision=propagation_revision_;
  }
  const double now=direct_bag_path_.empty() ? ros::Time::now().toSec() : std::max(lidar_stamp,imu_stamp);
  if(lidar_stamp>=0 && imu_stamp>=0 && now>0 &&
      (now-lidar_stamp>localization_config_.sensor_timeout || now-imu_stamp>localization_config_.sensor_timeout)) {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (!imu_discontinuous_) {
      revokeImuLocked("LiDAR or IMU stream is stale");
      imu_wait_reported_ = true;
      localization_->sensorWait("LiDAR or IMU stream is stale");
    }
    LidarMeasures=LidarMeasureGroup(); lidar_pushed=false;
  }
  if(localization_->hasConfirmedAtBoundary()) {
    // Do not dequeue the next scan to deliver a result already at the
    // current IMU boundary. A replay clock can lag sensor callbacks.
    const auto clock=direct_bag_path_.empty()?now:localization_->processedStamp();
    if(localization_->takeConfirmedAtBoundary(boundary_revision,clock))
      applyRelocalization(localization_->recovery(),boundary_revision);
    publishLocalizationStatus();
    return true;
  }
  if(direct_bag_path_.empty() && localization_->processesTracking()) {
    const double stamp=localization_->quality().stamp;
    // Judge liveness by the arrival of distinct synchronized updates. Their source
    // timestamps may trail the player while the estimator is processing a backlog.
    if(stamp>tracking_progress_stamp_) {
      tracking_progress_stamp_=stamp;
      tracking_progress_ros_time_=now;
    } else if(now-tracking_progress_ros_time_>2*localization_config_.sensor_timeout) {
      std::lock_guard<std::mutex> lock(mtx_buffer);
      revokeImuLocked("no synchronized tracking updates despite incoming sensors");
      imu_wait_reported_ = true;
      localization_->sensorWait("no synchronized tracking updates despite incoming sensors");
      LidarMeasures=LidarMeasureGroup();lidar_pushed=false;
    }
  } else {
    tracking_progress_stamp_=-1;
  }
  publishLocalizationStatus();
  if(localization_->processesTracking()) return false;
  sa_localization::Packet packet;
  uint64_t packet_revision;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (localization_clock_reset_ || localization_buffer_overrun_ || (imu_discontinuous_ && !imu_wait_reported_) ||
        lid_raw_data_buffer.empty()) return true;
    packet_revision = propagation_revision_;
    packet.propagation_version=packet_revision;
    if(localization_config_.multi_hypothesis_en) {
      packet.session=localization_->querySession();packet.imu_to_lidar=extT;
      packet.acc_bias=trusted_acc_bias_;packet.gyro_bias=trusted_gyro_bias_;
    }
    const auto cloud=lid_raw_data_buffer.front();
    if(!cloud || cloud->size()<2) {
      lid_raw_data_buffer.pop_front(); lid_header_time_buffer.pop_front(); sig_buffer.notify_all(); return true;
    }
    double duration=0;
    for(const auto& p:*cloud) if(std::isfinite(p.curvature)) duration=std::max(duration,double(p.curvature)/1000.);
    packet.stamp=lid_header_time_buffer.front()+duration;
    if (imu_buffer.empty() || last_timestamp_imu < packet.stamp) {
      // A revoked segment can leave the sequential bag feeder blocked on a
      // full queue of scans that have no inertial support. Make space for
      // the feeder to reach the next IMU segment.
      if (imu_discontinuous_ && !direct_bag_path_.empty() &&
          lid_raw_data_buffer.size() >= size_t(localization_config_.max_lidar_buffer)) {
        lid_raw_data_buffer.pop_front();
        lid_header_time_buffer.pop_front();
        ROS_WARN_THROTTLE(1., "Dropped unsupported LiDAR scan while waiting for a fresh IMU segment");
        sig_buffer.notify_all();
      }
      return true;
    }
    if(localization_boundary_) {
      const auto& m=*localization_boundary_;
      packet.imu.push_back({stamp2Sec(m.header.stamp),V3D(m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z),
        V3D(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z)});
    }
    while(!imu_buffer.empty() && stamp2Sec(imu_buffer.front()->header.stamp)<=packet.stamp) {
      localization_boundary_=imu_buffer.front(); imu_buffer.pop_front();
      const auto& m=*localization_boundary_;
      packet.imu.push_back({stamp2Sec(m.header.stamp),V3D(m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z),
        V3D(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z)});
    }
    const bool need_point_times=localization_config_.direction_check_en || localization_config_.motion_query || localization_config_.continue_after_motion;
    if(localization_config_.multi_hypothesis_en && need_point_times && !imu_buffer.empty() && !packet.imu.empty() &&
       packet.imu.back().stamp<packet.stamp) {
      // Interpolate the right endpoint without consuming the next segment.
      const auto& m=*imu_buffer.front();
      const auto& left=packet.imu.back();
      const double dt=stamp2Sec(m.header.stamp)-left.stamp;
      if(dt>0 && dt<=localization_config_.motion_imu_gap) {
        const double f=(packet.stamp-left.stamp)/dt;
        sa_localization::ImuSample endpoint{packet.stamp,
          (1-f)*left.acceleration+f*V3D(m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z),
          (1-f)*left.gyro+f*V3D(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z)};
        if(localization_config_.motion_query || localization_config_.continue_after_motion)
          packet.imu.push_back(endpoint);
        else packet.evidence_boundary=endpoint;
      }
    }
    const auto head=lid_header_time_buffer.front();
    const auto raw=scan_source_ns_.find(head);
    packet.scan_id=raw==scan_source_ns_.end()?ros::Time(head).toNSec():raw->second;
    if(localization_config_.direction_check_en) {
      auto it=independent_echoes_.find(head);
      if(it!=independent_echoes_.end()) {
        packet.scan_id=it->second.header_ns;
        packet.independent=std::move(it->second.points);
        independent_echoes_.erase(it);
      }
    }
    packet.cloud.reserve(cloud->size());
    if (need_point_times) packet.point_time_from_end.reserve(cloud->size());
    for(const auto& p:*cloud) {
      packet.cloud.push_back(pcl::PointXYZ(p.x,p.y,p.z));
      if (need_point_times)
        packet.point_time_from_end.push_back(float(double(p.curvature)/1000.-duration));
    }
    lid_raw_data_buffer.pop_front(); lid_header_time_buffer.pop_front();
    while(!img_time_buffer.empty() && img_time_buffer.front()+exposure_time_init<=packet.stamp) {
      if(localization_config_.multi_hypothesis_en) {
        sa_localization::QueryImage image;
        image.session=packet.session;image.calibration_id=localization_config_.calibration_id;
        image.model=localization_config_.query_camera;
        image.header_ns=img_time_buffer.front().header_ns;
        image.correction_ns=std::llround(img_time_offset*1e9)+std::llround(exposure_time_init*1e9);
        image.stamp=img_time_buffer.front().synchronized+exposure_time_init;
        // The callback already owns its decoded image. Transfer that buffer
        // before popping it and leave all feature extraction outside this lock.
        image.pixels=std::make_shared<const cv::Mat>(std::move(img_buffer.front()));
        packet.images.push_back(std::move(image));
        if(packet.images.size()>size_t(localization_config_.query_image_capacity))packet.images.erase(packet.images.begin());
      }
      img_time_buffer.pop_front(); img_buffer.pop_front();
    }
    while(!img2_time_buffer.empty() && img2_time_buffer.front()<=packet.stamp) { img2_time_buffer.pop_front(); img2_buffer.pop_front(); }
    sig_buffer.notify_all();
  }
  bool gap=packet.imu.empty();
  for(size_t i=1;i<packet.imu.size();++i) gap|=packet.imu[i].stamp-packet.imu[i-1].stamp>localization_config_.sensor_timeout;
  if(gap || packet.stamp-packet.imu.back().stamp>localization_config_.sensor_timeout) {
    localization_->rejectPacket(packet.stamp,"missing IMU coverage for relocalization scan");
    publishLocalizationStatus(); // the direct-bag loop may exit immediately after this final packet
    return true;
  }
  if(localization_->ingest(packet)) applyRelocalization(localization_->recovery(), packet_revision);
  direct_localization_pause_=localization_->state()==sa_localization::State::RELOCALIZING;
  publishLocalizationStatus();
  return true;
}

void LIVMapper::applyRelocalization(const sa_localization::Recovery& recovery,
                                     std::optional<uint64_t> packet_revision)
{
  {
  std::lock_guard<std::mutex> lock(mtx_buffer);
  if(localization_config_.async_verify_en && localization_boundary_ &&
     stamp2Sec(localization_boundary_->header.stamp)>recovery.stamp+1.e-6) {
    localization_->sensorWait("IMU boundary ahead of verified recovery");
    return;
  }
  if(localization_config_.async_verify_en && (localizationSensorsStaleLocked() ||
     (direct_bag_path_.empty() && ros::Time::now().toSec()-recovery.stamp>localization_config_.sensor_timeout))) {
    localization_->sensorWait("stale sensor time before recovery");
    return;
  }
  if (!localization_boundary_ || localization_clock_reset_ || localization_buffer_overrun_ ||
      (localization_config_.multi_hypothesis_en && recovery.session!=localization_->querySession()) ||
      (packet_revision && *packet_revision != propagation_revision_)) {
    if(packet_revision && *packet_revision != propagation_revision_)
      localization_->sensorWait("stale propagation revision before recovery");
    return;
  }
  Eigen::Isometry3d extrinsic=Eigen::Isometry3d::Identity(); extrinsic.linear()=extR; extrinsic.translation()=extT;
  const StatesGroup restored=makeRecoveredState(recovery,extrinsic,prior_map_->metadata().gravity,trusted_acc_bias_,
                                                localization_config_,trusted_gyro_bias_);
  p_imu->resetForRelocalization(recovery.stamp,localization_boundary_,restored,recovery.mean_acc);
  latest_ekf_acc_norm_ = p_imu->IMU_mean_acc_norm;
  _state=state_propagat=latest_ekf_state=imu_propagate=restored;
  voxelmap_manager->resetTracking(); voxelmap_manager->state_=restored;
  ++propagation_revision_;
  ++estimate_generation_;
  imu_discontinuous_ = false;
  imu_wait_reported_ = false;
  paired_vio_valid_ = false;
  latest_ekf_time=recovery.stamp; last_imu_prop_dt_=0; ekf_finish_once=true; state_update_flg=true; new_imu=false;
  prop_imu_buffer.clear();
  LidarMeasures=LidarMeasureGroup(); LidarMeasures.last_lio_update_time=recovery.stamp; lidar_pushed=false;
  combined_tail_=false; complete_scans_={}; scan_sizes_.clear(); quality_points_.clear(); accuracy_pending_points_.clear();
  while(!lid_header_time_buffer.empty() && lid_header_time_buffer.front()<recovery.stamp) { lid_header_time_buffer.pop_front(); lid_raw_data_buffer.pop_front(); }
  while(!imu_buffer.empty() && stamp2Sec(imu_buffer.front()->header.stamp)<=recovery.stamp) imu_buffer.pop_front();
  if (imu_prop_enable) {
    for (const auto &sample : imu_buffer) prop_imu_buffer.push_back(*sample);
    new_imu = !prop_imu_buffer.empty();
    if (new_imu) newest_imu = prop_imu_buffer.back();
  }
  while(!img_time_buffer.empty() && img_time_buffer.front()+exposure_time_init<=recovery.stamp) { img_time_buffer.pop_front(); img_buffer.pop_front(); }
  while(!img2_time_buffer.empty() && img2_time_buffer.front()<=recovery.stamp) { img2_time_buffer.pop_front(); img2_buffer.pop_front(); }
  if(sa_vio) sa_vio->reset(); if(sa_vio2) sa_vio2->reset(); if(vio_manager) vio_manager->resetTracking();
  _pv_list.clear(); visual_sub_map->clear(); feats_undistort->clear(); feats_down_body->clear(); feats_down_world->clear();
  pcl_w_wait_pub->clear(); pcl_wait_pub->clear(); pcl_rgb_wait_pub->clear();
  lag_poses_.clear(); lag_rel0_.clear(); ba_window_.clear(); ba_rel0_.clear(); ba_color_queue_.clear(); ba_ok_=false;
  pending_color_frame_=ColorFrameSnapshot(); have_prev_color_pose_=false; prev_color_t_=-1; prev_color_image_.release();
  have_last_good_att_=false; zupt_since_=-1; vinit_t0_=vinit_t1_=-1; velocity_init_done_=true;
  map_insert_counter_=0; gravity_align_finished=true; lidar_map_inited=true;
  path.poses.clear(); traj_lines_.clear(); traj_times_.clear();
  seq_name=localization_base_seq_+"_segment_"+std::to_string(++localization_segment_);
  localization_->committed(recovery.stamp);
  traceStateLocked();
  }
  sig_buffer.notify_all();
  ROS_INFO("[ LOCALIZATION ] applied recovery at %.6f, RMSE %.3f overlap %.3f",recovery.stamp,recovery.match.rmse,recovery.match.overlap);
  publishLocalizationStatus(true);
}

sa_localization::Quality LIVMapper::getTrackingQuality(bool visual) const
{
  sa_localization::Quality q;
  q.stamp=measurementStamp().toSec(); q.points=feats_down_size;
  if (visual && LidarMeasures.lio_vio_flg==VIO && !lio_only_event_)
    q.lidar_interval_start = camera_lidar_interval_start_;
  q.matches=voxelmap_manager->effct_feat_num_; q.degenerate=voxelmap_manager->degenerate_update_;
  q.eigenvalues=voxelmap_manager->fused_last_.eigenvals;
  q.visual_available=visual && sa_vio && sa_vio->windowSize()>=2;
  if(sa_vio) { q.visual_q=sa_vio->lastQuality(); q.visual_observations=sa_vio->numValidObs(); }
  q.position_variance=_state.cov.block<3,3>(StateIndex::Position,StateIndex::Position).trace();
  q.rotation_variance=_state.cov.block<3,3>(StateIndex::Rotation,StateIndex::Rotation).trace();
  q.finite=_state.rot_end.allFinite() && _state.pos_end.allFinite() && _state.vel_end.allFinite() &&
    _state.bias_g.allFinite() && _state.bias_a.allFinite() && _state.gravity.allFinite() &&
    std::isfinite(_state.inv_expo_time) && _state.cov.allFinite();
  if(q.finite) {
    Eigen::LDLT<Matrix<double,DIM_STATE,DIM_STATE>> factor(0.5*(_state.cov+_state.cov.transpose()));
    q.finite=factor.info()==Eigen::Success && factor.isPositive() &&
      std::abs(_state.rot_end.determinant()-1)<1e-3;
  }
  q.solved=!q.degenerate && voxelmap_manager->lastUpdateSucceeded();
  q.correction_translation=(_state.pos_end-state_propagat.pos_end).norm();
  q.correction_rotation=sa_localization::rotationDistance(state_propagat.rot_end,_state.rot_end);
  double raw2=0,gated2=0; int n=0,ng=0;
  const auto& planes=voxelmap_manager->plane_cache_;
  for(size_t i=0;i<planes.size() && i<feats_down_body->size();++i) {
    if(!planes[i].valid) continue;
    const auto& p=(*feats_down_body)[i];
    const V3D world=_state.rot_end*(extR*V3D(p.x,p.y,p.z)+extT)+_state.pos_end;
    const double residual=planes[i].normal.dot(world)+planes[i].d;
    if(!std::isfinite(residual)) continue;
    raw2+=residual*residual; ++n;
    if(planes[i].sigma2>0 && residual*residual/planes[i].sigma2<=voxelmap_manager->config_setting_.chi2_thres_) { gated2+=residual*residual; ++ng; }
  }
  if(n) q.raw_rms=std::sqrt(raw2/n);
  if(ng) q.gated_rms=std::sqrt(gated2/ng);
  else if(baseline_lio_state_estimation_) q.gated_rms=q.raw_rms;
  return q;
}

void LIVMapper::completeScanQuality(sa_localization::Quality& q)
{
  if(!q.solved || !q.finite || !feats_undistort || quality_points_.size()!=feats_undistort->size()) {
    complete_scans_={};
    q.solved=false;
    return;
  }
  auto& map=*voxelmap_manager;
  const auto& cfg=map.config_setting_;
  const M3D R=_state.rot_end*extR;
  const V3D t=_state.rot_end*extT+_state.pos_end;
  // Only score once all original point IDs are present. Re-sample in a
  // fixed grid after assembly to avoid camera-dependent voxel counts.
  for(size_t i=0;i<quality_points_.size();++i) {
    const auto [id,index]=quality_points_[i];
    auto it=scan_sizes_.find(id);
    if(it==scan_sizes_.end()) continue;
    const auto& p=(*feats_undistort)[i];
    auto points=complete_scans_.observe(id,it->second,index,R*V3D(p.x,p.y,p.z)+t);
    if(!points) continue;
    scan_sizes_.erase(it);
    std::set<std::array<int64_t,3>> cells;
    const double leaf=std::max(.01,filter_size_surf_min);
    int matches=0,n=0;
    double ss=0.;
    for(const V3D& w:*points) {
      auto cell=(w/leaf).array().floor().cast<int64_t>().eval();
      if(!cells.insert({cell[0],cell[1],cell[2]}).second) continue;
      pointWithVar v{};
      v.point_w=w; v.point_b=R.transpose()*(w-t);
      calcBodyCov(v.point_b,cfg.dept_err_,cfg.beam_err_,v.body_var,cfg.near_range_extra_m_,cfg.near_range_scale_m_);
      v.var_nostate=R*v.body_var*R.transpose();
      v.var=v.var_nostate+_state.cov.block<3,3>(3,3);
      bool hit=false;
      PointToPlane plane;
      if(cfg.adaptive_support_en_) map.build_single_residual_v2(v,hit,plane);
      else map.build_single_residual_sa(v,hit,plane);
      if(!hit) continue;
      Eigen::Matrix<double,6,1> J;
      J << w-plane.center_,-plane.normal_;
      const double variance=cfg.epsilon0_+cfg.plane_var_scale_*J.dot(plane.plane_var_*J)+
                            plane.normal_.dot(v.var_nostate*plane.normal_);
      const double err=plane.normal_.dot(w)+plane.d_;
      if(!std::isfinite(err) || !(variance>0.) || !std::isfinite(variance)) continue;
      ss+=err*err; ++n;
      if(err*err<=variance*cfg.chi2_thres_) ++matches;
    }
    q.scans.push_back({id,int(cells.size()),matches,n?std::sqrt(ss/n):0.});
    ROS_INFO_STREAM("[ FULL SCAN ] id="<<id<<" matches="<<matches<<" points="<<cells.size());
  }
}

bool LIVMapper::checkLocalizationQuality(bool visual, bool has_lidar_points)
{
  if(!localization_) return true;
  sa_localization::Quality quality;
  if (has_lidar_points) {
    quality=getTrackingQuality(visual);
    if(localization_config_.full_scan_quality_en) {
      if(visual && !lio_only_event_) completeScanQuality(quality);
      else if((slam_mode_==ONLY_LIO || lio_only_event_) && !combined_tail_ && !lidar_pushed && full_lio_scan_ns_)
        quality.scans.push_back({full_lio_scan_ns_,
                                 quality.points,quality.matches,quality.raw_rms});
      full_lio_scan_ns_=0;
      combined_tail_=false;
    }
  } else {
    quality.stamp=measurementStamp().toSec();
    quality.solved=false;
  }
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (event_revision_ != propagation_revision_ || imu_discontinuous_ ||
        localization_clock_reset_ || localization_buffer_overrun_) return false;
    localization_->updateQuality(quality);
    if (localization_->valid()) {
      if (_state.bias_a.allFinite() && _state.bias_a.norm()<2.) trusted_acc_bias_=_state.bias_a;
      if (_state.bias_g.allFinite()) trusted_gyro_bias_=_state.bias_g;
      localization_->setRecoveryHint(_state.pos_end);
    }
    if (!localization_->processesTracking()) {
      LidarMeasures=LidarMeasureGroup();
      lidar_pushed=false;
    }
    traceStateLocked();
  }
  publishLocalizationStatus(true);
  return localization_->valid() || localization_->state()==sa_localization::State::RECOVERING;
}

void LIVMapper::saveMapMetadata(const std::string& pcd_path, const Eigen::Vector3d* map_gravity) const
{
  const auto& gravity=map_gravity ? *map_gravity : _state.gravity;
  if(!gravity.allFinite() || std::abs(gravity.norm()-G_m_s2)>0.5) {
    ROS_WARN("Map saved without metadata: gravity was not initialized"); return;
  }
  sa_localization::MapMetadata metadata;
  // map is a name for the saved world coordinates; no numerical rotation is applied.
  metadata.frame_id=localization_config_.frame_id;
  metadata.gravity=gravity; metadata.calibration_id=localization_config_.calibration_id;
  metadata.version=seq_name+"_"+std::to_string(ros::WallTime::now().toNSec());
  metadata.save(pcd_path+".yaml");
}
