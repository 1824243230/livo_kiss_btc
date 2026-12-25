#include "LIVMapper.h"
#include "corridor_mapping.h"
#include <opencv2/imgcodecs.hpp>
#include <Eigen/Eigenvalues>
#include <filesystem>
#include <iomanip>

void LIVMapper::initializeLoopClosure()
{
  if(evaluation_output_dir_.empty())
    evaluation_output_dir_=std::string(ROOT_DIR)+"Log/result/"+seq_name;
  if(!image_valid_mask_.empty()) {
    cv::Mat mask=cv::imread(image_valid_mask_,cv::IMREAD_GRAYSCALE);
    if(mask.empty() || !sa_vio) throw std::runtime_error("Invalid image valid mask");
    sa_vio->setValidMask(mask);
  }
  auto cfg=sa_loop::loadLoopConfig(node,evaluation_output_dir_,!direct_bag_path_.empty());
  cfg.T_imu_lidar.linear()=extR;
  cfg.T_imu_lidar.translation()=extT;
  collect_scan_ids_=(cfg.enabled && cfg.multi_source_en) || scan_recovery_min_gate_>0.;
  if(cfg.enabled && (slam_mode_!=LIVO || localization_ || lag_smooth_>0 || sa_ba_en_ ||
      use_baseline_vio_frontend_ || use_dual_event_))
    throw std::invalid_argument("BTC requires single-joint SA-LIVO mapping without fixed-map/lag/BA diagnostic modes");
  if(evaluation_enabled_ || cfg.enabled || record_observations_) {
    std::filesystem::create_directories(evaluation_output_dir_);
    if(std::filesystem::exists(evaluation_output_dir_+"/raw_trajectory.tum"))
      throw std::runtime_error("Evaluation output exists; choose a new output directory");
    if(record_observations_) {
      const auto path=evaluation_output_dir_+"/observations.csv";
      if(std::filesystem::exists(path)) throw std::runtime_error("Observation output already exists");
      observation_stream_.open(path);
      if(!observation_stream_) throw std::runtime_error("Cannot open observation output");
      observation_stream_<<"stamp_ns,header_ns,correction_ns,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz,vx,vy,vz,solved,admitted,reason,rank"
          ",init_start_ns,init_end_ns,revision,innovation,plane_supports,visual_blocks,reject_visibility,reject_texture,"
          "reject_photometric,reject_geometry,reject_duplicate,track_hash,visual_q,observable_rank";
      for(const char* field:{"predicted_position","predicted_velocity","predicted_bg","predicted_ba","predicted_gravity"})
        for(int i=0;i<3;++i) observation_stream_<<','<<field<<i;
      for(const char* field:{"correction","predicted_variance","posterior_variance"})
        for(int i=0;i<DIM_STATE;++i) observation_stream_<<','<<field<<i;
      for(int i=0;i<6;++i) {
        observation_stream_<<",lidar_gain"<<i<<",visual_gain"<<i<<",gate"<<i;
        for(int j=0;j<6;++j) observation_stream_<<",direction"<<i<<'_'<<j;
      }
      observation_stream_<<",point_count,point_hash,imu_count,imu_hash,calibration_id\n";
      if(localization_config_.calibration_id.find_first_of(",\r\n")!=std::string::npos)
        throw std::invalid_argument("calibration_id must fit one CSV field");
      rejected_observations_.open(evaluation_output_dir_+"/rejected_observations.csv");
      if(!rejected_observations_) throw std::runtime_error("Cannot open event rejection trace");
      rejected_observations_<<"stamp_ns,header_ns,correction_ns,revision,point_count,point_hash,solved,admitted,reason\n";
    }
    livo_trajectory_stream_.open(evaluation_output_dir_+"/raw_trajectory.tum");
    livo_quality_stream_.open(evaluation_output_dir_+"/livo_quality.csv");
    if(!livo_trajectory_stream_ || !livo_quality_stream_) throw std::runtime_error("Cannot open LIVO evaluation output");
    livo_quality_stream_<<"timestamp,points,matches,raw_rms,gated_rms,degenerate,map_blocked,finite,frontend_ms,visual_valid,visual_rejected,visual_rms,q,visual_information_norm";
    for(const auto *prefix:{"lidar_lambda","joint_lambda","gate","lidar_scaled_lambda"})
      for(int k=0;k<6;++k) livo_quality_stream_<<','<<prefix<<k;
    livo_quality_stream_<<'\n';
  }
  if(cfg.enabled) loop_backend_.reset(new sa_loop::LoopClosureBackend(cfg,nh));
}

void LIVMapper::recordRejectedFrame(const std::string& reason)
{
  // A rejected prediction has no committed pose. Keep its time identity in
  // a separate stream to retain the one-to-one TUM / observation relation.
  if(!rejected_observations_.is_open() || LidarMeasures.measures.empty()) return;
  const auto& event=LidarMeasures.measures.back();
  const int64_t stamp_ns=event.image_header_ns>=0 ? event.image_header_ns+event.image_correction_ns :
                         std::llround(std::max(event.lio_time,event.vio_time)*1e9);
  rejected_observations_<<stamp_ns<<','<<event.image_header_ns<<','<<event.image_correction_ns<<','
      <<event_revision_<<','<<event_point_count_<<','<<event_point_hash_<<",0,0,"<<reason<<'\n';
  if(!rejected_observations_) throw std::runtime_error("Event rejection trace write failed");
}

void LIVMapper::writeFramePose(std::ostream& stream, double stamp, const Eigen::Isometry3d& pose) const
{
  if (!corridor_mapping_) {
    sa_loop::writePose(stream,stamp,pose);
    return;
  }
  // ROS timestamps are integers. Converting an epoch stamp to double and
  // formatting it to 9 decimals can disagree even with ros::Time::fromSec.
  const auto ns = corridor_mapping_->stampNs();
  const Eigen::Quaterniond q(pose.linear());
  stream << ns / 1000000000LL << '.' << std::setfill('0') << std::setw(9)
         << ns % 1000000000LL << std::setfill(' ') << ' '
         << std::fixed << std::setprecision(9) << pose.translation().transpose() << ' '
         << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  if (!stream) throw std::runtime_error("Corridor trajectory write failed");
}

void LIVMapper::publishGyroHeadingLocked(double stamp, const Eigen::Isometry3d& pose)
{
  Eigen::Isometry3d corrected, refined;
  const bool ok=gyro_heading_.update(stamp,pose,heading_samples_,corrected);
  if(ok && inertial_tau_s_>0. &&
     !inertial_offset_.update(stamp,corrected,_state.bias_a,heading_samples_,G_m_s2,
                              p_imu->IMU_mean_acc_norm,inertial_tau_s_,refined)) {
    ROS_ERROR_STREAM("Inertial offset output stopped at " << std::setprecision(15) << stamp
                     << ". Check samples, scale and pose continuity. Gyro heading continues.");
    inertial_tau_s_=0.;
  }
  // Keep the legacy inertial comparison and its time constant independent.
  // Spatial history always consumes the unmodified local chart.
  Eigen::Isometry3d candidate, corridor_pose;
  if(ok && corridor_tau_s_>0. &&
     (!corridor_offset_.update(stamp,corrected,_state.bias_a,heading_samples_,G_m_s2,
                               p_imu->IMU_mean_acc_norm,corridor_tau_s_,candidate) ||
      !corridor_field_.update(pose,candidate,corridor_pose))) {
    ROS_ERROR_STREAM("Corridor pose stopped at " << std::setprecision(15) << stamp
                     << ". Check IMU continuity and pose validity.");
    corridor_tau_s_=0.;
  }
  heading_samples_.clear();
  if(corridor_mapping_) {
    if(!ok || !(corridor_tau_s_>0.))
      throw std::runtime_error("Lost corridor correction continuity. Start a new mapping session");
    corridor_mapping_->commit(measurementStamp().toNSec(),_state,corridor_pose,g_right_invariant_en);
    latest_ekf_state = corridor_mapping_->state();
    if(local_trajectory_stream_.is_open()) {
      writeFramePose(local_trajectory_stream_,stamp,pose);
      if(!local_trajectory_stream_) throw std::runtime_error("Local trajectory write failed");
    }
  }
  if(!ok) {
    gyro_heading_en_=false;
    ROS_WARN_STREAM("Gyro heading output stopped at " << std::setprecision(15) << stamp
                    << " (check quiet initialization and IMU continuity). Raw LIVO continues.");
    return;
  }
  // Integrated updates already passed the revision checks in commitEstimate.
  if(!corridor_mapping_ && (!localizationOutputAllowed() || !ekf_finish_once ||
                           event_revision_!=propagation_revision_)) {
    gyro_heading_en_=false;
    ROS_WARN("Gyro heading output stopped after IMU discontinuity");
    return;
  }
  const auto publish = [&](const Eigen::Isometry3d& estimate, std::ofstream& stream,
                           const ros::Publisher& publisher, const char* suffix) {
    if(stream.is_open()) {
      writeFramePose(stream,stamp,estimate);
      if(!stream) {
        ROS_ERROR_STREAM("Failed to write trajectory " << suffix);
        stream.close();
      }
    }
    if(!publisher) return;
    geometry_msgs::PoseStamped msg;
    msg.header.stamp=measurementStamp();
    msg.header.frame_id=world_frame_+suffix;
    const Eigen::Quaterniond q(estimate.linear());
    auto& p=msg.pose.position;
    p.x=estimate.translation().x(); p.y=estimate.translation().y(); p.z=estimate.translation().z();
    auto& rot=msg.pose.orientation;
    rot.x=q.x(); rot.y=q.y(); rot.z=q.z(); rot.w=q.w();
    publisher.publish(msg);
  };
  publish(corrected,heading_stream_,heading_pub_,"_gyro_heading");
  if(inertial_tau_s_>0.) publish(refined,inertial_stream_,inertial_pub_,"_inertial_offset");
  if(corridor_tau_s_>0.) publish(corridor_pose,corridor_pose_stream_,corridor_pose_pub_,corridor_mapping_ ? "" : "_corridor");
}

void LIVMapper::recordLivoFrame(const InfoForm6 &visual,double quality,double elapsed_ms)
{
  if(!livo_trajectory_stream_.is_open() && !loop_backend_ && !gyro_heading_en_) return;
  sa_loop::FrontendSnapshot snapshot;
  const auto& event=LidarMeasures.measures.back();
  snapshot.stamp=event.vio_time;
  snapshot.admitted=!voxelmap_manager->map_update_blocked_ &&
      (!voxelmap_manager->config_setting_.observability_en_ || voxelmap_manager->lastUpdateSucceeded());
  const auto& posterior=primaryState();
  snapshot.gravity=posterior.gravity;
  snapshot.header_ns=event.image_header_ns;
  snapshot.correction_ns=event.image_correction_ns;
  snapshot.pose.linear()=posterior.rot_end;
  snapshot.pose.translation()=posterior.pos_end;
  if(gyro_heading_en_ && !corridor_mapping_) {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    publishGyroHeadingLocked(snapshot.stamp,snapshot.pose);
  }
  sa_loop::Matrix6 world_tangent=sa_loop::Matrix6::Identity();
  if(!g_right_invariant_en)world_tangent.topLeftCorner<3,3>()=posterior.rot_end;
  snapshot.covariance=world_tangent*posterior.cov.block<6,6>(0,0)*world_tangent.transpose();
  if(observation_stream_.is_open()) {
    const auto& manager=*voxelmap_manager;
    const auto& fused=manager.fused_last_;
    const auto& stats=sa_vio->localStats();
    const auto init=p_imu->initializationWindow();
    auto& out=observation_stream_;
    const int64_t stamp_ns=snapshot.header_ns>=0 ? snapshot.header_ns+snapshot.correction_ns :
                           std::llround(snapshot.stamp*1e9);
    out<<std::setprecision(17)<<stamp_ns<<','<<snapshot.header_ns<<','<<snapshot.correction_ns;
    const auto vector=[&](const auto& v){for(int i=0;i<v.size();++i) out<<','<<v(i);};
    vector(_state.bias_g);vector(_state.bias_a);vector(_state.gravity);vector(_state.vel_end);
    const bool solved=manager.lastUpdateSucceeded(), admitted=snapshot.admitted;
    const auto reason=manager.rejection_reason_.empty()?(admitted?"accepted":"blocked"):manager.rejection_reason_;
    out<<','<<solved<<','<<admitted<<','<<reason<<','<<fused.geometric_rank
       <<','<<init.first<<','<<init.second<<','<<event_revision_<<','<<fused.mean_innovation<<','<<fused.supports
       <<','<<stats.blocks<<','<<stats.visibility<<','<<stats.texture<<','<<stats.photometric<<','<<stats.geometry
       <<','<<stats.duplicate<<','<<stats.support_hash<<','<<quality<<','<<fused.observable_rank;
    vector(state_propagat.pos_end);vector(state_propagat.vel_end);vector(state_propagat.bias_g);
    vector(state_propagat.bias_a);vector(state_propagat.gravity);
    vector(_state-state_propagat);vector(state_propagat.cov.diagonal());vector(_state.cov.diagonal());
    for(int i=0;i<6;++i) {
      out<<','<<fused.lidar_gain(i)<<','<<fused.visual_gain(i)<<','
         <<(i<int(fused.gate_weights.size())?fused.gate_weights[i]:0.);
      vector(fused.directions.col(i));
    }
    out<<','<<event_point_count_<<','<<event_point_hash_<<','<<event_imu_count_<<','<<event_imu_hash_
       <<','<<localization_config_.calibration_id<<'\n';
    if(!out) throw std::runtime_error("Observation trace write failed");
  }
  if (constraint_observations_.is_open()) {
    constraint_observations_ << std::setprecision(17) << snapshot.stamp;
    for (int i=0;i<3;++i) constraint_observations_ << ',' << _state.gravity[i];
    for (int i=0;i<3;++i) constraint_observations_ << ',' << voxelmap_manager->normal_counts_[i];
    for (int i=0;i<3;++i) constraint_observations_ << ',' << voxelmap_manager->signed_residuals_[i];
    const sa_loop::Matrix6 world_info =
        world_tangent * voxelmap_manager->lidar_information_last_ * world_tangent.transpose();
    for (int i=0;i<6;++i) for (int j=0;j<6;++j) constraint_observations_ << ',' << world_info(i,j);
    for (int i=0;i<6;++i) for (int j=0;j<6;++j) constraint_observations_ << ',' << snapshot.covariance(i,j);
    constraint_observations_ << '\n';
  }
  snapshot.visual_quality=quality;snapshot.visual_observations=sa_vio->numValidObs();
  if(livo_trajectory_stream_.is_open()) {
    writeFramePose(livo_trajectory_stream_,snapshot.stamp,snapshot.pose);
    auto quality_state=getTrackingQuality(true);
    livo_quality_stream_<<std::setprecision(12)<<snapshot.stamp<<','<<quality_state.points<<','<<quality_state.matches<<','
      <<quality_state.raw_rms<<','<<quality_state.gated_rms<<','<<voxelmap_manager->degenerate_update_<<','
      <<voxelmap_manager->map_update_blocked_<<','<<quality_state.finite<<','<<elapsed_ms<<','
      <<sa_vio->numValidObs()<<','<<sa_vio->numRejectedObs()<<','<<sa_vio->lastRms()<<','<<quality<<','<<visual.Lambda.norm();
    Eigen::SelfAdjointEigenSolver<sa_loop::Matrix6> es(voxelmap_manager->lidar_information_last_);
    for(int k=0;k<6;++k) livo_quality_stream_<<','<<(es.info()==Eigen::Success?es.eigenvalues()(k):0);
    const auto &f=voxelmap_manager->fused_last_;
    for(int k=0;k<6;++k) livo_quality_stream_<<','<<(int(f.eigenvals.size())>k?f.eigenvals[k]:0);
    for(int k=0;k<6;++k) livo_quality_stream_<<','<<(int(f.gate_weights.size())>k?f.gate_weights[k]:0);
    sa_loop::Matrix6 scale=sa_loop::Matrix6::Identity();scale.topLeftCorner<3,3>()/=2.0;
    Eigen::SelfAdjointEigenSolver<sa_loop::Matrix6> scaled(scale*voxelmap_manager->lidar_information_last_*scale);
    for(int k=0;k<6;++k) livo_quality_stream_<<','<<(scaled.info()==Eigen::Success?scaled.eigenvalues()(k):0);
    livo_quality_stream_<<'\n';
  }
  if(loop_backend_) {
    if(snapshot.admitted) snapshot.scan_ids=contributing_scans_;
    sa_loop::Cloud::Ptr cloud(new sa_loop::Cloud);
    if(snapshot.admitted) cloud->reserve(feats_undistort->size());
    // Descriptor density is independent of the front-end's coarser matching grid.
    if(snapshot.admitted) for(const auto &p:*feats_undistort) {
      Eigen::Vector3d v=extR*p.getVector3fMap().cast<double>()+extT;
      if(!v.allFinite()) continue;
      pcl::PointXYZI point;point.x=v.x();point.y=v.y();point.z=v.z();point.intensity=p.intensity;cloud->push_back(point);
    }
    snapshot.cloud=cloud;loop_backend_->submit(snapshot);
  }
}
