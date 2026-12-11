// SPDX-License-Identifier: GPL-2.0-only
#include "localization.h"
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace sa_localization {
const char* stateName(State state) {
  static const char* names[] = {"WAIT_MAP", "WAIT_SENSOR", "WAIT_STATIONARY", "RELOCALIZING", "VERIFYING",
    "RECOVERING", "TRACKING", "DEGRADED", "LOST", "FAILED", "COLLECTING"};
  return names[static_cast<unsigned>(state)];
}
void TrackingQualityMonitor::reset() {
  last_=bad_since_=empty_since_=low_since_=good_since_=-1;
  lidar_slices_.clear();
  good_frames_=0;
  reason_.clear();
}
State TrackingQualityMonitor::update(const Quality& q, State current) {
  if (!q.finite || !std::isfinite(q.position_variance) || !std::isfinite(q.rotation_variance) ||
      !std::isfinite(q.stamp) || (last_>=0 && q.stamp<last_)) {
    reset(); reason_="non-finite state or timestamp rollback"; return State::LOST;
  }
  const bool visual_low = q.visual_available && q.visual_q < config_.visual_q_min;
  const bool residual_bad = !std::isfinite(q.raw_rms) || q.raw_rms > config_.bad_rms;
  const bool uncertain = q.position_variance > config_.max_position_variance || q.rotation_variance > config_.max_rotation_variance;
  const bool critical_bad = !q.solved || uncertain || residual_bad;
  // Each matched plane contributes one scalar constraint to a six-DOF pose.
  const bool current_support = q.matches>=std::min(6,config_.tracking_min_matches) &&
    q.matches<=q.points && q.ratio()>=config_.tracking_min_ratio;
  // LIO and VIO can report different results at the same sensor time. A new
  // failure must revoke validity, but duplicate samples cannot advance recovery.
  if (q.stamp == last_) {
    const bool rejected_slice = config_.tracking_support_seconds>0 && q.lidar_interval_start>=0 && !current_support;
    if (!critical_bad && !rejected_slice) return current;
    lidar_slices_.clear();
    if (bad_since_<0) bad_since_=q.stamp;
    good_since_=-1; good_frames_=0;
    if (current==State::RECOVERING || current==State::LOST ||
        q.stamp-bad_since_+1e-9>=config_.bad_seconds) {
      reason_="tracking failed at repeated timestamp"; return State::LOST;
    }
    reason_="critical tracking quality at repeated timestamp"; return State::DEGRADED;
  }
  // A 40 Hz camera can expose four disjoint sectors of one 10 Hz scan.
  // Accumulate only observed, solved sectors. A new poor ratio, failed solve
  // or missing sector breaks continuity instead of borrowing older evidence.
  int64_t matches=q.matches, points=q.points;
  const double oldest = q.stamp-config_.tracking_support_seconds;
  if (config_.tracking_support_seconds>0 && !critical_bad && current_support &&
      q.lidar_interval_start>=0 && q.lidar_interval_start<q.stamp && q.lidar_interval_start>=oldest-1e-9) {
    if (std::abs(q.lidar_interval_start-last_)>1e-9) lidar_slices_.clear();
    while (!lidar_slices_.empty() && lidar_slices_.front().begin<oldest-1e-9) lidar_slices_.pop_front();
    for (const auto& sector : lidar_slices_) {
      matches+=sector.matches;
      points+=sector.points;
    }
    lidar_slices_.push_back({q.lidar_interval_start,q.matches,q.points});
  } else {
    lidar_slices_.clear();
  }
  const double support_ratio = points>0 ? double(matches)/points : 0.;
  const bool low = matches<config_.tracking_min_matches || support_ratio<config_.tracking_min_ratio;
  last_=q.stamp;
  const int signals = int(low) + int(residual_bad) + int(visual_low) + int(!q.solved || uncertain);
  const bool empty = q.matches==0 && (!q.visual_available || q.visual_observations==0 || visual_low);
  auto timer = [&](bool active,double& since) { if (!active) since=-1; else if(since<0) since=q.stamp; };
  timer(critical_bad || signals>=2,bad_since_); timer(empty,empty_since_); timer(low,low_since_);
  const bool good = !critical_bad && matches>=config_.good_min_matches &&
    support_ratio>=config_.good_min_ratio && std::isfinite(q.raw_rms) && q.raw_rms<=config_.rmse_max;
  timer(good,good_since_);
  good_frames_ = good ? good_frames_+1 : 0;
  auto elapsed = [&](double since,double duration) { return since>=0 && q.stamp-since+1e-9>=duration; };
  if (elapsed(bad_since_,config_.bad_seconds) || elapsed(empty_since_,config_.no_observation_seconds) || elapsed(low_since_,config_.low_lidar_seconds)) {
    reason_="persistent loss of map tracking"; return State::LOST;
  }
  if (current==State::RECOVERING) {
    if (!good) { reason_="recovery observation failed"; return State::LOST; }
    if (good_frames_>=config_.recovering_frames && elapsed(good_since_,config_.recovering_seconds)) {
      reason_="tracking recovered"; return State::TRACKING;
    }
    return State::RECOVERING;
  }
  if (critical_bad || signals>=2 || low) { reason_="suspect map tracking"; return State::DEGRADED; }
  if (current==State::DEGRADED && !elapsed(good_since_,config_.good_seconds)) return current;
  reason_="tracking";
  return State::TRACKING;
}

RelocalizationManager::RelocalizationManager(const Config& config, std::shared_ptr<const PriorMapManager> map,
    const Eigen::Matrix3d& rotation, MatchFunction match_function)
    : config_(config),map_(std::move(map)),R_imu_lidar_(rotation),matcher_(config),
      match_function_(std::move(match_function)),monitor_(config) {
  config_.validate();
  retry_after_=std::chrono::steady_clock::now();
}
RelocalizationManager::~RelocalizationManager() {
  if(cancel_) cancel_->store(true);
  if(future_.valid()) future_.wait();
}
bool RelocalizationManager::processesTracking() const {
  return state_==State::TRACKING || state_==State::DEGRADED || state_==State::RECOVERING;
}
void RelocalizationManager::clearQuery() {
  anchor_.reset(); collected_.reset(); anchor_stamp_=-1; collected_frames_=verified_frames_=0; imu_window_.clear();
  previous_scan_.reset();
  motion_stamp_=-1; local_pose_.setIdentity(); keyframe_pose_.setIdentity();
  local_velocity_.setZero(); local_acc_sum_.setZero(); motion_acc_duration_=0;
}
void RelocalizationManager::invalidate() {
  ++generation_;
  if(cancel_) cancel_->store(true);
  clearQuery();
}
void RelocalizationManager::request(const std::string& reason) {
  invalidate(); monitor_.reset(); attempts_=0;
  state_=collectingState(); reason_=reason; retry_after_=std::chrono::steady_clock::now();
}
void RelocalizationManager::clockReset() {
  request("timestamp rollback: discarded old task and history"); last_stamp_=-1;
  processed_stamp_=-1;++sensor_epoch_;
}
void RelocalizationManager::sensorWait(const std::string& reason) {
  if(state_==State::WAIT_SENSOR || state_==State::FAILED) return;
  invalidate(); monitor_.reset(); state_=State::WAIT_SENSOR; reason_=reason;
}
void RelocalizationManager::rejectPacket(double stamp,const std::string& reason) {
  if(!std::isfinite(stamp) || stamp<0) return;
  if(stamp<last_stamp_) clockReset();
  last_stamp_=processed_stamp_=stamp;
  sensorWait(reason);
}
void RelocalizationManager::failed(const std::string& reason) {
  invalidate(); reason_=reason;
  state_=attempts_>=config_.max_attempts ? State::FAILED : collectingState();
  retry_after_=std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(config_.retry_delay));
}
void RelocalizationManager::poll() {
  if(!future_.valid()) return;
  if(future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
    MatchResult result;
    try { result=future_.get(); } catch(const std::exception& e) { result.reason=std::string("matcher exception: ")+e.what(); }
    if(launched_generation_!=generation_ || state_!=State::RELOCALIZING) return;
    if(std::chrono::duration<double>(std::chrono::steady_clock::now()-launched_at_).count()>config_.match_timeout) { failed("matching task expired"); return; }
    if(!result.success) { failed(result.reason); return; }
    candidate_=result; state_=State::VERIFYING; reason_="waiting for independent scans"; verified_frames_=0; verify_stamp_=launch_stamp_;
  } else if(state_==State::RELOCALIZING && std::chrono::duration<double>(std::chrono::steady_clock::now()-launched_at_).count()>config_.match_timeout) {
    failed("matching task timed out; waiting for worker to finish");
  }
}
bool RelocalizationManager::stationary(const Packet& packet,Eigen::Isometry3d& transform) {
  for(const auto& imu:packet.imu) {
    if(!imu.acceleration.allFinite() || !imu.gyro.allFinite()) return false;
    if(imu_window_.empty() || imu.stamp>imu_window_.back().stamp) imu_window_.push_back(imu);
  }
  while(!imu_window_.empty() && imu_window_.front().stamp<packet.stamp-config_.stationary_seconds) imu_window_.pop_front();
  if(imu_window_.size()<3) return false;
  mean_acc_.setZero(); mean_gyro_.setZero();
  for(const auto& imu:imu_window_) { mean_acc_+=imu.acceleration; mean_gyro_+=imu.gyro; }
  mean_acc_/=imu_window_.size(); mean_gyro_/=imu_window_.size();
  double avar=0,gvar=0;
  for(const auto& imu:imu_window_) { avar+=(imu.acceleration-mean_acc_).squaredNorm(); gvar+=(imu.gyro-mean_gyro_).squaredNorm(); }
  if(mean_acc_.norm()<1e-3 || mean_gyro_.norm()>config_.gyro_max ||
      std::sqrt(avar/imu_window_.size())>config_.acc_std_max || std::sqrt(gvar/imu_window_.size())>config_.gyro_std_max) return false;
  if(!anchor_) {
    anchor_.reset(new Cloud(filteredCloud(packet.cloud,config_.fine_resolution,config_.query_radius)));
    if(anchor_->size()<size_t(config_.min_query_points)) { anchor_.reset(); return false; }
    collected_.reset(new Cloud(*anchor_)); anchor_stamp_=packet.stamp; collected_frames_=1;
    transform.setIdentity(); return true;
  }
  return matcher_.stationaryTransform(packet.cloud,*anchor_,transform);
}

bool RelocalizationManager::trackMotion(Packet& packet,Eigen::Isometry3d& relative) {
  motion_failure_="invalid IMU or scan timing";
  if (packet.imu.empty()) return false;
  Eigen::Vector3d acc=Eigen::Vector3d::Zero(), gyro=Eigen::Vector3d::Zero();
  for (const auto& sample : packet.imu) {
    if (!sample.acceleration.allFinite() || !sample.gyro.allFinite()) return false;
    acc+=sample.acceleration; gyro+=sample.gyro;
  }
  acc/=packet.imu.size(); mean_gyro_=gyro/packet.imu.size();
  const Eigen::Vector3d omega=R_imu_lidar_.transpose()*mean_gyro_;
  const double speed=omega.norm();
  const Eigen::Vector3d axis=speed>1.e-9 ? omega.normalized() : Eigen::Vector3d::UnitX();
  const Eigen::Vector3d body_velocity=local_pose_.linear().transpose()*local_velocity_;
  if (!packet.point_time_from_end.empty()) {
    if (packet.point_time_from_end.size()!=packet.cloud.size()) return false;
    for (size_t i=0;i<packet.cloud.size();++i) {
      const double dt=packet.point_time_from_end[i];
      if (!std::isfinite(dt) || dt>1.e-6 || dt < -config_.sensor_timeout) return false;
      auto p=packet.cloud[i].getVector3fMap();
      p=(Eigen::AngleAxisd(speed*dt,axis)*p.cast<double>()+dt*body_velocity).cast<float>();
    }
  }
  packet.cloud=filteredCloud(packet.cloud,config_.fine_resolution,config_.query_radius);
  // Register each scan to a nearby keyframe in an arbitrary local coordinate system.
  // Neither the map, a global pose nor the search worker's candidate enters this odometry.
  Cloud coarse=filteredCloud(packet.cloud,2.*config_.fine_resolution);
  if (coarse.size()<size_t(config_.min_query_points)) { motion_failure_="too few local scan points";return false; }
  if (!anchor_) {
    previous_scan_=anchor_=coarse.makeShared(); collected_=packet.cloud.makeShared();
    anchor_stamp_=motion_stamp_=packet.stamp; collected_frames_=1;
    mean_acc_=acc;
    relative.setIdentity();
    return acc.norm()>1.e-3;
  }
  const double dt=packet.stamp-motion_stamp_;
  if (dt<=0 || dt>config_.sensor_timeout) return false;
  Eigen::Isometry3d predicted=local_pose_;
  predicted.linear()=local_pose_.linear()*Eigen::AngleAxisd(speed*dt,axis).toRotationMatrix();
  predicted.translation()+=local_velocity_*dt;
  auto fit=matcher_.refine(coarse,*anchor_,keyframe_pose_.inverse()*predicted);
  bool renew_keyframe=false;
  if (fit.success) {
    relative=keyframe_pose_*fit.T_map_lidar;
    renew_keyframe=fit.T_map_lidar.translation().norm()>1. ||
                   Eigen::AngleAxisd(fit.T_map_lidar.linear()).angle()>10.*kPi/180.;
  } else {
    motion_failure_=fit.reason;
    if (previous_scan_==anchor_) return false;
    // A viewpoint change can reduce overlap with the keyframe while adjacent scans still agree.
    fit=matcher_.refine(coarse,*previous_scan_,local_pose_.inverse()*predicted);
    if (!fit.success) { motion_failure_+=" / adjacent scan: "+fit.reason; return false; }
    relative=local_pose_*fit.T_map_lidar;
    renew_keyframe=true;
  }
  // GICP accepts a pose with finite numerical rotation error. Future predictions use
  // Isometry::inverse() (transpose), so keep every committed local rotation on SO(3).
  relative.linear()=Eigen::Quaterniond(relative.linear()).normalized().toRotationMatrix();
  local_velocity_=(relative.translation()-local_pose_.translation())/dt;
  local_pose_=relative;
  motion_stamp_=packet.stamp;
  previous_scan_=coarse.makeShared();
  if (renew_keyframe) {
    anchor_=previous_scan_;
    keyframe_pose_=relative;
  }
  // Average specific force in one frame, not across changing body orientations.
  // After launch keep the anchor gravity fixed so later motion cannot tilt the query.
  if (state_==State::COLLECTING) {
    local_acc_sum_+=dt*(relative.linear()*R_imu_lidar_.transpose()*acc);
    motion_acc_duration_+=dt;
  }
  if (motion_acc_duration_<=0 || local_acc_sum_.norm()<1.e-3) return false;
  mean_acc_=R_imu_lidar_*relative.linear().transpose()*(local_acc_sum_/motion_acc_duration_);
  return true;
}

const char* verificationCorrection(const Config& config,const Eigen::Isometry3d& prediction,
    const Eigen::Isometry3d& relative,const Eigen::Isometry3d& fit,const Eigen::Isometry3d* previous,
    Eigen::Isometry3d& anchor) {
  const double angle=config.verify_rotation_deg*kPi/180.;
  const Eigen::Isometry3d correction=prediction.inverse()*fit;
  if(correction.translation().norm()>config.verify_translation)
    return "independent scan translation correction exceeds threshold";
  if(Eigen::AngleAxisd(correction.linear()).angle()>angle)
    return "independent scan rotation correction exceeds threshold";
  anchor=fit*relative.inverse();
  if(previous && ((anchor.translation()-previous->translation()).norm()>config.verify_translation ||
                  rotationDistance(anchor.linear(),previous->linear())>angle))
    return "independent scan anchor estimates disagree";
  return nullptr;
}

bool RelocalizationManager::ingest(const Packet& input) {
  poll();
  if(input.stamp<last_stamp_) clockReset();
  if(input.stamp==last_stamp_ || processesTracking()) return false;
  last_stamp_=input.stamp;
  if(std::isfinite(input.stamp) && input.stamp>=0) processed_stamp_=input.stamp;
  if(state_==State::FAILED) return false;
  if(state_==State::WAIT_SENSOR || state_==State::LOST) {
    state_=collectingState();
    reason_=config_.motion_query ? "accumulating a motion-compensated LiDAR query" : "waiting for stationary LiDAR and IMU";
  }
  Packet packet=input;
  Eigen::Isometry3d relative=Eigen::Isometry3d::Identity();
  if (!config_.motion_query) packet.cloud=filteredCloud(input.cloud,config_.fine_resolution,config_.query_radius);
  if(!(config_.motion_query ? trackMotion(packet,relative) : stationary(packet,relative))) {
    const bool matching=state_==State::RELOCALIZING || state_==State::VERIFYING;
    if (config_.motion_query) {
      const auto reason="local scan registration: "+motion_failure_;
      // Keep the last geometrically verified local pose across a short dropout. A skipped
      // scan never enters the query or verifies a candidate. Re-anchor after a longer gap.
      if (motion_stamp_>=0 && packet.stamp-motion_stamp_<config_.sensor_timeout) {
        reason_=reason; return false;
      }
      if (matching) { failed(reason); return false; }
      invalidate(); reason_=reason; return false;
    }
    invalidate();
    // Keep current IMUs for the next packet rather than requiring callback batching to provide a full window.
    for(const auto& imu:packet.imu) imu_window_.push_back(imu);
    if(matching) {
      state_=collectingState();
      reason_="motion invalidated matching task";
    }
    return false;
  }
  if(state_==State::VERIFYING) {
    if(packet.stamp<=verify_stamp_) return false;
    const Eigen::Isometry3d prediction=candidate_.T_map_lidar*relative;
    auto result=matcher_.refine(*matcher_.prepare(packet.cloud,*map_),prediction);
    const Eigen::Vector3d gravity_lidar=R_imu_lidar_.transpose()*(-mean_acc_.normalized());
    const double cosine=std::max(-1.,std::min(1.,(result.T_map_lidar.linear()*gravity_lidar).dot(map_->metadata().gravity.normalized())));
    if(!result.success || std::acos(cosine)>config_.gravity_max_deg*kPi/180.) {
      failed("independent scan verification failed: "+result.reason);return false;
    }
    Eigen::Isometry3d anchor_estimate;
    const char* rejection=verificationCorrection(config_,prediction,relative,result.T_map_lidar,
                                                 verified_frames_?&previous_anchor_:nullptr,anchor_estimate);
    if(rejection) {failed(rejection);return false;}
    previous_anchor_=anchor_estimate; verify_stamp_=packet.stamp;
    if(++verified_frames_<2) return false;
    recovery_={result,packet.stamp,mean_acc_,mean_gyro_};
    if (config_.motion_query) {
      recovery_.moving=true;
      recovery_.velocity_lidar=relative.linear().transpose()*local_velocity_;
      recovery_.angular_velocity_lidar=R_imu_lidar_.transpose()*mean_gyro_;
    }
    return true;
  }
  if(state_!=collectingState()) return false;
  if (attempts_>=config_.max_attempts) {
    state_=State::FAILED; reason_="global matching attempt limit reached"; return false;
  }
  if(collected_frames_<config_.stationary_frames || packet.stamp-anchor_stamp_<config_.stationary_seconds) {
    if(packet.stamp>anchor_stamp_) {
      Cloud transformed;
      pcl::transformPointCloud(packet.cloud,transformed,relative.matrix().cast<float>());
      *collected_+=transformed;
      *collected_=filteredCloud(*collected_,config_.fine_resolution);
      ++collected_frames_;
    }
    return false;
  }
  if(future_.valid() || std::chrono::steady_clock::now()<retry_after_) return false;
  ++attempts_; ++generation_; launched_generation_=generation_; launch_stamp_=packet.stamp;
  cancel_=std::make_shared<std::atomic<bool>>(false); launched_at_=std::chrono::steady_clock::now();
  auto source=std::make_shared<const Cloud>(*collected_); auto map=map_; auto token=cancel_; auto config=config_;
  auto function=match_function_; const Eigen::Vector3d gravity=relative.linear()*R_imu_lidar_.transpose()*(-mean_acc_.normalized());
  if (!config_.query_record_dir.empty()) {
    const auto folder=std::filesystem::path(config_.query_record_dir)/"queries";
    std::filesystem::create_directories(folder);
    const auto stem=folder/std::to_string(generation_);
    if (pcl::io::savePCDFileBinary(stem.string()+".pcd",*source)<0)
      throw std::runtime_error("cannot record localization query "+stem.string());
    std::ofstream metadata(stem.string()+".yaml");
    metadata<<std::setprecision(17)<<"anchor_stamp: "<<anchor_stamp_<<"\nlaunch_stamp: "<<launch_stamp_
            <<"\ngravity: ["<<gravity.x()<<", "<<gravity.y()<<", "<<gravity.z()<<"]\n";
    if (!metadata) throw std::runtime_error("cannot record localization query metadata");
  }
  const Eigen::Vector3d hint=hint_; const bool have_hint=have_hint_;
  future_=std::async(std::launch::async,[source,map,token,config,function,gravity,hint,have_hint]() {
    if(function) return function(*source,gravity,*token);
    return KissRelocalizer(config).match(*source,*map,gravity,*token,have_hint ? &hint : nullptr);
  });
  state_=State::RELOCALIZING; reason_="searching complete prior map";
  return false;
}
void RelocalizationManager::committed(double stamp) {
  state_=State::RECOVERING; reason_="observing recovered LiDAR tracking"; monitor_.reset(); clearQuery();
  quality_=Quality();quality_.stamp=stamp;
}
void RelocalizationManager::updateQuality(const Quality& q) {
  quality_=q;
  if(std::isfinite(q.stamp) && q.stamp>=0) processed_stamp_=q.stamp;
  if(!processesTracking()) return;
  const auto next=monitor_.update(q,state_);
  state_=next; reason_=monitor_.reason();
  if(next==State::LOST) {
    invalidate();
    retry_after_=std::chrono::steady_clock::now();
    if(attempts_>=config_.max_attempts) state_=State::FAILED;
  }
  // Only a trusted map pose closes the current localization episode.
  if(next==State::TRACKING) attempts_=0;
}
} // namespace sa_localization
