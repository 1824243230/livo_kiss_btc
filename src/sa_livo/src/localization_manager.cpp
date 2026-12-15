// SPDX-License-Identifier: GPL-2.0-only
#include "localization.h"
#include "map_evidence.h"
#include "ncd_search_trace.h"
#include <sstream>
#include <Eigen/Eigenvalues>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>

namespace sa_localization {
const char* stateName(State state) {
  static const char* names[] = {"WAIT_MAP", "WAIT_SENSOR", "WAIT_STATIONARY", "RELOCALIZING", "VERIFYING",
    "RECOVERING", "TRACKING", "DEGRADED", "LOST", "FAILED", "COLLECTING"};
  return names[static_cast<unsigned>(state)];
}
void TrackingQualityMonitor::reset() {
  first_good_scan_ns_=last_scan_id_=0;
  last_scan_=pending_since_=-1.;
  last_=bad_since_=empty_since_=low_since_=good_since_=-1;
  lidar_slices_.clear();
  good_frames_=0;
  reason_.clear();
}
State TrackingQualityMonitor::fullScan(const Quality& q,State state,bool critical) {
  auto clearGood=[&] { first_good_scan_ns_=0; good_since_=-1; good_frames_=0; };
  const double t=q.stamp;
  if(pending_since_<0.) pending_since_=t;
  const double age=t-(last_scan_<0.?pending_since_:last_scan_);
  const bool expired=age>config_.full_scan_max_age+1e-7;
  if(expired) {
    clearGood();
    if(age>config_.full_scan_max_age+config_.no_observation_seconds) {
      reason_="full scan expired"; return State::LOST;
    }
    if(state==State::TRACKING) state=State::DEGRADED;
  }
  if(critical) {
    clearGood();
    for(const auto& s:q.scans) last_scan_id_=std::max(last_scan_id_,s.id);
    if(bad_since_<0) bad_since_=t;
    reason_="tracking failure before scan completion";
    last_=t;
    return state==State::RECOVERING || t-bad_since_+1e-7>=config_.bad_seconds ?
           State::LOST : State::DEGRADED;
  }
  if(last_==t) return state;
  last_=t;
  reason_=expired?"no fresh complete scan":"waiting for complete scan";
  for(const auto& scan:q.scans) {
    const double start=double(scan.id)*1.e-9;
    if(scan.id<=last_scan_id_ || start>t+1e-6 || t-start>config_.full_scan_max_age) continue;
    last_scan_id_=scan.id;
    last_scan_=t;
    const double ratio=scan.points>0?double(scan.matches)/scan.points:0.;
    const bool bad=scan.matches<0 || scan.matches>scan.points ||
                   !std::isfinite(scan.rms) || scan.rms>config_.bad_rms;
    const bool low=scan.matches<config_.tracking_min_matches || ratio<config_.tracking_min_ratio;
    const bool good=!bad && !low && scan.matches>=config_.good_min_matches &&
       ratio>=config_.good_min_ratio && scan.rms<=config_.rmse_max;
    auto timer=[&](double& since,bool active) {
      if(!active) since=-1.;
      else if(since<0.) since=start;
    };
    timer(bad_since_,bad || (low && q.visual_available && q.visual_q<config_.visual_q_min));
    timer(low_since_,low);
    timer(empty_since_,scan.matches==0);
    // Keep integer sensor time through the recovery threshold, even at
    // Unix epochs where double seconds lose sub-microsecond precision.
    if(!good) first_good_scan_ns_=0;
    else if(!first_good_scan_ns_) first_good_scan_ns_=scan.id;
    auto stable=[&](double seconds) {
      return first_good_scan_ns_ && scan.id-first_good_scan_ns_>=uint64_t(std::llround(seconds*1e9));
    };
    good_frames_=good?good_frames_+1:0;
    // Use distinct original scan times for both recovery timers.
    auto elapsed=[&](double since,double seconds){return since>=0. && start-since+1e-6>=seconds;};
    if(elapsed(bad_since_,config_.bad_seconds) || elapsed(empty_since_,config_.no_observation_seconds)
       || elapsed(low_since_,config_.low_lidar_seconds) || (state==State::RECOVERING && !good)) {
      reason_="complete scan support lost"; return State::LOST;
    }
    if(state==State::RECOVERING) {
      if(good_frames_>=config_.recovering_frames && stable(config_.recovering_seconds))
        state=State::TRACKING;
    } else if(bad || low) state=State::DEGRADED;
    else if(state==State::DEGRADED && stable(config_.good_seconds)) state=State::TRACKING;
    reason_=state==State::TRACKING?"full scan tracking":"checking full scan support";
  }
  return state;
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
  if(config_.full_scan_quality_en) {
    const bool invalid_innovation=!std::isfinite(q.correction_translation) || !std::isfinite(q.correction_rotation) ||
       q.correction_translation>config_.verify_translation || q.correction_rotation>config_.verify_rotation_deg*kPi/180.;
    return fullScan(q,current,critical_bad || q.degenerate || invalid_innovation);
  }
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

namespace {
std::string quote(std::string text) {
  for(auto& c:text)if(static_cast<unsigned char>(c)<32)c=' ';
  std::ostringstream stream;
  stream<<std::quoted(text);
  return stream.str();
}

void writePose(std::ostream& out,const Eigen::Isometry3d& pose) {
  if(!validTransform(pose)) {out<<"null";return;}
  const Eigen::Quaterniond q(pose.linear());
  const auto t=pose.translation();
  out<<'['<<t.x()<<','<<t.y()<<','<<t.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<']';
}

template<typename Items,typename Function>
void array(std::ostream& out,const Items& items,Function write) {
  out<<'[';
  bool first=true;
  for(const auto& item:items) {
    if(!first)out<<',';
    first=false;
    write(item);
  }
  out<<']';
}

void writeSearch(std::ostream& out,const SearchTrace& trace,const MatchResult& result) {
  out<<",\"complete\":"<<(trace.complete || result.search_complete)
     <<",\"gravity\":"<<quote(result.gravity_status)<<",\"candidates\":";
  if(result.success) {out<<'[';writePose(out,result.T_map_lidar);out<<']';}
  else array(out,trace.candidates.empty()?result.candidates:trace.candidates,[&](const auto& m){writePose(out,m.T_map_lidar);});
  out<<",\"proposals\":";
  array(out,trace.proposals,[&](const auto& p){
    out<<"{\"job\":"<<p.job<<",\"level\":"<<p.level<<",\"pairs\":"<<p.pairs<<",\"opposite\":"<<p.opposite<<",\"seed\":";
    writePose(out,p.seed);out<<",\"pose\":";writePose(out,p.fit.T_map_lidar);
    out<<",\"accepted\":"<<p.fit.success<<",\"reason\":"<<quote(p.fit.reason)
       <<",\"inliers\":"<<p.fit.inliers<<",\"overlap\":"<<p.fit.overlap<<'}';
  });
  out<<",\"jobs\":";
  array(out,trace.work,[&](const auto& w){
    out<<"{\"tile\":"<<w.tile<<",\"depth\":"<<w.depth<<",\"residual\":"<<quote(w.residual)
       <<",\"points\":"<<w.points<<",\"parent\":"<<w.parent<<",\"btc_score\":"<<w.btc_score<<",\"levels\":";
    array(out,w.levels,[&](const auto& l){out<<quote(l);});
    out<<'}';
  });
  out<<",\"stages\":";
  array(out,trace.stages,[&](const auto& s){
    out<<"{\"job\":"<<s.job<<",\"level\":"<<s.level<<",\"name\":"<<quote(s.name)<<",\"elapsed\":"<<s.elapsed<<'}';
  });
}
}

void RelocalizationManager::logEvent(const char* event,const std::string& reason,double stamp,uint64_t scan_id,
                                     const Verification* task,const MatchResult* result) const {
  if(config_.query_record_dir.empty())return;
  const auto stats=verificationStats();
  std::ofstream out(std::filesystem::path(config_.query_record_dir)/"verification.jsonl",std::ios::app);
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::setprecision(17)<<std::boolalpha<<"{\"event\":"<<quote(event)<<",\"attempt\":"<<launched_generation_
     <<",\"session\":"<<query_session_<<",\"epoch\":"<<sensor_epoch_<<",\"scan_id\":"<<scan_id
     <<",\"stamp\":"<<stamp<<",\"boundary\":"<<processed_stamp_<<",\"anchor_stamp\":"<<anchor_stamp_
     <<",\"reason\":"<<quote(reason)<<",\"running\":"<<stats.running<<",\"pending\":"<<stats.pending
     <<",\"replaced\":"<<stats.replaced<<",\"skipped\":"<<stats.skipped
     <<",\"propagation_version\":"<<propagation_version_<<",\"candidate_version\":"<<candidate_version_
     <<",\"elapsed\":"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-launched_at_).count();
  if(task)out<<",\"seconds\":"<<task->seconds<<",\"age\":"<<task->age();
  if(result && std::string(event)=="search" && trace_)writeSearch(out,*trace_,*result);
  else if(result) {out<<",\"pose\":";writePose(out,result->T_map_lidar);}
  if(task && (task->final || !task->fit.reason.empty())) {
    const auto& fit=task->fit;
    out<<",\"fit_reason\":"<<quote(fit.reason)<<",\"fit_inliers\":"<<fit.inliers
       <<",\"fit_overlap\":"<<fit.overlap<<",\"fit_rmse\":";
    if(std::isfinite(fit.rmse))out<<fit.rmse;
    else out<<"null";
    out<<",\"fit_motion\":";writePose(out,task->motion.pose);
    out<<",\"fit_pose\":";writePose(out,fit.T_map_lidar);
  }
  if(task && !task->final) {
    const auto& c=task->comparison;
    out<<",\"nominee\":"<<c.winner
       <<",\"winner\":"<<(config_.async_verify_en && config_.direction_check_en && !task->fit.success?-1:c.winner)
       <<",\"winner_without_far\":"<<c.winner_without_far
       <<",\"visual_sources\":["<<c.visual_sources[0]<<','<<c.visual_sources[1]<<"],\"relative\":";
    writePose(out,task->motion.pose);
    out<<",\"sources\":";
    array(out,task->packet.independent,[&](const auto& p){out<<'['<<p.index<<','<<p.stamp<<']';});
    out<<",\"hypotheses\":";
    size_t i=0;
    auto bands=[&](const auto& heading){
      array(out,heading.bands,[&](const auto& b) {
        out<<"{\"support\":"<<b.support<<",\"conflict\":"<<b.conflict<<",\"unknown\":"<<b.unknown
           <<",\"point_support\":"<<b.point_support<<",\"point_conflict\":"<<b.point_conflict
           <<",\"point_unknown\":"<<b.point_unknown<<",\"squared_residual\":"<<b.squared_residual
           <<",\"normalized_residual\":"<<b.normalized_residual<<'}';
      });
    };
    array(out,task->candidates,[&](const auto& m) {
      const DirectionalEvidence none;
      const auto& r=i<c.evidence.size()?c.evidence[i]:none;
      ++i;
      out<<"{\"pose\":";writePose(out,m.T_map_lidar);
      out<<",\"support\":"<<r.predicted.support()<<",\"conflict\":"<<r.predicted.conflict()
         <<",\"unknown\":"<<r.predicted.bands[0].unknown+r.predicted.bands[1].unknown
         <<",\"opposite_support\":"<<r.opposite.support()<<",\"opposite_conflict\":"<<r.opposite.conflict()
         <<",\"visual\":"<<quote(r.visual==VisualVote::Support?"support":r.visual==VisualVote::Conflict?"conflict":"unknown")
         <<",\"strong_scans\":"<<r.strong_scans<<",\"excluded_places\":"<<r.excluded_places
         <<",\"reverse_excluded\":"<<(r.reverse_excluded?"true":"false")
         <<",\"views\":"<<r.views<<",\"scans\":"<<r.scans<<",\"first_scan\":"<<r.first_scan
         <<",\"sectors\":"<<r.predicted.sectors<<",\"depth_span\":"<<r.predicted.depth_span<<",\"bands\":";
      bands(r.predicted);out<<",\"opposite_bands\":";bands(r.opposite);out<<'}';
    });
  }
  out<<"}\n";
  out.close();
}

RelocalizationManager::RelocalizationManager(const Config& config, std::shared_ptr<const PriorMapManager> map,
    const Eigen::Matrix3d& rotation, MatchFunction match_function)
    : config_(config),map_(std::move(map)),R_imu_lidar_(rotation),matcher_(config),
      match_function_(std::move(match_function)),monitor_(config) {
  config_.validate();
}
RelocalizationManager::~RelocalizationManager() {
  try {invalidate("manager shutdown");} catch(...) {if(cancel_)cancel_->store(true);}
  if(future_.valid()) future_.wait();
  if(verification_.valid())verification_.wait();
}
bool RelocalizationManager::processesTracking() const {
  return state_==State::TRACKING || state_==State::DEGRADED || state_==State::RECOVERING;
}
void RelocalizationManager::clearQuery() {
  ++query_session_;
  images_.clear(); image_boundary_=-1; image_pose_.setIdentity();
  selected_=false;comparison_={};
  corridor_=Corridor::Unchecked;
  alternatives_.clear();pending_.reset();confirmed_.reset();recovery_delivered_=false;
  last_scan_id_=candidate_version_=0;trace_.reset();
  gravity_window_.clear();
  first_sweep_.reset();
  motion_=LocalMotion();previous_interval_=0.;previous_velocity_.setZero();
  anchor_.reset(); collected_.reset(); anchor_stamp_=-1; collected_frames_=verified_frames_=0; imu_window_.clear();
  previous_scan_.reset();
  motion_stamp_=-1; local_pose_.setIdentity();
  local_velocity_.setZero(); local_acc_sum_.setZero(); motion_acc_duration_=0;
}
void RelocalizationManager::invalidate(const std::string& reason) {
  ++generation_;
  if(cancel_)cancel_->store(true);
  if(config_.async_verify_en || config_.direction_check_en)recovery_={};
  if(state_==State::RELOCALIZING || state_==State::VERIFYING)
    logEvent("cancel",reason,processed_stamp_,last_scan_id_);
  clearQuery();
}
void RelocalizationManager::request(const std::string& reason) {
  invalidate(reason); monitor_.reset(); attempts_=0;
  state_=collectingState(); reason_=reason; retry_after_=-1.;
}
void RelocalizationManager::clockReset() {
  request("timestamp rollback: discarded old task and history"); last_stamp_=-1;
  processed_stamp_=-1;++sensor_epoch_;
}
void RelocalizationManager::sensorWait(const std::string& reason) {
  if(state_==State::WAIT_SENSOR || state_==State::FAILED) return;
  invalidate(reason); monitor_.reset(); state_=State::WAIT_SENSOR; reason_=reason;
}
void RelocalizationManager::rejectPacket(double stamp,const std::string& reason) {
  if(!std::isfinite(stamp) || stamp<0) return;
  if(stamp<last_stamp_) clockReset();
  last_stamp_=processed_stamp_=stamp;
  sensorWait(reason);
}
double RelocalizationManager::retryClock() const {
  if(config_.retry_by_stamp) return processed_stamp_;
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void RelocalizationManager::failed(const std::string& reason) {
  invalidate(reason); reason_=reason;
  state_=attempts_>=config_.max_attempts ? State::FAILED : collectingState();
  retry_after_=retryClock()+config_.retry_delay;
}
void RelocalizationManager::poll() {
  if((config_.async_verify_en || config_.direction_check_en) &&
     (state_==State::RELOCALIZING || state_==State::VERIFYING) && expired(processed_stamp_))
    failed("verification timeout");
  if(verification_.valid() && verification_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
    try {accept(verification_.get());}
    catch(const std::exception& e) {
      if(state_==State::VERIFYING)failed(std::string("verification exception: ")+e.what());
    }
    if(pending_ && state_==State::VERIFYING) {
      Verification next=std::move(*pending_);
      pending_.reset();
      dispatch(std::move(next));
    }
  }
  if(!future_.valid())return;
  if(future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
    MatchResult result;
    try { result=future_.get(); } catch(const std::exception& e) { result.reason=std::string("matcher exception: ")+e.what(); }
    if(launched_generation_!=generation_ || state_!=State::RELOCALIZING) return;
    logEvent("search",result.reason,processed_stamp_,last_scan_id_,nullptr,&result);
    trace_.reset();
    if(std::chrono::duration<double>(std::chrono::steady_clock::now()-launched_at_).count()>config_.match_timeout) { failed("matching task expired"); return; }
    if(config_.multi_hypothesis_en) {
      if(!result.search_complete) {failed(result.reason.empty()?"incomplete global search":result.reason);return;}
      if(!result.candidates.empty()) {
        alternatives_=std::move(result.candidates);
        if(alternatives_.size()<2 || std::any_of(alternatives_.begin(),alternatives_.end(),[](const MatchResult& r){
          return !r.success || !validTransform(r.T_map_lidar);
        })) {failed("incomplete candidate set");return;}
        comparison_.contradictions.assign(alternatives_.size(),Eigen::Isometry3d::Identity());
        comparison_.contradicted.assign(alternatives_.size(),false);
        state_=State::VERIFYING;reason_="ambiguous global candidates";verified_frames_=0;verify_stamp_=launch_stamp_;
        return;
      }
      if(result.success && !validTransform(result.T_map_lidar)) {failed("invalid global transform");return;}
      if(result.success) alternatives_={result};
      else if(config_.direction_check_en && config_.cross_view_en && config_.query_camera &&
              map_->evidence() && !map_->evidence()->visual_mask.empty() &&
              map_->evidence()->landmarks.size()>=36) {
        // A complete LiDAR search can have no viable seed. Give the verified
        // catalogue one independent retrieval on the next fresh snapshot.
        // No provisional identity pose, and no new deadline or generation.
        state_=State::VERIFYING;
        reason_="empty LiDAR search, checking independent visual evidence";
        selected_=false;
        verified_frames_=0;
        verify_stamp_=launch_stamp_;
        return;
      }
    }
    if(!result.success) { failed(result.reason); return; }
    selected_=!config_.direction_check_en;
    candidate_=result; state_=State::VERIFYING;
    reason_=selected_?"waiting for independent scans":"waiting for independent evidence";
    verified_frames_=0;verify_stamp_=launch_stamp_;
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

// Fit IMU positions minus the double integral of rotated specific force:
// y(t) = p0 + v0*t + gravity*t^2/2. Eliminate the unknown p0 and v0
// before estimating gravity. The LiDAR poses have not used this estimate.
void RelocalizationManager::fitQueryGravity() {
  using Vec=Eigen::Vector3d;
  const size_t n=gravity_window_.size();
  if(n<6)return; // Three fitted coefficients and at least three residual degrees of freedom.
  std::vector<Vec> y(n);
  std::vector<double> t(n),q(n);
  Vec dv=Vec::Zero(),dp=Vec::Zero(),mean=Vec::Zero();
  double centre=0.;
  for(size_t i=0;i<n;++i) {
    const auto& scan=gravity_window_[i];
    if(i) {
      const double dt=scan.stamp-gravity_window_[i-1].stamp;
      if(!(dt>0. && dt<=config_.sensor_timeout))return;
      dp+=dv*dt+scan.delta_p;
      dv+=scan.delta_v;
    }
    t[i]=scan.stamp-gravity_window_.front().stamp;
    centre+=t[i]/n;
    y[i]=scan.imu_position-dp;
    mean+=y[i]/n;
  }
  double tt=0.,tq=0.;
  Vec ty=Vec::Zero();
  for(size_t i=0;i<n;++i) {
    t[i]-=centre;
    q[i]=.5*t[i]*t[i];
    tt+=t[i]*t[i];
    tq+=t[i]*q[i];
    ty+=t[i]*(y[i]-mean);
  }
  if(!(tt>0.))return;
  double qq=0.;
  Vec qy=Vec::Zero();
  for(size_t i=0;i<n;++i) {
    q[i]-=.5*tt/n+t[i]*tq/tt;
    y[i]-=mean+t[i]*ty/tt;
    qq+=q[i]*q[i];
    qy+=q[i]*y[i];
  }
  if(!(qq>0.))return;
  const Vec gravity=qy/qq;
  if(!gravity.allFinite() || std::abs(gravity.norm()-9.81)>=.5)return;

  // Position scatter is estimated over the whole window. Include a voxel
  // quantization floor so a short, nearly exact fit cannot imply reliable tilt.
  double scatter=0.;
  for(size_t i=0;i<n;++i)scatter+=(y[i]-gravity*q[i]).squaredNorm();
  // All echoes in a scan share the same pose error. In the motion
  // observer a single short, overconfident tilt fit would inject a
  // constant horizontal acceleration for the rest of the search.
  const double voxel=config_.fine_resolution*config_.fine_resolution/12.;
  const double floor=config_.direction_check_en ? 3.*(config_.map_sigma*config_.map_sigma+voxel)
                                                : voxel/std::max(1,config_.min_inliers);
  const double variance=std::pow(config_.reset_acc_bias_std,2)+
      std::max(scatter/(n-3),floor)/qq+gravity.squaredNorm()*motion_.rotation_variance;
  if(!std::isfinite(variance))return;
  motion_.gravity_variance=variance;
  motion_.gravity=gravity;
  if(motion_.gravityReliable())
    mean_acc_=-R_imu_lidar_*local_pose_.linear().transpose()*gravity.normalized()*9.81;
}

Cloud RelocalizationManager::TimedSweep::deskewed(const Eigen::Vector3d& velocity,
                                                double resolution,double radius) const {
  Cloud result=points;
  for(size_t i=0;i<result.size();++i)
    result[i].getVector3fMap()+=offsets[i]*velocity.cast<float>();
  return filteredCloud(result,resolution,radius);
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
  Eigen::Isometry3d predicted=local_pose_;
  const bool collecting=config_.multi_hypothesis_en && config_.motion_query && state_==State::COLLECTING;
  const bool inertial=config_.multi_hypothesis_en && config_.direction_check_en && config_.motion_query;
  const bool btc_motion=config_.motion_query && map_ && map_->btcPlaceCount()>0;
  const bool estimate_gravity=collecting || (inertial && !motion_.gravityReliable());
  GravityInterval interval;
  const Eigen::Vector3d lever=R_imu_lidar_.transpose()*packet.imu_to_lidar;
  if(config_.multi_hypothesis_en) {
    if(!integrateScan(packet,predicted,(collecting || inertial) ? &interval : nullptr)) return false;
  } else if (!packet.point_time_from_end.empty()) {
    if (packet.point_time_from_end.size()!=packet.cloud.size()) return false;
    for (size_t i=0;i<packet.cloud.size();++i) {
      const double dt=packet.point_time_from_end[i];
      if (!std::isfinite(dt) || dt>1.e-6 || dt < -config_.sensor_timeout) return false;
      auto p=packet.cloud[i].getVector3fMap();
      p=(Eigen::AngleAxisd(speed*dt,axis)*p.cast<double>()+dt*body_velocity).cast<float>();
    }
  }
  // A wider local map helps constrain motion along a corridor. Keep the global
  // query and independent verification scans inside the configured search radius.
  const double scale=config_.multi_hypothesis_en ? config_.motion_local_scale :
                     (config_.motion_query && config_.gravity_search ? 1.5:1.);
  const bool wider=scale>1.;
  const double radius=scale*config_.query_radius;
  std::optional<TimedSweep> timed;
  if((inertial || btc_motion) && (!anchor_ || first_sweep_) && !packet.point_time_from_end.empty()) {
    timed.emplace();
    for(size_t k=0;k<packet.cloud.size();++k) {
      if(packet.cloud[k].getVector3fMap().squaredNorm()>radius*radius)continue;
      timed->points.push_back(packet.cloud[k]);
      timed->offsets.push_back(packet.point_time_from_end[k]);
    }
  }
  packet.cloud=filteredCloud(packet.cloud,config_.fine_resolution,radius);
  Cloud query;
  if (wider) query=filteredCloud(packet.cloud,config_.fine_resolution,config_.query_radius);
  // Keep the full fine resolution for sparse returns from a spinning LiDAR.
  // The local map and all predictions remain independent of the global search.
  if ((wider ? query : packet.cloud).size()<size_t(config_.min_query_points)) { motion_failure_="too few local scan points";return false; }
  if (!anchor_) {
    first_sweep_=std::move(timed);
    previous_scan_=anchor_=packet.cloud.makeShared();
    if (wider) packet.cloud=std::move(query);
    collected_=packet.cloud.makeShared();
    anchor_stamp_=motion_stamp_=packet.stamp; collected_frames_=1;
    if(collecting)gravity_window_.push_back({packet.stamp,-lever});
    motion_.stamp=motion_stamp_;
    mean_acc_=acc;
    relative.setIdentity();
    return acc.norm()>1.e-3;
  }
  const double dt=packet.stamp-motion_stamp_;
  if (dt<=0 || dt>config_.sensor_timeout) {
    motion_failure_="lost local scan registration continuity";
    return false;
  }
  if(!config_.multi_hypothesis_en) {
    predicted.linear()=local_pose_.linear()*Eigen::AngleAxisd(speed*dt,axis).toRotationMatrix();
    predicted.translation()+=local_velocity_*dt;
  }
  // The BTC query is frozen while KISS is running. Rebuilding a fine GICP
  // tree for an ever growing local map on every intervening sweep can let
  // the live LiDAR queue overflow before the search returns. Use a bounded
  // voxel size for motion prediction only. Keep the original points for the
  // two independent verifications and retry sparse/failed fits at full detail.
  const bool propagating=btc_motion && !config_.multi_hypothesis_en && state_==State::RELOCALIZING;
  MatchResult fit;
  if(propagating && config_.kiss_resolution>config_.fine_resolution) {
    Config motion=config_;
    motion.fine_resolution=std::min(config_.kiss_resolution,2.*config_.fine_resolution);
    const auto target=filteredCloud(*anchor_,motion.fine_resolution);
    fit=KissRelocalizer(motion).refine(packet.cloud,target,predicted);
  }
  if(!fit.success) fit=matcher_.refine(packet.cloud,*anchor_,predicted);
  if(first_sweep_ && timed && fit.success) {
    // Both angular-only sweeps were measured with the same missing
    // translation. Use their relative motion to deskew BOTH, then refit.
    // The time origin remains the end of the very first scan.
    const Eigen::Vector3d velocity=fit.T_map_lidar.translation()/dt;
    auto first=first_sweep_->deskewed(velocity,config_.fine_resolution,radius);
    auto next=timed->deskewed(fit.T_map_lidar.linear().transpose()*velocity,config_.fine_resolution,radius);
    auto corrected=matcher_.refine(next,first,fit.T_map_lidar);
    auto first_query=filteredCloud(first,config_.fine_resolution,config_.query_radius);
    auto next_query=filteredCloud(next,config_.fine_resolution,config_.query_radius);
    if(corrected.success && first_query.size()>=size_t(config_.min_query_points) &&
       next_query.size()>=size_t(config_.min_query_points)) {
      fit=std::move(corrected);
      anchor_=first.makeShared();
      collected_=first_query.makeShared();
      packet.cloud=std::move(next);
      if(wider)query=std::move(next_query);
    }
  }
  first_sweep_.reset();
  if (fit.success) {
    relative=fit.T_map_lidar;
  } else {
    motion_failure_=fit.reason;
    if (previous_scan_==anchor_) return false;
    // A viewpoint change can reduce overlap with the local map while adjacent scans still agree.
    fit=matcher_.refine(packet.cloud,*previous_scan_,local_pose_.inverse()*predicted);
    if (!fit.success) { motion_failure_+=" / adjacent scan: "+fit.reason; return false; }
    relative=local_pose_*fit.T_map_lidar;
  }
  // GICP accepts a pose with finite numerical rotation error. Future predictions use
  // Isometry::inverse() (transpose), so keep every committed local rotation on SO(3).
  relative.linear()=Eigen::Quaterniond(relative.linear()).normalized().toRotationMatrix();
  if(config_.multi_hypothesis_en) {
    if(inertial) {
      // Propagate angular motion at IMU rate. A coherent registration
      // error is not independent noise at each of thousands of points.
      // Use a voxel-scale uncertainty floor at half the query radius.
      const double gyro_var=dt*config_.gyro_std_max*config_.gyro_std_max+dt*dt*motion_.bias_variance;
      const double scan_var=(config_.map_sigma*config_.map_sigma+
          config_.fine_resolution*config_.fine_resolution/12.)/std::pow(.5*config_.query_radius,2);
      const double gain=gyro_var/(gyro_var+scan_var);
      relative.linear()=Eigen::Quaterniond(predicted.linear()).slerp(gain,Eigen::Quaterniond(relative.linear()))
          .normalized().toRotationMatrix();
    }
    const Eigen::Vector3d measured=(relative.translation()-local_pose_.translation())/dt;
    if(inertial && previous_interval_>0.) {
      // Closed-loop alpha-beta observer. Differencing successive noisy
      // velocities a second time fed scan errors straight into the next
      // deskew, even accelerating in the absence of specific force.
      double response=.5*(previous_interval_+dt);
      Eigen::Vector3d error=relative.translation()-predicted.translation();
      const double position_variance=config_.map_sigma*config_.map_sigma+
          config_.fine_resolution*config_.fine_resolution/12.;
      double innovation_variance=position_variance;
      local_velocity_+=interval.lever_delta_v;
      if(motion_.gravityReliable()) {
        // Match the observer time scale to the time required for the
        // inertial position uncertainty to grow by one spatial noise unit.
        // A transient match to a moving surface must not set deskew speed.
        // The frozen gravity covariance already includes the rotation
        // uncertainty accumulated through the last observation in its fit.
        const double since_fit=std::max(0.,motion_.rotation_variance-gravity_window_.back().rotation_variance);
        const double acceleration_variance=motion_.gravity_variance+
            motion_.gravity.squaredNorm()*since_fit;
        response=std::max(response,std::pow(position_variance/acceleration_variance,.25));
        innovation_variance+=.25*std::pow(dt,4)*acceleration_variance;
        local_velocity_+=interval.delta_v+dt*motion_.gravity;
      }
      error/=1.+error.squaredNorm()/((motion_.gravityReliable()?4.:1.)*innovation_variance);
      const double pole=std::exp(-dt/response);
      relative.translation()=predicted.translation()+(1.-pole*pole)*error;
      local_velocity_+=((1.-pole)*(1.-pole)/dt)*error;
    } else {
      local_velocity_=measured;
      if(previous_interval_>0.) {
        const Eigen::Vector3d acceleration=(measured-previous_velocity_)/(.5*(previous_interval_+dt));
        local_velocity_+=.5*dt*acceleration;
      }
    }
    if(estimate_gravity) {
      interval.stamp=packet.stamp;
      interval.imu_position=relative.translation()-relative.linear()*lever;
      gravity_window_.push_back(interval);
      if(gravity_window_.size()>64)gravity_window_.pop_front();
      // An inconclusive launch window must not disable acceleration
      // throughout a long search. Freeze at the first reliable estimate;
      // never feed gravity-assisted poses back into the gravity fit.
      if(!collecting)fitQueryGravity();
    }
    previous_velocity_=measured;
    previous_interval_=dt;
    motion_.velocity=local_velocity_;motion_.pose=relative;motion_.stamp=packet.stamp;
    motion_.velocity_variance=fit.covariance.bottomRightCorner<3,3>().trace()/(dt*dt)+
        dt*dt*(motion_.bias_variance+std::min(1.,motion_.gravity_variance));
  } else if (config_.motion_query && !btc_motion) {
    // Fit the unknown initial speed over a short window. Then use a critically
    // damped alpha-beta filter to limit prediction noise along a sparse corridor.
    constexpr double response_seconds=.35;
    const double age=packet.stamp-anchor_stamp_;
    const double gain=1.-std::exp(-dt/response_seconds);
    const double alpha=age<response_seconds ? 1. : gain*(2.-gain);
    const double beta=age<response_seconds ? dt/age : gain*gain;
    const Eigen::Vector3d innovation=relative.translation()-predicted.translation();
    relative.translation()=predicted.translation()+alpha*innovation;
    local_velocity_+=beta*innovation/dt;
  } else {
    // Keep the measured translation for the deskewed BTC query and for
    // motion after a stationary start. Filtering positions here lags turns
    // and inserts the same biased points into the next local reference.
    local_velocity_=(relative.translation()-local_pose_.translation())/dt;
  }
  local_pose_=relative;
  motion_stamp_=packet.stamp;
  previous_scan_=packet.cloud.makeShared();
  // Retain nearby structure across scans. All points stay in the original query frame.
  Cloud latest;
  pcl::transformPointCloud(packet.cloud,latest,relative.matrix().cast<float>());
  latest.reserve(latest.size()+anchor_->size());
  const double radius2=radius*radius;
  for (const auto& p:*anchor_)
    if ((p.getVector3fMap().cast<double>()-relative.translation()).squaredNorm()<=radius2) latest.push_back(p);
  anchor_.reset(new Cloud(filteredCloud(latest,config_.fine_resolution)));
  if (wider) packet.cloud=std::move(query);
  // Average specific force in one frame, not across changing body orientations.
  if(config_.multi_hypothesis_en) {
    // Only the magnitude is consumed by IMU initialization when tilt is unknown.
    mean_acc_=motion_.gravityReliable() ? Eigen::Vector3d(-R_imu_lidar_*relative.linear().transpose()*motion_.gravity.normalized()*9.81)
                                        : Eigen::Vector3d(0,0,9.81);
    return local_velocity_.allFinite() && std::isfinite(motion_.velocity_variance);
  }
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
  // A small rotation at the live scan can displace the launch point by
  // metres. The far-field evidence was accumulated at the original anchor.
  if(config.multi_hypothesis_en && config.direction_check_en &&
     (anchor.translation()-(prediction*relative.inverse()).translation()).norm()>config.verify_translation)
    return "independent scan disagrees with launch anchor";
  if(previous && ((anchor.translation()-previous->translation()).norm()>config.verify_translation ||
                  rotationDistance(anchor.linear(),previous->linear())>angle))
    return "independent scan anchor estimates disagree";
  return nullptr;
}

bool RelocalizationManager::expired(double stamp) const {
  return stamp>=launch_stamp_+config_.match_timeout ||
      std::chrono::duration<double>(std::chrono::steady_clock::now()-launched_at_).count()>=config_.match_timeout;
}

void RelocalizationManager::verify(Packet&& packet,const Eigen::Isometry3d& relative,bool track_motion) {
  Verification task;
  task.final=selected_;
  task.motion=motion_;
  task.motion.stamp=packet.stamp;
  task.motion.pose=relative;
  task.check_gravity=!config_.multi_hypothesis_en || !track_motion || motion_.gravityReliable();
  task.gravity=R_imu_lidar_.transpose()*(-mean_acc_.normalized());
  task.generation=generation_;task.session=query_session_;task.epoch=sensor_epoch_;
  task.binding=config_.evidence_sha256;
  if(!task.final) task.images=images_;
  const auto stamp=packet.stamp;
  const auto id=packet.scan_id;
  if(task.final && (pending_ || (verification_.valid() && verified_frames_==1))) {
    ++skipped_;
    logEvent("skip","two final scans already reserved",stamp,id);
    return;
  }
  task.packet=std::move(packet);
  if(!verification_.valid()) {
    dispatch(std::move(task));
    return;
  }
  if(pending_) {
    ++replaced_;
    logEvent("replace","newer comparison snapshot",pending_->packet.stamp,pending_->packet.scan_id);
  }
  pending_=std::move(task);
  logEvent("queue",selected_?"retain second final scan":"retain most recent view",stamp,id);
}

void RelocalizationManager::dispatch(Verification&& task) {
  if(config_.async_verify_en && task.age()>config_.sensor_timeout) {
    if(task.final)failed("expired queued final scan");
    else {++skipped_;logEvent("skip","expired queued comparison",task.packet.stamp,task.packet.scan_id);}
    return;
  }
  task.version=candidate_version_;
  if(task.final)task.candidates={candidate_};
  else {task.candidates=alternatives_;task.comparison=comparison_;}
  // Only one job receives the current comparison history. A pending snapshot
  // takes the latest history at dispatch, after its predecessor was consumed.
  auto run=[cfg=config_,map=map_,cancel=cancel_,launch=launch_stamp_](Verification work) {
    const auto start=std::chrono::steady_clock::now();
    if(!cancel->load()) {
      if(!work.final && cfg.direction_check_en) {
        work.comparison.compare(cfg,*map,work.packet,work.motion,work.candidates,work.images,launch,work.session,*cancel);
      } else if(!work.final) {
        work.comparison.compareLegacy(cfg,*map,work.packet,work.motion,work.candidates,work.images,launch,work.session,*cancel);
      }
      // The asynchronous comparison may span many metres. Verify that its
      // nominee is still compatible with the current near scan before
      // dropping rivals. Never carry this fit into either final scan.
      const int index=work.final?0:work.comparison.winner;
      if(!cancel->load() && index>=0 && (work.final || (cfg.async_verify_en && cfg.direction_check_en))) {
        KissRelocalizer matcher(cfg);
        auto prepared=matcher.prepare(work.packet.cloud,*map);
        const auto prediction=work.candidates.at(index).T_map_lidar*work.motion.pose;
        if(!cancel->load())work.fit=matcher.refine(*prepared,prediction,true);
        if(!work.final && work.fit.success) {
          Eigen::Isometry3d anchor;
          if(const auto reason=verificationCorrection(cfg,prediction,work.motion.pose,work.fit.T_map_lidar,nullptr,anchor)) {
            work.fit.reason=reason;
            work.fit.success=false;
          }
        }
      }
    }
    work.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    return work;
  };
  if(config_.async_verify_en) {
    const auto id=task.packet.scan_id;
    const auto stamp=task.packet.stamp;
    verification_=std::async(std::launch::async,std::move(run),std::move(task));
    logEvent("queue",selected_?"start final scan":"start comparison",stamp,id);
  } else accept(run(std::move(task)));
}

// The oldest query can contain only parallel sides. A transverse patch
// bounds the missing translation, so favour a new full search once that
// patch persists in independent, locally registered near-field scans.
bool RelocalizationManager::newTransverseWall(const Verification& task) {
  if(!config_.async_verify_en || !config_.multi_hypothesis_en || !config_.motion_query ||
     !config_.direction_check_en || attempts_>=config_.max_attempts || !collected_ ||
     corridor_==Corridor::Disabled || !task.motion.gravityReliable() ||
     task.candidates.size()<2 || task.comparison.scan_id!=task.packet.scan_id)return false;
  if(task.comparison.visual_anchor || task.comparison.visual_conflict ||
     std::any_of(task.comparison.evidence.begin(),task.comparison.evidence.end(),
                 [](const auto& r){return r.scans || r.visual!=VisualVote::Unknown;})) {
    if(corridor_==Corridor::Wall)corridor_=Corridor::Open;
    return false;
  }
  using Vec=Eigen::Vector3d;
  const Vec up=-task.motion.gravity.normalized();
  const Vec u=up.unitOrthogonal(),v=up.cross(u);
  // Determine the unobservable axis in the original query frame. Do not
  // let robot rotation or a change in the live field of view rotate it.
  Eigen::Vector2d mean=Eigen::Vector2d::Zero();
  Eigen::Matrix2d scatter=Eigen::Matrix2d::Zero();
  for(const auto& pt:*collected_) {
    const Vec p=pt.getVector3fMap().cast<double>();
    const Eigen::Vector2d xy(u.dot(p),v.dot(p));
    mean+=xy;
    scatter.noalias()+=xy*xy.transpose();
  }
  scatter-=mean*mean.transpose()/double(collected_->size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> axes(scatter);
  if(axes.info()!=Eigen::Success || axes.eigenvalues()[0]>=.1*axes.eigenvalues()[1]) {
    corridor_=Corridor::Disabled;
    return false;
  }
  const Vec axis=axes.eigenvectors()(0,1)*u+axes.eigenvectors()(1,1)*v;
  const Vec side=up.cross(axis);
  const double step=std::max(.35,config_.kiss_resolution);
  auto transverse=[&](const Cloud& cloud,const Eigen::Isometry3d& pose,bool initial) {
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud.makeShared());
    struct Patch {
      std::set<std::pair<int,int>> cells;
      std::set<int> lateral,vertical;
    };
    std::map<int,Patch> patches;
    std::vector<int> indices;
    std::vector<float> distances;
    size_t parallel=0;
    // Same local planarity test as the gravity search. Sample at most
    // 4096 neighbourhoods. A bare edge or a single beam is insufficient.
    for(size_t i=0;i<cloud.size();i+=(cloud.size()+4095)/4096) {
      if(tree.nearestKSearch(cloud[i],12,indices,distances)!=12)continue;
      Vec center=Vec::Zero();
      for(auto j:indices)center+=cloud[j].getVector3fMap().cast<double>();
      center/=indices.size();
      Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
      for(auto j:indices) {
        const Vec d=cloud[j].getVector3fMap().cast<double>()-center;
        cov.noalias()+=d*d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov/indices.size());
      if(eig.info()!=Eigen::Success || eig.eigenvalues()[1]<.01 ||
         eig.eigenvalues()[0]>.25*eig.eigenvalues()[1])continue;
      const Vec normal=pose.linear()*eig.eigenvectors().col(0);
      if(std::abs(normal.dot(side))>.93)++parallel;
      if(std::abs(normal.dot(axis))<.93)continue;
      const Vec p=pose*cloud[i].getVector3fMap().cast<double>();
      const int x=int(std::lround(axis.dot(p)/step));
      const int y=int(std::lround(side.dot(p)/step));
      const int z=int(std::lround(up.dot(p)/step));
      auto& patch=patches[x];
      patch.cells.emplace(y,z);
      patch.lateral.insert(y);
      patch.vertical.insert(z);
    }
    if(initial && parallel<32)corridor_=Corridor::Disabled;
    size_t most=0;
    std::optional<double> offset;
    for(const auto& [x,patch]:patches)
      if(patch.cells.size()>=8 && patch.lateral.size()>=3 && patch.vertical.size()>=2 &&
         patch.cells.size()>most) {
        most=patch.cells.size();
        offset=x*step;
      }
    return offset;
  };
  if(corridor_==Corridor::Unchecked) {
    const auto old=transverse(*collected_,Eigen::Isometry3d::Identity(),true);
    if(old || corridor_==Corridor::Disabled) {
      corridor_=Corridor::Disabled;
      return false;
    }
    corridor_=Corridor::Open;
  }
  const auto wall=transverse(task.packet.cloud,task.motion.pose,false);
  if(!wall) {corridor_=Corridor::Open;return false;}
  if(corridor_==Corridor::Wall && std::abs(*wall-wall_offset_)<=step+1.e-5 &&
     task.packet.scan_id>comparison_.scan_id &&
     (task.packet.scan_id-comparison_.scan_id)*1.e-9<=config_.sensor_timeout)return true;
  wall_offset_=float(*wall);
  corridor_=Corridor::Wall;
  return false;
}

void RelocalizationManager::accept(Verification&& task) {
  if(state_!=State::VERIFYING || task.generation!=generation_ || task.session!=query_session_ ||
     task.epoch!=sensor_epoch_ || task.binding!=config_.evidence_sha256 || task.version!=candidate_version_ ||
     task.final!=selected_)return;
  const auto stamp=task.packet.stamp;
  const auto id=task.packet.scan_id;
  if((config_.async_verify_en || config_.direction_check_en || !task.final) && expired(processed_stamp_)) {
    failed("verification timeout");return;
  }
  if((config_.async_verify_en || config_.direction_check_en) &&
      (task.packet.propagation_version!=propagation_version_ || stamp>processed_stamp_ ||
       stamp<=verify_stamp_ || task.motion.stamp!=stamp || !validTransform(task.motion.pose))) {
    failed("verification snapshot version or motion changed");return;
  }
  if(config_.async_verify_en && (processed_stamp_-stamp>config_.sensor_timeout || task.age()>config_.sensor_timeout)) {
    if(task.final)failed("expired final scan");
    else {++skipped_;logEvent("skip","expired comparison",stamp,id);}
    return;
  }
  if(!task.final) {
    const bool veto=config_.async_verify_en && config_.direction_check_en && task.comparison.winner>=0 && !task.fit.success;
    const int winner=veto?-1:task.comparison.winner;
    reason_=winner>=0?"unique candidate, waiting for independent scans":
        veto?"waiting for consistent near scan: "+task.fit.reason:
        config_.direction_check_en?"waiting for independent evidence":"ambiguous global candidates";
    logEvent("compare",reason_,stamp,id,&task);
    if(task.candidates.empty()) {
      failed("no candidate after independent visual retrieval");
      return;
    }
    if(winner<0 && newTransverseWall(task)) {
      // This comparison can never furnish a pose or seed the next
      // query. Cancel pending work and honour the usual retry budget.
      failed("ambiguous corridor, transverse wall observed");
      corridor_=Corridor::Restarting;
      verify_stamp_=processed_stamp_;
      return;
    }
    if(task.candidates.size()!=alternatives_.size())++candidate_version_;
    alternatives_=std::move(task.candidates);
    comparison_=std::move(task.comparison);
    if(winner<0)return;
    candidate_=alternatives_.at(size_t(winner));
    alternatives_={candidate_};selected_=true;++candidate_version_;
    verify_stamp_=processed_stamp_;verified_frames_=0;
    if(pending_) {
      ++skipped_;
      logEvent("skip","view predates decision",pending_->packet.stamp,pending_->packet.scan_id);
      pending_.reset();
    }
    logEvent("decision",reason_,processed_stamp_,last_scan_id_,nullptr,&candidate_);
    return;
  }
  const auto& result=task.fit;
  const auto& relative=task.motion.pose;
  const double cosine=std::clamp((result.T_map_lidar.linear()*task.gravity).dot(map_->metadata().gravity.normalized()),-1.,1.);
  std::string rejection;
  Eigen::Isometry3d anchor;
  if(!result.success || !validTransform(result.T_map_lidar))
    rejection="independent scan verification failed: "+result.reason;
  else if(task.check_gravity && (!std::isfinite(cosine) || std::acos(cosine)>config_.gravity_max_deg*kPi/180.))
    rejection="independent scan verification failed: gravity mismatch";
  else if(config_.multi_hypothesis_en && (!result.covariance.allFinite() || result.covariance.diagonal().minCoeff()<=0.))
    rejection="independent scan verification failed: covariance";
  else if(const char* reason=verificationCorrection(config_,candidate_.T_map_lidar*relative,relative,
      result.T_map_lidar,verified_frames_?&previous_anchor_:nullptr,anchor)) rejection=reason;
  logEvent("final",rejection.empty()?"accepted":rejection,stamp,id,&task,&result);
  if(!rejection.empty()) {failed(rejection);return;}
  previous_anchor_=anchor;verify_stamp_=stamp;
  if(++verified_frames_==2)confirmed_=std::move(task);
}

bool RelocalizationManager::hasConfirmedAtBoundary() const {
  return config_.async_verify_en && state_==State::VERIFYING && confirmed_ && !recovery_delivered_ &&
         confirmed_->packet.stamp==processed_stamp_ && confirmed_->packet.scan_id==last_scan_id_;
}

bool RelocalizationManager::takeConfirmedAtBoundary(uint64_t propagation_version,double now) {
  // poll() may finish the second fit between scans. Only use its own
  // boundary while it is still current. Once advanced, ingest() must
  // propagate the fit through the continuous local motion as usual.
  if(!hasConfirmedAtBoundary())return false;
  const auto& task=*confirmed_;
  if(propagation_version!=task.packet.propagation_version || propagation_version!=propagation_version_ ||
     task.generation!=generation_ || task.session!=query_session_ || task.epoch!=sensor_epoch_ ||
     task.version!=candidate_version_ || task.binding!=config_.evidence_sha256) {
    failed("stale verification at recovery boundary");
    return false;
  }
  if(!std::isfinite(now) || now-processed_stamp_>config_.sensor_timeout ||
     task.age()>config_.sensor_timeout || expired(std::max(now,processed_stamp_))) {
    failed("expired final scan at recovery boundary");
    return false;
  }
  if(now<processed_stamp_)return false;
  return recover(task.packet,task.motion.pose,config_.motion_query || config_.continue_after_motion);
}

bool RelocalizationManager::recover(const Packet& current,const Eigen::Isometry3d& relative,bool track_motion) {
  if(!confirmed_ || recovery_delivered_)return false;
  const auto& verified=*confirmed_;
  const double age=current.stamp-verified.packet.stamp;
  if(age<0. || age>config_.sensor_timeout ||
     (config_.async_verify_en && (expired(current.stamp) || verified.age()>config_.sensor_timeout)) ||
     (config_.async_verify_en && current.propagation_version!=verified.packet.propagation_version)) {
    failed("expired final scan or changed propagation version");return false;
  }
  MatchResult result=verified.fit;
  if(age>0.) {
    // Carry the second fit forward using only the continuous local motion.
    // Its covariance is expressed at the old LiDAR centre in map axes.
    const auto delta=verified.motion.pose.inverse()*relative;
    if(!validTransform(delta) || delta.translation().norm()>config_.verify_translation ||
       Eigen::AngleAxisd(delta.linear()).angle()>config_.verify_rotation_deg*kPi/180.) {
      failed("verification propagation exceeds motion limit");return false;
    }
    const Eigen::Vector3d displacement=result.T_map_lidar.linear()*delta.translation();
    Eigen::Matrix<double,6,6> J=Eigen::Matrix<double,6,6>::Identity();
    J.bottomLeftCorner<3,3>()<<0.,displacement.z(),-displacement.y(),
      -displacement.z(),0.,displacement.x(),displacement.y(),-displacement.x(),0.;
    result.covariance=(J*result.covariance*J.transpose()).eval();
    result.covariance.diagonal().head<3>().array()+=std::max(0.,motion_.rotation_variance-verified.motion.rotation_variance);
    result.covariance.diagonal().tail<3>().array()+=age*age*motion_.velocity_variance;
    result.T_map_lidar=result.T_map_lidar*delta;
    if(!result.covariance.allFinite() || !validTransform(result.T_map_lidar)) {
      failed("invalid propagated result");return false;
    }
  }
  recovery_={result,current.stamp,mean_acc_,mean_gyro_};
  recovery_.session=query_session_;
  if(track_motion && (!config_.multi_hypothesis_en || local_velocity_.norm()>.05 || mean_gyro_.norm()>config_.gyro_max)) {
    recovery_.velocity_variance=motion_.velocity_variance;
    recovery_.moving=true;
    recovery_.velocity_lidar=relative.linear().transpose()*local_velocity_;
    recovery_.angular_velocity_lidar=R_imu_lidar_.transpose()*
        (config_.multi_hypothesis_en?current.imu.back().gyro:mean_gyro_);
  }
  recovery_delivered_=true;
  logEvent("handoff","two independent scans accepted",current.stamp,current.scan_id,nullptr,&result);
  return true;
}

bool RelocalizationManager::ingest(const Packet& input) {
  if(config_.multi_hypothesis_en && input.session && input.session!=query_session_) return false;
  if(config_.multi_hypothesis_en && (!std::isfinite(input.stamp) || input.stamp<0)) {
    sensorWait("invalid relocalization scan stamp");return false;
  }
  const bool guarded=config_.direction_check_en || config_.async_verify_en;
  if(guarded && input.stamp<last_stamp_) {clockReset();return false;}
  if(guarded && (state_==State::VERIFYING || state_==State::RELOCALIZING)) {
    if(input.propagation_version!=propagation_version_ || expired(input.stamp)) {
      last_stamp_=processed_stamp_=input.stamp;last_scan_id_=input.scan_id;
      failed(input.propagation_version!=propagation_version_?"propagation version changed":"verification timeout");
      return false;
    }
  }
  poll();
  if(input.stamp<last_stamp_) {clockReset();if(config_.multi_hypothesis_en)return false;}
  if(config_.multi_hypothesis_en && (input.session && input.session!=query_session_)) return false;
  if(input.stamp==last_stamp_ || processesTracking()) return false;
  if(guarded && (state_==State::VERIFYING || state_==State::RELOCALIZING)) {
    if(!input.scan_id || input.scan_id<=last_scan_id_) {
      ++skipped_;logEvent("skip","duplicate or missing scan ID",input.stamp,input.scan_id);
      return false;
    }
    if(recovery_delivered_)return false;
  }
  last_scan_id_=input.scan_id;
  last_stamp_=input.stamp;
  if(std::isfinite(input.stamp) && input.stamp>=0) processed_stamp_=input.stamp;
  if(state_==State::FAILED) return false;
  if(state_==State::WAIT_SENSOR || state_==State::LOST) {
    state_=collectingState();
    reason_=config_.motion_query ? "accumulating a motion-compensated LiDAR query" : "waiting for stationary LiDAR and IMU";
  }
  // Start a fresh moving query when the worker is available. A query collected
  // during backoff can be several seconds behind the sensor by launch time.
  if (state_==State::COLLECTING && (workerBusy() || retryClock()<retry_after_)) return false;
  if(state_==State::COLLECTING && corridor_==Corridor::Restarting) {
    if(!input.scan_id || double(input.scan_id)*1.e-9<verify_stamp_-1.e-6)return false;
    corridor_=Corridor::Unchecked;
  }
  const bool matching=state_==State::RELOCALIZING || state_==State::VERIFYING;
  const bool track_motion=config_.motion_query || (matching && config_.continue_after_motion);
  Packet packet=input;
  if(config_.direction_check_en && !track_motion) {
    for(size_t k=1;k<packet.imu.size();++k) {
      const double gap=packet.imu[k].stamp-packet.imu[k-1].stamp;
      if(!(gap>0 && gap<=config_.motion_imu_gap+1e-6)) {
        sensorWait("stationary IMU gap");
        return false;
      }
    }
  }
  Eigen::Isometry3d relative=Eigen::Isometry3d::Identity();
  if (!track_motion) packet.cloud=filteredCloud(input.cloud,config_.fine_resolution,config_.query_radius);
  if(!(track_motion ? trackMotion(packet,relative) : stationary(packet,relative))) {
    if (track_motion) {
      const auto reason="local scan registration: "+motion_failure_;
      // Keep the last geometrically verified local pose across a short dropout. A skipped
      // scan never enters the query or verifies a candidate. Re-anchor after a longer gap.
      if (!config_.multi_hypothesis_en && motion_stamp_>=0 && packet.stamp-motion_stamp_<config_.sensor_timeout) {
        reason_=reason; return false;
      }
      if (matching) { failed(reason); return false; }
      invalidate(reason); reason_=reason; return false;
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
  if(config_.direction_check_en && matching && !track_motion) {
    // Stationary registration has already filtered the near points. Deskew
    // only the independent stream, preserving the original fitted query.
    packet.point_time_from_end.clear();
    if(packet.evidence_boundary) packet.imu.push_back(*packet.evidence_boundary);
    Eigen::Isometry3d unused;
    if(!integrateScan(packet,unused)) {failed("stationary evidence lost IMU coverage");return false;}
    motion_stamp_=packet.stamp;
    motion_.stamp=packet.stamp;motion_.pose=relative;
  }
  if(config_.multi_hypothesis_en) retainImages(packet,relative);
  if(state_==State::VERIFYING) {
    if(packet.stamp<=verify_stamp_)return false;
    if(!confirmed_) {
      if(guarded && selected_ && !verified_frames_ && double(packet.scan_id)*1.e-9<verify_stamp_-1e-6) {
        ++skipped_;logEvent("skip","scan overlaps decision boundary",packet.stamp,packet.scan_id);
        return false;
      }
      verify(std::move(packet),relative,track_motion);
    }
    return recover(input,relative,track_motion);
  }
  if(state_!=collectingState()) return false;
  if (attempts_>=config_.max_attempts) {
    state_=State::FAILED; reason_="global matching attempt limit reached"; return false;
  }
  const bool need_parallax=config_.multi_hypothesis_en && config_.motion_query &&
      relative.translation().norm()<config_.motion_parallax &&
      Eigen::AngleAxisd(relative.linear()).angle()<config_.stationary_rotation_deg*kPi/180.;
  if(collected_frames_<config_.stationary_frames || packet.stamp-anchor_stamp_<config_.stationary_seconds || need_parallax) {
    if(packet.stamp>anchor_stamp_) {
      Cloud transformed;
      pcl::transformPointCloud(packet.cloud,transformed,relative.matrix().cast<float>());
      *collected_+=transformed;
      *collected_=filteredCloud(*collected_,config_.fine_resolution);
      ++collected_frames_;
    }
    return false;
  }
  if(workerBusy() || retryClock()<retry_after_) return false;
  if (!config_.motion_query && config_.continue_after_motion) {
    // Seed the local tracker from the verified stationary window. Preserve its
    // gravity in the query frame even if the platform accelerates during search.
    anchor_=collected_;
    previous_scan_=packet.cloud.makeShared();
    local_pose_=relative;
    local_velocity_.setZero();
    motion_stamp_=packet.stamp;
    motion_acc_duration_=config_.stationary_seconds;
    local_acc_sum_=motion_acc_duration_*(relative.linear()*R_imu_lidar_.transpose()*mean_acc_);
    motion_.gravity=-local_acc_sum_/motion_acc_duration_;motion_.gravity_variance=std::pow(config_.reset_gravity_std,2);
    motion_.stamp=packet.stamp;motion_.pose=relative;
  }
  if(config_.direction_check_en && !track_motion)motion_stamp_=packet.stamp;
  if(config_.multi_hypothesis_en && config_.motion_query)fitQueryGravity();
  ++attempts_; ++generation_; launched_generation_=generation_; launch_stamp_=packet.stamp;
  cancel_=std::make_shared<std::atomic<bool>>(false); launched_at_=std::chrono::steady_clock::now();
  auto source=std::make_shared<const Cloud>(*collected_); auto map=map_; auto token=cancel_; auto config=config_;
  auto function=match_function_; Eigen::Vector3d gravity=relative.linear()*R_imu_lidar_.transpose()*(-mean_acc_.normalized());
  Eigen::Vector3d proposal_axis=Eigen::Vector3d::Zero();
  if(config_.multi_hypothesis_en && config_.motion_query && !motion_.gravityReliable()) {
    gravity.setZero();
    // Under acceleration the mean specific force is not a measured tilt.
    // Use it only to generate additional proposals. It cannot veto the full
    // 3D search, initialize the tracker, or pass independent verification.
    if(config_.direction_check_en && config_.gravity_search && gravity_window_.size()>=6) {
      const double span=gravity_window_.back().stamp-gravity_window_.front().stamp;
      Eigen::Vector3d sum=Eigen::Vector3d::Zero();
      for(size_t i=1;i<gravity_window_.size();++i)sum-=gravity_window_[i].delta_v;
      if(span>0. && sum.allFinite() && std::abs(sum.norm()/span-9.81)<.5)
        proposal_axis=sum.normalized();
    }
  }
  comparison_.last_view=relative;
  propagation_version_=packet.propagation_version;
  candidate_version_=1;
  if (!config_.query_record_dir.empty()) {
    const auto folder=std::filesystem::path(config_.query_record_dir)/"queries";
    std::filesystem::create_directories(folder);
    const auto stem=folder/std::to_string(generation_);
    if (pcl::io::savePCDFileBinary(stem.string()+".pcd",*source)<0)
      throw std::runtime_error("cannot record localization query "+stem.string());
    std::ofstream metadata(stem.string()+".yaml");
    metadata<<std::setprecision(17)<<"anchor_stamp: "<<anchor_stamp_<<"\nlaunch_stamp: "<<launch_stamp_
            <<"\ngravity: ["<<gravity.x()<<", "<<gravity.y()<<", "<<gravity.z()<<"]\n";
    if(!proposal_axis.isZero())
      metadata<<"specific_force_axis: ["<<proposal_axis.x()<<", "<<proposal_axis.y()<<", "<<proposal_axis.z()<<"]\n";
    if (!metadata) throw std::runtime_error("cannot record localization query metadata");
  }
  reason_=map_ && map_->btcPlaceCount() ? "searching BTC submaps with KISS-Matcher and small_gicp" :
                                          "searching complete prior map";
  if(!config_.query_record_dir.empty()) {
    trace_=std::make_shared<SearchTrace>();
    logEvent("launch",reason_,launch_stamp_,last_scan_id_);
  }
  const Eigen::Vector3d hint=hint_; const bool have_hint=have_hint_;
  future_=std::async(std::launch::async,[source,map,token,config,function,gravity,proposal_axis,hint,have_hint,trace=trace_]() {
    if(function) return function(*source,gravity,*token);
    SearchPlan plan;
    plan.proposal_axis=proposal_axis;
    return KissRelocalizer(config).matchPlanned(*source,*map,gravity,*token,have_hint ? &hint : nullptr,plan,trace.get());
  });
  state_=State::RELOCALIZING;
  return false;
}
void RelocalizationManager::committed(double stamp) {
  // The mapper can still reject a handoff after an epoch or propagation change.
  if(recovery_delivered_)
    logEvent("recovery","recovery committed",stamp,last_scan_id_,nullptr,&recovery_.match);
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
    retry_after_=-1.;
    if(attempts_>=config_.max_attempts) state_=State::FAILED;
  }
  // Only a trusted map pose closes the current localization episode.
  if(next==State::TRACKING) attempts_=0;
}
} // namespace sa_localization
