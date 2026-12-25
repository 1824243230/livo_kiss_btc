// SPDX-License-Identifier: GPL-2.0-only
#include "LIVMapper.h"
#include "corridor_recovery.h"
#include "ros_params.h"
#include "surface_information.h"
#include <filesystem>
#include <iomanip>
#include <opencv2/imgproc.hpp>

namespace yh_livo {
void RecoveryHistory::purge() {
  for(auto it=frames.begin();it!=frames.end();) {
    if(std::none_of(window.clones().begin(),window.clones().end(),
        [&](const auto& c){return c.id==it->first;})) it=frames.erase(it);
    else ++it;
  }
}
void CorridorRecovery::reset() {
  ++segment;
  history={};
  trial={};
  valid=false;
}
void CorridorRecovery::record(uint64_t id,const std::vector<RecoveryEcho>& group,const char* role,
                              uint64_t reference,const Eigen::Vector2d& pixel) {
  if(!sources.is_open()) return;
  for(const auto& e:group)
    sources<<event<<','<<segment<<','<<id<<','<<e.scan_ns<<','<<e.index<<','<<role<<','<<e.stamp_ns<<','<<e.ring<<','<<reference<<','<<pixel.x()<<','<<pixel.y()<<'\n';
}
} // namespace yh_livo

void LIVMapper::initializeRecovery(const VoxelMapConfig& voxel) {
  yh_livo::RecoveryConfig cfg;
  auto get=[&](const char* name,auto& value) {
    readRosParam<std::decay_t<decltype(value)>>(node,std::string("saif/recovery/")+name,value,value);
  };
  get("mode",cfg.mode); get("stage",cfg.stage);
  get("candidates",cfg.candidates); get("accepted",cfg.accepted);
  get("references",cfg.references); get("max_age_s",cfg.max_age);
  get("weak",cfg.weak); get("release",cfg.release);
  cfg.validate(voxel.observability_en_ && voxel.adaptive_support_en_ && !voxel.force_lio_only_en_ &&
    !localization_config_.enabled && !use_dual_event_ && !use_baseline_vio_frontend_ &&
    !baseline_vio_sequential_ && !velocity_init_en_ && !zupt_en_ &&
    color_pose_shift_s_==0. && !color_future_pose_en_ && imu_en && img_en && slam_mode_==LIVO && !sa_vio2 && sa_vio &&
    sa_vio_cfg.local_quality_en && !sa_ba_en_ && lag_smooth_==0 && !p_pre->feature_enabled &&
    p_pre->lidar_type==VELO16 && p_pre->point_filter_num==3);
  if(!cfg.enabled()) return;
  if(cfg.visual() && !(sa_vio->recoveryCamera()[0]>0.))
    throw std::invalid_argument("Plane recovery requires a rectified pinhole image");
  auto r=std::make_shared<yh_livo::CorridorRecovery>();
  r->config=cfg;
  {
    const std::filesystem::path dir(evaluation_output_dir_);
    auto a=dir/"recovery_events.csv",b=dir/"recovery_sources.csv";
    if(dir.empty() || std::filesystem::exists(a) || std::filesystem::exists(b))
      throw std::invalid_argument("Recovery diagnostics need a fresh evaluation output");
    std::filesystem::create_directories(dir);
    r->events.open(a); r->sources.open(b);
    if(!r->events || !r->sources) throw std::runtime_error("Cannot open recovery diagnostics");
    r->events<<std::setprecision(17)<<"event,segment,revision,image_ns,imu_ns,point_ns,start_ns,commit_ns,weak,echoes,attempted,laser,visual,selected,gain,nis,conflicts,invalid,ambiguous,refs,result,solved,blocked,masked,occluded,flow,parallax,inconsistent,duplicate,fixed,support,regular_returns,regular_cells,laser_gain_m2,visual_gain_m2";
    for(int j=0;j<9;++j) r->events<<",W"<<j;
    r->events<<'\n';
    r->sources<<"event,segment,source,scan_ns,index,role,stamp_ns,ring,reference_ns,pixel_x,pixel_y\n";
  }
  recovery_=r;
  p_pre->recovery_inputs=&r->inputs;
  p_imu->recovery_echoes=&r->echoes;
}

void LIVMapper::prepareRecovery() {
  auto& r=*recovery_;
  const auto& m=LidarMeasures.measures.back();
  if(r.started && !r.committed && !p_imu->imu_need_init) r.reset();
  if(lio_only_event_ || r.epoch!=r.input_epoch || r.revision!=event_revision_ || p_imu->imu_need_init) r.reset();
  r.epoch=r.input_epoch.load();
  r.revision=event_revision_;
  r.started=ros::SteadyTime::now().toNSec();
  r.committed=0;
  r.valid=false;
  r.event=m.image_header_ns>0 ? m.image_header_ns : 0;
  r.imu_ns=m.imu_after_end ? m.imu_after_end->header.stamp.toNSec() :
    (m.imu.empty()?0:m.imu.back()->header.stamp.toNSec());
  r.ordered.clear();
  const auto& scans=r.inputs.regular;
  for(const auto& id:quality_points_) {
    auto scan=scans.find(id.first);
    if(scan==scans.end() || id.second>=scan->second.size()) {r.ordered.clear(); break;}
    r.ordered.emplace_back(id.first,scan->second[id.second].second);
  }
  // Released scans cannot contribute another cut after their final time.
  while(!scans.empty()) {
    const auto& old=*scans.begin();
    if(!old.second.empty() && old.first*1e-9+old.second.back().first*.001>=m.lio_time-.001) break;
    r.inputs.regular.erase(scans.begin());
  }
  r.echoes=r.inputs.take(p_imu->propagationStart(),m.lio_time);
  r.point_ns=r.echoes.empty()?0:r.echoes.back().stamp_ns;
  r.rejections={};
  r.evidence={}; r.factors.clear(); r.update={}; r.weak={};
  r.camera_points.clear(); r.rings.clear(); r.mask.release();
  r.geometric=r.visual=r.attempted=r.invalid=r.ambiguous=0;
  r.candidate_budget=r.config.candidates;
  r.reason="no_base_solution";
}

namespace {
using namespace yh_livo;
using V=RecoveryVisual;

// One raw measurement per candidate map patch. Matching uses the same
// read-only adaptive plane query, extrinsics and chi-square gate as LIO.
void addLaser(CorridorRecovery& r,VoxelMapManager& map,const StatesGroup& prior) {
  const auto& cfg=map.config_setting_;
  const M3D R=prior.rot_end*map.extR_;
  const size_t n=r.echoes.size();
  const size_t budget=std::min<size_t>(n,(r.config.candidates+1)/2);
  RecoveryCells cells;
  auto key=[&](const V3D& v) -> std::array<int64_t,3> {
    const auto k=map.adaptive_map_->keyOf(v);
    return {k.x,k.y,k.z};
  };
  for(const auto& plane:map.ptpl_list_) {
    if(!plane.point_w_.allFinite() || plane.layer_<0 || plane.layer_>6) return;
    cells.block(key(plane.point_w_),plane.layer_);
  }
  for(size_t j=0;j<budget;++j) {
    // Packet order sweeps azimuth. Stratification keeps near and far sectors.
    const size_t index=(2*j+1)*n/(2*budget);
    const auto& e=r.echoes[index];
    ++r.attempted; --r.candidate_budget;
    pointWithVar p;
    p.point_b=e.point;
    const V3D pi=map.extR_*e.point+map.extT_;
    p.point_w=prior.rot_end*pi+prior.pos_end;
    calcBodyCov(p.point_b,cfg.dept_err_,cfg.beam_err_,p.body_var,cfg.near_range_extra_m_,cfg.near_range_scale_m_);
    p.var_nostate=R*p.body_var*R.transpose();
    M3D cross; cross<<SKEW_SYM_MATRX(pi);
    Eigen::Matrix<double,3,6> J;
    J.leftCols<3>()=-prior.rot_end*cross;
    if(g_right_invariant_en) J.leftCols<3>()=(J.leftCols<3>()*prior.rot_end.transpose()).eval();
    J.rightCols<3>().setIdentity();
    p.var=p.var_nostate+J*prior.cov.topLeftCorner<6,6>()*J.transpose();
    bool found=false;
    PointToPlane fit;
    map.build_single_residual_v2(p,found,fit);
    if(!found || !fit.center_.allFinite() || !fit.normal_.allFinite()) continue;
    const auto& normal=fit.normal_;
    const double residual=normal.dot(p.point_w)+fit.d_;
    Eigen::Matrix<double,6,1> Jp;
    Jp<<p.point_w-fit.center_,-normal;
    const double noise=cfg.epsilon0_+cfg.plane_var_scale_*Jp.dot(fit.plane_var_*Jp)+normal.dot(p.var_nostate*normal);
    if(!(noise>0.) || !std::isfinite(noise) || !(residual*residual<cfg.chi2_thres_*noise)) continue;
    const double w=surfaceWeight(R*p.point_b,normal,noise,cfg.grazing_noise_m_,true);
    if(!(w>0.) || !(map.last_lidar_info_scale_>0.) ||
       !cells.reserve(key(p.point_w),fit.layer_) || !r.evidence.claim({e})) continue;
    RelativeObservation f;
    f.source=index+1;
    f.current=normal.transpose()*J;
    f.residual=Eigen::VectorXd::Constant(1,residual);
    f.noise=Eigen::MatrixXd::Constant(1,1,noise/(w*map.last_lidar_info_scale_));
    r.record(f.source,{e},"laser");
    r.factors.push_back(std::move(f));
    ++r.geometric;
  }
}

uint64_t trackKey(const RecoveryHistory::Frame& frame,size_t i) {
  const auto& e=frame.support[i].front();
  // A VLP-16 scan has < 65536 returns. Within the two second
  // window all sensor stamps are distinct modulo 2^47 ns.
  return (uint64_t(1)<<63) | (e.scan_ns<<16) | e.index;
}

void addVisual(CorridorRecovery& r,const SAVioManager& vio,VoxelMapManager& map,
               const StatesGroup& prior,double quality) {
  const auto& gray=vio.currentGray();
  if(gray.empty() || gray.type()!=CV_8UC1 || !(quality>0.)) return;
  const auto& R=vio.Rci();
  const auto& t=vio.Pci();
  r.mask=vio.recoveryMask(gray,prior);
  if(!cv::countNonZero(r.mask)) { r.mask.release(); return; }
  r.camera_points.reserve(r.echoes.size());
  for(const auto& e:r.echoes) {
    r.camera_points.push_back(R*(map.extR_*e.point+map.extT_)+t);
    r.rings.push_back(e.ring);
  }

  auto& history=r.trial;
  const auto& refs=history.window.clones();
  if(!r.weak.dimension || refs.empty()) return;
  const int limit=std::max(1,r.candidate_budget*2/3/int(refs.size()));
  size_t best=0;
  cv::Mat available=r.mask.clone();
  for(const auto& ref:refs) {
    if(r.candidate_budget<=0) break;
    const auto& frame=history.frames.at(ref.id);
    const M3D dR=R*prior.rot_end.transpose()*ref.rotation*R.transpose();
    const V3D dt=R*prior.rot_end.transpose()*(ref.position-prior.pos_end)+t-dR*t;
    V::Stats stats;
    auto matches=V::match(frame.ref,gray,dR,dt,available,std::min(limit,r.candidate_budget),
                          r.camera_points,&stats,r.history.stationary);
    r.attempted+=stats.attempted;
    r.candidate_budget-=stats.attempted;
    r.ambiguous+=stats.ambiguous;
    history.window.updateVisibility(ref.id,stats.attempted>0 && matches.empty() && !stats.parallax);
    auto& rejected=r.rejections;
    rejected.masked+=stats.masked; rejected.occluded+=stats.occluded;
    rejected.flow+=stats.flow; rejected.parallax+=stats.parallax;
    rejected.inconsistent+=stats.inconsistent; rejected.duplicate+=stats.duplicate;
    rejected.fixed+=stats.fixed; rejected.support+=stats.support;
    r.invalid+=stats.invalid+stats.support+stats.masked+stats.occluded+stats.flow+
               stats.parallax+stats.inconsistent+stats.duplicate+stats.fixed;
    if(!stats.next_stationary.empty() && matches.size()>=best) {
      best=matches.size();
      history.stationary=stats.next_stationary;
    }
    for(const auto& match:matches) {
      auto c=V::linearize(frame.ref,match,ref.rotation,ref.position,prior.rot_end,prior.pos_end,R,t);
      if(!c.valid) continue;
      if(g_right_invariant_en) {
        c.J_ref.leftCols<3>()=(c.J_ref.leftCols<3>()*ref.rotation.transpose()).eval();
        c.J_now.leftCols<3>()=(c.J_now.leftCols<3>()*prior.rot_end.transpose()).eval();
      }
      RelativeObservation f;
      f.reference=ref.id;
      f.source=trackKey(frame,match.index);
      f.history=c.J_ref; f.current=c.J_now;
      f.noise=c.covariance/std::min(1.,quality); f.residual=c.residual;
      const cv::Point px(cvRound(match.observed.x()),cvRound(match.observed.y()));
      if(!available.at<uchar>(px)) continue;
      r.record(f.source,frame.support[match.index],"match",ref.id,match.observed);
      cv::circle(available,px,10,cv::Scalar(0),-1);
      r.factors.push_back(std::move(f));
      ++r.visual;
    }
  }
  r.mask=available;
}

void retainVisual(CorridorRecovery& r,const SAVioManager& vio,const StatesGroup& state) {
  auto& history=r.trial;
  auto& window=history.window;
  const auto used=[&](uint64_t id) {
    const auto& a=r.update.accepted;
    return std::find(a.begin(),a.end(),id)!=a.end();
  };
  for(auto& item:history.frames) {
    auto& frame=item.second;
    for(size_t i=frame.support.size();i-->0;) {
      const auto key=trackKey(frame,i);
      if(!used(key)) continue;
      r.record(key,frame.support[i],"visual",item.first,frame.ref.tracks[i].pixel);
      frame.support.erase(frame.support.begin()+i);
      frame.ref.tracks.erase(frame.ref.tracks.begin()+i);
    }
    if(frame.support.size()<2) window.drop(item.first);
    else {
      auto gain=r.update.remaining_gain.find(item.first);
      if(gain!=r.update.remaining_gain.end()) window.setGain(item.first,gain->second);
      else if(std::any_of(r.factors.begin(),r.factors.end(),[&](const auto& f){
        return f.reference==item.first;
      })) window.setGain(item.first,0.);
    }
  }
  history.purge();
  if(r.mask.empty() || r.candidate_budget<=0) return;
  const auto& gray=vio.currentGray();
  cv::bitwise_and(r.mask,vio.recoveryMask(gray,state),r.mask);
  const auto k=vio.recoveryCamera();
  RecoveryHistory::Frame frame;
  V::Stats stats;
  frame.ref=V::create(gray,{k[0],k[1],k[2],k[3]},r.camera_points,r.mask,r.candidate_budget,r.rings,&stats);
  r.attempted+=stats.attempted;
  r.rejections.support+=stats.support;
  r.rejections.masked+=stats.masked;
  r.invalid+=stats.invalid+stats.support+stats.masked;
  auto& tracks=frame.ref.tracks;
  for(auto it=tracks.begin();it!=tracks.end();) {
    std::vector<RecoveryEcho> points;
    for(auto i:it->support) points.push_back(r.echoes.at(i));
    if(!r.evidence.claim(points)) { it=tracks.erase(it); continue; }
    frame.support.push_back(std::move(points));
    ++it;
  }
  if(tracks.size()<2 || !window.retain(r.event,state.rot_end,state.pos_end,0.,
                                      r.config.references,r.config.stage=="joint")) return;
  for(size_t i=0;i<tracks.size();++i) r.record(trackKey(frame,i),frame.support[i],"reference",r.event,tracks[i].pixel);
  history.frames.emplace(r.event,std::move(frame));
  history.purge();
}
} // namespace

void LIVMapper::solveRecovery(double quality) {
  auto& r=*recovery_;
  auto& map=*voxelmap_manager;
  if(!r.event || !map.lastUpdateSucceeded() || !map.fused_last_.ok ||
     !map.adaptive_map_ || r.epoch!=r.input_epoch || r.revision!=event_revision_) return;
  r.reason="unknown_source";
  r.regular={};
  if(r.ordered.size()!=feats_undistort->size()) return;
  const float inverse=1.f/static_cast<float>(filter_size_surf_min);
  for(size_t i=0;i<r.ordered.size();++i) {
    const auto& point=(*feats_undistort)[i];
    yh_livo::RecoveryVoxels::Cell key{};
    for(int k=0;k<3;++k) {
      const double scaled=std::floor(point.data[k]*inverse);
      if(!std::isfinite(scaled) || std::abs(scaled)>9.e18) return;
      key[k]=int64_t(scaled);
    }
    if(!r.regular.add(key,r.ordered[i])) return;
  }
  if(r.regular.support.size()!=feats_down_body->size()) return;
  const auto& cfg=r.config;
  const auto& p=state_propagat;
  r.trial=r.history;
  auto& trial=r.trial;
  r.reason="invalid_window";
  if(!trial.window.propagate(p.cov,p_imu->recovery_transition,
                             LidarMeasures.last_lio_update_time,cfg.max_age)) return;
  trial.purge();
  r.weak=trial.geometry.update(map.fused_last_.physical_lidar,p.cov.topLeftCorner<6,6>(),2.,cfg.weak,cfg.release);
  if(!r.weak.ok) { r.reason="invalid_geometry"; return; }
  if(r.weak.dimension) addLaser(r,map,p);
  if(cfg.visual() && sa_vio_cfg.info_scale>0.) addVisual(r,*sa_vio,map,p,quality);
  const auto& base=map.state_;
  const auto dx=map.state_-p;
  auto result=trial.window.update(base.cov,dx,r.factors,r.weak.projector,cfg.increment(),
                                  cfg.candidates,cfg.accepted,g_right_invariant_en);
  r.reason="invalid_posterior";
  if(!result.ok) return;
  StatesGroup candidate=base;
  if(!result.accepted.empty()) {
    candidate=p;
    candidate+=result.dx;
    candidate.cov=result.covariance;
    if(!ImuProcess::validState(candidate)) return;
  }
  r.update=std::move(result);
  r.reason=!r.weak.dimension ? "strong" : r.update.accepted.empty() ? "no_gain" : "updated";
  r.valid=true;
  cfg.apply(map.state_,candidate);
  if(cfg.active()) map.position_last_=map.state_.pos_end;
}

// Called after the existing commit/version check, admission and direct window
// advance. Failed trials neither consume a track nor retain a tentative clone.
void LIVMapper::finishRecovery(bool committed) {
  auto& r=*recovery_;
  auto& map=*voxelmap_manager;
  if(committed && r.valid) {
    if(r.config.visual()) retainVisual(r,*sa_vio,_state);
    r.history=std::move(r.trial);
    for(auto id:r.update.accepted)
      if(id && id<=r.echoes.size()) r.record(id,{r.echoes[id-1]},"selected");
  }
  if(r.events.is_open()) {
    r.events<<r.event<<','<<r.segment<<','<<r.revision<<','<<r.event<<','<<r.imu_ns<<','<<r.point_ns
      <<','<<r.started<<','<<r.committed<<','<<r.weak.dimension<<','<<r.echoes.size()<<','<<r.attempted
      <<','<<r.geometric<<','<<r.visual<<','<<r.update.accepted.size()<<','<<r.update.gain
      <<','<<r.update.innovation<<','<<r.update.conflicts<<','<<r.invalid<<','<<r.ambiguous
      <<','<<r.history.window.clones().size()<<','<<(committed?r.reason:"rejected")
      <<','<<map.lastUpdateSucceeded()<<','<<map.map_update_blocked_
      <<','<<r.rejections.masked<<','<<r.rejections.occluded<<','<<r.rejections.flow
      <<','<<r.rejections.parallax<<','<<r.rejections.inconsistent<<','<<r.rejections.duplicate
      <<','<<r.rejections.fixed<<','<<r.rejections.support
      <<','<<r.ordered.size()<<','<<r.regular.support.size()<<','<<r.update.laser_gain<<','<<r.update.visual_gain;
    for(int i=0;i<9;++i) r.events<<','<<r.weak.projector.data()[i];
    r.events<<'\n';
    if(!r.events || !r.sources) throw std::runtime_error("Incomplete recovery diagnostics");
  }
  if(!committed || !r.valid) r.reset();
}
