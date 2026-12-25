// SPDX-License-Identifier: GPL-2.0-only
#include "LIVMapper.h"
#include "corridor_lio.h"
#include "ros_params.h"
#include <filesystem>
#include <iomanip>
namespace {
using namespace yh_livo;
bool sameSources(const std::vector<RecoveryVoxels::Source>& ids,const PointCloudXYZI& cloud,
                 const PointCloudXYZI& filtered,float leaf) {
  if(ids.size()!=cloud.size() || ids.empty() || !(leaf>0.f)) return false;
  const float inverse=1.f/leaf;
  RecoveryVoxels regular;
  auto cell=[inverse](const PointType& p,RecoveryVoxels::Cell& key) {
    for(int k=0;k<3;++k) {
      const double scaled=std::floor(p.data[k]*inverse);
      if(!std::isfinite(scaled) || std::abs(scaled)>9.e18) return false;
      key[k]=int64_t(scaled);
    }
    return true;
  };
  RecoveryVoxels::Cell key{};
  for(size_t i=0;i<ids.size();++i)
    if(!cell(cloud[i],key) || !regular.add(key,ids[i])) return false;
  if(regular.support.size()!=filtered.size()) return false;
  for(const auto& p:filtered)
    if(!cell(p,key) || !regular.support.erase(key)) return false;
  return regular.support.empty();
}
}

void LIVMapper::initializeCorridor(const VoxelMapConfig& voxel) {
  yh_livo::CorridorMode mode;
  readRosParam<std::string>(node,"saif/corridor_lio/mode",mode.mode,"off");
  readRosParam<bool>(node,"saif/corridor_lio/zero_visual",mode.zero_visual,false);
  std::string old;
  readRosParam<std::string>(node,"saif/recovery/mode",old,"off");
  mode.validate(voxel.observability_en_ && voxel.adaptive_support_en_ && !voxel.force_lio_only_en_ &&
    !localization_config_.enabled && !loop_backend_ && !use_dual_event_ && !use_baseline_vio_frontend_ &&
    !baseline_vio_sequential_ && !velocity_init_en_ && !zupt_en_ && !ros_driver_fix_en &&
    color_pose_shift_s_==0. && !color_future_pose_en_ && imu_en && img_en && lidar_en && slam_mode_==LIVO &&
    !sa_vio2 && sa_vio && sa_vio_cfg.local_quality_en && !sa_ba_en_ && lag_smooth_==0 &&
    direct_bag_path_.empty() && !accuracy_zero_visual_ && !img_compressed_en && img_rate_hz==0. &&
    img_time_offset==0. && imu_time_offset_ns_==0 && exposure_time_init==0. &&
    !p_pre->feature_enabled && p_pre->lidar_type==VELO16 && p_pre->point_filter_num==3 &&
    p_pre->N_SCANS==16 && p_pre->SCAN_RATE==10 && p_pre->velodyne_time_scale==1000. &&
    img_topic=="/camera_1/image_rect" && lid_topic=="/velodyne_points" && imu_topic=="/imu/data",old!="off");
  if(!mode.on()) return;
  const std::filesystem::path dir(evaluation_output_dir_);
  auto a=dir/"corridor_events.csv",b=dir/"corridor_sources.csv";
  if(dir.empty() || std::filesystem::exists(a) || std::filesystem::exists(b))
    throw std::invalid_argument("saif/corridor_lio requires a fresh evaluation/output_dir");
  std::filesystem::create_directories(dir);
  auto c=std::make_shared<yh_livo::CorridorLio>();
  c->mode=mode;
  c->events.open(a);c->sources.open(b);
  if(!c->events || !c->sources) throw std::runtime_error("Cannot open corridor_lio diagnostics");
  c->events<<std::setprecision(17)
    <<"event,segment,revision,version,imu_ns,start_ns,commit_ns,mode,zero_visual,regular,echoes,patches,known,weak,confirmed,wx,wy,wz,lambda0,lambda1,lambda2,floor,projected,fallback,attempt_s,attempt_i,ambiguous,rejected,factors,selected,refs,gain_s,gain_i,nis,conflicts,delta,q,visual,rhs,blocks,texture,repeat,solved,blocked,result";
  for(int k=0;k<6;++k) c->events<<",raw"<<k<<",normalized"<<k;
  c->events<<'\n';
  c->sources<<std::setprecision(17)<<"event,reference,source,kind,role,scan_ns,index,stamp_ns,ring,gain,shift,variance\n";
  c->inputs.corridor=true;c->inputs.collect_aux=mode.auxiliary();
  if(mode.mode!="baseline") p_pre->recovery_inputs=&c->inputs;
  if(mode.auxiliary()) p_imu->recovery_echoes=&c->echoes;
  sa_vio->corridor_quality=mode.mode!="shadow" && !mode.zero_visual;
  corridor_=std::move(c);
}

void LIVMapper::prepareCorridor() {
  auto& c=*corridor_;
  auto& scene=voxelmap_manager->corridor_geometry_;
  const auto& m=LidarMeasures.measures.back();
  const int64_t ns=m.image_header_ns+m.image_correction_ns;
  const bool gap=lio_only_event_ || ns<=0 || c.epoch!=c.input_epoch || c.revision!=event_revision_ ||
      p_imu->imu_need_init || (c.started && !c.committed) ||
      (c.last && (uint64_t(ns)<=c.last || ns-c.last>200000000ULL));
  if(gap) {c.reset();scene.reset();}
  c.epoch=c.input_epoch.load();c.revision=event_revision_;
  c.started=ros::SteadyTime::now().toNSec();c.committed=0;
  c.event=ns>0 ? ns : 0;
  c.imu_ns=m.imu_after_end ? m.imu_after_end->header.stamp.toNSec() :
    (m.imu.empty()?0:m.imu.back()->header.stamp.toNSec());
  c.valid=false;c.delta=0.;c.matches={};c.update={};c.frame={};
  c.echoes.clear();c.ordered.clear();
  p_imu->corridor_start_ns=c.last;
  auto& scans=c.inputs.regular;
  for(const auto& id:quality_points_) {
    auto it=scans.find(id.first);
    if(it==scans.end() || id.second>=it->second.size()) {c.ordered.clear();break;}
    c.ordered.emplace_back(id.first,it->second[id.second].second);
  }
  while(!scans.empty()) {
    const auto& old=*scans.begin();
    if(!old.second.empty() && old.first*1e-9+old.second.back().first*.001>=m.lio_time-.001) break;
    scans.erase(scans.begin());
  }
  if(c.mode.auxiliary() && ns>0) {
    if(c.last) c.echoes=c.inputs.takeNs(c.last,ns);
    else c.inputs.takeNs(ns-1,ns);
  }
}
void LIVMapper::gateCorridorVision(InfoForm6& v,double& q) {
  auto& c=*corridor_;
  if(c.mode.zero_visual || (c.mode.mode!="shadow" && (!(q>0.) || !std::isfinite(q) ||
      !v.Lambda.allFinite() || !v.b.allFinite() || v.Lambda.isZero()))) {
    v.Lambda.setZero();v.b.setZero();q=0.;
  }
  if(c.mode.zero_visual) visual_established_=false;
  c.visual=q*v.Lambda.norm();c.rhs=q*v.b.norm();c.quality=q;
  auto& map=*voxelmap_manager;
  c.bootstrap=map.voxel_map_.empty() && map.adaptive_map_->size()==0;
  const bool known=c.event && c.epoch==c.input_epoch && c.revision==event_revision_ &&
    sameSources(c.ordered,*feats_undistort,*feats_down_body,filter_size_surf_min);
  map.corridor_geometry_.begin(c.mode.mode,known);
}
void LIVMapper::solveCorridor() {
  auto& c=*corridor_;
  auto& map=*voxelmap_manager;
  const auto& scene=map.corridor_geometry_.result;
  if(!c.event || !map.lastUpdateSucceeded() || !map.fused_last_.ok ||
     c.epoch!=c.input_epoch || c.revision!=event_revision_ || map.corridor_geometry_.fallback) return;
  if(!c.mode.auxiliary()) {c.valid=true;return;}
  const auto& p=state_propagat;
  c.trial=c.window;
  if(!c.trial.propagate(p.cov,p_imu->recovery_transition,LidarMeasures.last_lio_update_time,2.)) return;
  if(scene.ok && scene.dimension==1 && scene.confirmed && map.fused_last_.supports>=6) {
    c.frame=yh_livo::extractLaser(c.echoes,extR,extT,c.mode.structure(),c.mode.intensity());
    double sigma=std::sqrt(std::max(0.,scene.axis.dot(p.cov.block<3,3>(3,3)*scene.axis)));
    c.matches=yh_livo::matchLaser(c.frame,c.frames,c.trial.clones(),p.rot_end,p.pos_end,
                                   scene.axis,std::clamp(.12+3.*sigma,.12,.5),g_right_invariant_en);
  }
  auto& base=map.state_;
  auto r=c.trial.update(base.cov,base-p,c.matches.factors,scene.projector,true,128,24,g_right_invariant_en);
  if(!r.ok) return;
  if(!r.accepted.empty()) {
    StatesGroup candidate=p;
    candidate+=r.dx; candidate.cov=r.covariance;
    if(!ImuProcess::validState(candidate)) return;
    c.delta=scene.axis.dot(candidate.pos_end-base.pos_end);
    if(c.mode.mode!="shadow") {base=candidate;map.position_last_=base.pos_end;}
  }
  c.update=std::move(r);c.valid=true;
}

// Called after the ordinary version check. The full trial (including consumed
// supports) is disposable until the main estimator has made its one commit.
void LIVMapper::finishCorridor(bool committed) {
  auto& c=*corridor_;
  auto& map=*voxelmap_manager;
  auto& geo=map.corridor_geometry_;
  const auto& g=geo.result;
  if(!committed || c.epoch!=c.input_epoch || c.revision!=event_revision_) {
    c.reset();geo.reset();return;
  }
  const auto& r=c.update;
  if(c.valid && c.mode.auxiliary()) {
    c.window=std::move(c.trial);
    for(auto id:r.accepted) {
      const auto link=c.matches.links.at(id);
      const auto& z=*std::find_if(c.matches.factors.begin(),c.matches.factors.end(),
                                  [id](const auto& item){return item.source==id;});
      auto& a=c.frame.groups.at(link.first);
      auto& b=c.frames.at(z.reference).groups.at(link.second);
      const Eigen::VectorXd h=z.current.rightCols(3)*g.axis;
      const double shift=-h.dot(z.residual)/h.squaredNorm();
      auto consume=[&](yh_livo::LaserGroup& group,const char* role) {
        for(const auto& e:group.samples)
          c.sources<<c.event<<','<<z.reference<<','<<id<<','<<z.kind<<','<<role<<','
                   <<e.scan_ns<<','<<e.index<<','<<e.stamp_ns<<','<<e.ring<<','
                   <<r.contribution.at(id)<<','<<shift<<','<<z.noise(0,0)/h.squaredNorm()<<'\n';
        group={};
      };
      consume(a,"current");consume(b,"history");
    }
    const bool usable=map.fused_last_.supports>=6 && map.fused_last_.observable_rank>=3 &&
      (map.rejection_reason_.empty() || map.rejection_reason_=="unobserved_direction");
    if(usable && std::any_of(c.frame.groups.begin(),c.frame.groups.end(),[](const auto& f){return f.kind;}) &&
       c.window.retain(c.event,_state.rot_end,_state.pos_end,0.,5,false))
      c.frames.emplace(c.event,std::move(c.frame));
    const auto& clones=c.window.clones();
    for(auto it=c.frames.begin();it!=c.frames.end();) {
      if(std::none_of(clones.begin(),clones.end(),[&](const auto& v){return it->first==v.id;}))
        it=c.frames.erase(it);
      else ++it;
    }
  }
  if(c.events.is_open()) {
    const auto& v=sa_vio->localStats();
    const char* result=!map.lastUpdateSucceeded() ? (c.bootstrap?"bootstrap":"prediction_only") :
      !c.valid?"base_fallback":!r.accepted.empty()?"laser":"base";
    c.events<<c.event<<','<<c.segment<<','<<c.revision<<','<<estimate_generation_<<','<<c.imu_ns
      <<','<<c.started<<','<<c.committed<<','<<c.mode.mode<<','<<c.mode.zero_visual
      <<','<<c.ordered.size()<<','<<c.echoes.size()<<','<<g.patches<<','<<g.ok<<','<<g.dimension<<','<<g.confirmed;
    for(int i=0;i<3;++i) c.events<<','<<g.axis[i];
    for(int i=0;i<3;++i) c.events<<','<<g.spectrum[i];
    c.events<<','<<g.floor<<','<<(geo.project() && !geo.control() && !geo.fallback)<<','<<geo.fallback
      <<','<<c.matches.attempts[1]<<','<<c.matches.attempts[2]<<','<<c.matches.ambiguous<<','<<c.matches.rejected
      <<','<<c.matches.factors.size()<<','<<r.accepted.size()<<','<<c.frames.size()
      <<','<<r.structure_gain<<','<<r.intensity_gain<<','<<r.innovation<<','<<r.conflicts<<','<<c.delta
      <<','<<c.quality<<','<<c.visual<<','<<c.rhs<<','<<v.blocks<<','<<v.texture<<','<<v.ambiguous
      <<','<<map.lastUpdateSucceeded()<<','<<map.map_update_blocked_<<','<<result;
    for(int i=0;i<6;++i) c.events<<','<<g.raw[i]<<','<<g.normalized[i];
    c.events<<'\n';
    if(!c.events || !c.sources) throw std::runtime_error("Incomplete corridor evidence");
  }
  if(c.valid) geo.commit();
  else {c.reset();geo.reset();}
  c.last=c.event;
}
