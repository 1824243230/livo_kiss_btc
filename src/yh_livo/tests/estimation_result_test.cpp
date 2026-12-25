#include "recovery_geometry_test.h"
#include "recovery_window_test.h"
void RejectAmbiguousPlaneTracks();
void RecoveryDirectMask();
#include "recovery_inputs_test.h"
#include "mapper_fixture.h"
#include <vikit/pinhole_camera.h>
#include <random>

namespace {
using Matrix6 = Eigen::Matrix<double,6,6>;
using Vector6 = Eigen::Matrix<double,6,1>;

FusedInfo6 fixtureFusion(int surfaces,double scale=1.,bool noisy=false,
                         int copies=1,bool visual=false) {
  std::mt19937 gen(86);
  std::normal_distribution<double> noise(0, .5*M_PI/180.);
  PlaneSupport6 geometry;
  Matrix6 prior=Matrix6::Identity()*.01;
  prior.bottomRightCorner<3,3>()*=scale*scale;
  for(int layer=0;layer<surfaces;++layer)for(int j=0;j<600;++j) {
    int d=2-layer;
    V3D p(0,0,0);
    p[d]=(layer==1 && j%2)?-2.:2.;
    p[(d+1)%3]=((j%30)-14.5)*.31;
    p[(d+2)%3]=((j/30)-9.5)*.31;
    V3D n=V3D::Unit(d);
    if(noisy)for(int k=0;k<3;++k)n[k]+=noise(gen);
    n.normalize();
    Vector6 h; h << (scale*p).cross(n),n;
    for(int i=0;i<copies;++i)
      geometry.add(layer*600+j,p,h,.02*scale,std::pow(.03*scale,2),prior);
  }
  InfoForm6 v;
  if(visual)v.accumulate(Vector6::Unit(3),1000./(scale*scale),.02*scale);
  REQUIRE(geometry.supports()>0);
  return saifObservable(geometry,v,1.,prior,1.,2.*scale);
}
void DirectionalSupport() {
  auto floor=fixtureFusion(1), corridor=fixtureFusion(2), end=fixtureFusion(3);
  REQUIRE(floor.ok && corridor.ok && end.ok);
  REQUIRE(floor.geometric_rank==3);
  REQUIRE(corridor.geometric_rank==5);
  REQUIRE(end.geometric_rank==6);
  const Matrix6 P_inv=100.*Matrix6::Identity();
  auto solve=[&](const FusedInfo6& f){return solveJointUpdate<6>(f,P_inv,Vector6::Zero());};
  auto s=solve(corridor);
  REQUIRE(s.ok && s.K.allFinite());
  REQUIRE(std::abs(s.K(3,3)-.01)<1e-9 && std::abs(s.dx(3))<1e-9);
  REQUIRE(s.K(4,4)<.01 && std::abs(s.dx(4))>.01);
  for(auto f:{end,fixtureFusion(2,1.,false,1,true)}) {
    s=solve(f);
    REQUIRE(s.ok && s.K(3,3)<.01 && std::abs(s.dx(3))>.01);
  }
}
void NormalizedSupportInvariant() {
  auto weak=fixtureFusion(2,1.,true), strong=fixtureFusion(3,1.,true);
  auto dup=fixtureFusion(2,1.,true,4), cm=fixtureFusion(2,100.,true);
  REQUIRE(weak.ok && strong.ok && dup.ok && cm.ok);
  REQUIRE(weak.gate_weights[0]<strong.gate_weights[0]);
  REQUIRE(weak.Lambda_f.isApprox(dup.Lambda_f,1e-6));
  REQUIRE(weak.b_f.isApprox(dup.b_f,1e-6));
  REQUIRE(weak.geometric_rank==cm.geometric_rank);
  for(int k=0;k<6;++k)REQUIRE(std::abs(weak.gate_weights[k]-cm.gate_weights[k])<1e-6);
  Matrix6 D=Matrix6::Identity();
  D.bottomRightCorner<3,3>()*=.01;
  auto a=solveJointUpdate<6>(weak,100.*Matrix6::Identity(),Vector6::Zero());
  auto b=solveJointUpdate<6>(cm,100.*D*D,Vector6::Zero());
  REQUIRE(a.ok && b.ok);
  REQUIRE(a.dx.isApprox(D*b.dx,1e-6));
  REQUIRE(a.K.isApprox(D*b.K*D,1e-6));
}
void LongLeverArmSupport() {
  PlaneSupport6 support;
  const Matrix6 P=.01*Matrix6::Identity();
  // A long lever arm increases rotational information without changing
  // the noise seen by a translation along the corridor.
  for(int i=0;i<1200;++i) {
    const V3D p((i%60-29.5)*1.9,2.,2.);
    const V3D n=V3D::Unit(i<600?1:2);
    Vector6 h; h << p.cross(n),n;
    support.add(i,p,h,0.,.0009,P);
  }
  auto no_end=saifObservable(support,InfoForm6{},0.,P,1.,2.);
  REQUIRE(no_end.ok && no_end.Lambda_f(3,3)<1e-8);
  for(int i=0;i<8;++i) {
    const V3D p(30.,(i%4)-1.5,(i/4)-.5);
    Vector6 h; h << p.cross(V3D::UnitX()),V3D::UnitX();
    support.add(1200+i,p,h,.02,.0009,P);
  }
  auto with_end=saifObservable(support,InfoForm6{},0.,P,1.,2.);
  auto s=solveJointUpdate<6>(with_end,100.*Matrix6::Identity(),Vector6::Zero());
  REQUIRE(s.ok && s.K(3,3)<.001 && s.dx(3)<-.01);
}
void RejectInvalidPriorAndReplayLegacy() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  REQUIRE(!m.config_setting_.observability_en_);
  runVisualUpdate(*mapper);
  auto old=m.state_;
  m.config_setting_.observability_en_=false;
  runVisualUpdate(*mapper);
  REQUIRE(old.pos_end==m.state_.pos_end && old.cov==m.state_.cov);
  m.config_setting_.observability_en_=true;
  mapper->state_propagat.cov(10,10)=-1.;
  runVisualUpdate(*mapper);
  REQUIRE(!m.lastUpdateSucceeded() && m.map_update_blocked_);
  mapper->visual_ready_streak_=1;
  mapper->recovery_scans_.push_back({1000000000,900000000,mapper->event_revision_});
  REQUIRE(!mapper->commitEstimate());
  REQUIRE(mapper->recovery_scans_.empty() && !mapper->visual_ready_streak_);
  REQUIRE(m.rejection_reason_=="invalid_prior");
  mapper->state_propagat=StatesGroup();
  runVisualUpdate(*mapper);
  REQUIRE(m.lastUpdateSucceeded());
  ++mapper->propagation_revision_;
  REQUIRE(!mapper->commitEstimate());
  REQUIRE(m.map_update_blocked_ && m.rejection_reason_=="stale_prediction");
}
void LocalVisualEvidence() {
  vk::PinholeCamera camera(160,120,1.,100,100,80,60);
  StatesGroup state;
  std::vector<pointWithVar> anchors;
  cv::Mat reference(120,160,CV_8UC1);
  for(int v=0;v<120;++v)for(int u=0;u<160;++u)
    reference.at<uchar>(v,u)=30+(u%40)*4+v%16;
  for(int v:{18,38,58,78,98})for(int u:{10,30,50,70,90,110,130,150}) {
    pointWithVar p{};
    p.point_b=p.point_w=V3D((u-80)*.03,(v-60)*.03,3);
    p.normal=V3D::UnitZ();
    p.var=p.body_var=M3D::Identity()*.0001;
    anchors.push_back(p);
  }
  SAVioConfig cfg;
  cfg.local_quality_en=true;
  cfg.dup_t_m=0.;
  cfg.parallax_min_px=0.;
  cfg.point_select_image_grid=true;
  auto run=[&](int copies) {
    SAVioManager vio;
    vio.setCamera(&camera);
    vio.setConfig(cfg);
    vio.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
    for(int k=0;k<copies;++k)vio.advanceWindow(reference,state,anchors,10.+.1*k);
    cv::Mat partial=reference.clone();
    partial.colRange(0,120).setTo(0);
    InfoForm6 valid,lost;double q=0.;
    vio.buildVisualInfoForm(partial,state,valid,q);
    REQUIRE(q>0. && valid.Lambda(3,3)>0.);
    REQUIRE(vio.numRejectedObs()>vio.numValidObs());
    REQUIRE(vio.localStats().blocks>1);
    REQUIRE(vio.localStats().texture>0);
    if(copies>1)REQUIRE(vio.localStats().duplicate>0);
    valid.Lambda*=q;valid.b*=q;
    vio.buildVisualInfoForm(cv::Mat::zeros(120,160,CV_8UC1),state,lost,q);
    REQUIRE(q==0. && lost.Lambda.isZero() && lost.b.isZero());
    auto a=saifObservable(PlaneSupport6{},lost,q,Matrix6::Identity(),1.,2.);
    auto b=saifObservable(PlaneSupport6{},InfoForm6{},0.,Matrix6::Identity(),1.,2.);
    REQUIRE(a.ok && b.ok && a.Lambda_f==b.Lambda_f && a.b_f==b.b_f);
    return valid;
  };
  // Same mean intensity and a reversed gradient. A scalar residual alone
  // can be zero while the projected patch is a different surface.
  SAVioManager mismatched;
  mismatched.setCamera(&camera);
  mismatched.setConfig(cfg);
  mismatched.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  mismatched.advanceWindow(reference,state,anchors,10.);
  cv::Mat wrong=reference.clone();
  for(int v:{18,38,58,78,98})for(int u:{10,30,50,70,90,110,130,150})
    for(int dv=-5;dv<=5;++dv)for(int du=-5;du<=5;++du)
      wrong.at<uchar>(v+dv,u+du)=reference.at<uchar>(v,u)-du;
  double bad_q=0.;
  InfoForm6 bad;
  mismatched.buildVisualInfoForm(wrong,state,bad,bad_q);
  REQUIRE(bad_q==0. && bad.Lambda.isZero() && bad.b.isZero());
  // Keep only one column of genuine matches. The masked patches exceed
  // the absolute gate and cannot count toward the eight-sample minimum.
  wrong.setTo(0);
  reference.colRange(0,20).copyTo(wrong.colRange(0,20));
  auto limited=[&](const cv::Mat& image,bool adaptive) {
    auto noise=cfg;
    noise.adaptive_noise_en=adaptive;
    noise.adaptive_noise_min_sigma=50.;
    SAVioManager vio;
    vio.setConfig(noise);
    vio.setCamera(&camera);
    vio.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
    vio.advanceWindow(reference,state,anchors,10.);
    InfoForm6 info;
    double quality=0.;
    vio.buildVisualInfoForm(image,state,info,quality);
    REQUIRE(quality>0. && info.Lambda.norm()>0.);
    REQUIRE((vio.numValidObs()<8)==(image.data==wrong.data));
    return info;
  };
  REQUIRE(limited(wrong,true).Lambda.isApprox(limited(wrong,false).Lambda));
  REQUIRE(limited(reference,true).Lambda.trace()<limited(reference,false).Lambda.trace());
  auto once=run(1),twice=run(2);
  REQUIRE(once.Lambda.isApprox(twice.Lambda,1e-9));
  REQUIRE(once.b.isApprox(twice.b,1e-9));
  cfg.patch_information_en=true;
  const auto patch=run(1), repeated=run(2);
  REQUIRE(patch.Lambda.isApprox(repeated.Lambda,1e-9));
  REQUIRE(patch.b.isApprox(repeated.b,1e-9));
  REQUIRE(patch.Lambda.isApprox(patch.Lambda.transpose(),1e-9));
  SAVioConfig invalid=cfg;
  invalid.local_quality_en=false;
  bool rejected=false;
  try { mismatched.setConfig(invalid); }
  catch (const std::invalid_argument&) { rejected=true; }
  REQUIRE(rejected && mismatched.getConfig().local_quality_en);
  cfg.plane_patch_warp_en=true;
  const auto warped=run(1), warped_repeat=run(2);
  REQUIRE(warped.Lambda.isApprox(warped_repeat.Lambda,1e-9));
  REQUIRE(warped.b.isApprox(warped_repeat.b,1e-9));
  REQUIRE(warped.Lambda.allFinite() && warped.b.allFinite());
  invalid=cfg;
  invalid.patch_search_px=2;
  rejected=false;
  try { mismatched.setConfig(invalid); }
  catch(const std::invalid_argument&) { rejected=true; }
  REQUIRE(rejected);
  cfg.plane_patch_warp_en=false;
  cfg.patch_information_en=false;

  // Empty sectors must not evict a useful frame, nor may an old frame
  // survive an extended dropout or a camera timestamp rollback.
  cfg.window_size=1;
  cfg.reference_age_s=.5;
  SAVioManager bounded;
  bounded.setCamera(&camera);
  bounded.setConfig(cfg);
  bounded.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  bounded.advanceWindow(reference,state,anchors,10.);
  bounded.advanceWindow(reference,state,{},10.1);
  bounded.advanceWindow(cv::Mat::zeros(reference.size(),CV_8UC1),state,anchors,10.15);
  REQUIRE(bounded.windowSize()==1 && bounded.window().front().t==10.);
  REQUIRE(bounded.buildVisualInfoForm(reference,state,bad,bad_q,10.2));
  REQUIRE(bad_q>0.);
  REQUIRE(!bounded.buildVisualInfoForm(reference,state,bad,bad_q,10.51));
  REQUIRE(!bounded.windowSize() && bad_q==0. && bad.Lambda.isZero());
  bounded.advanceWindow(reference,state,anchors,11.);
  REQUIRE(!bounded.buildVisualInfoForm(reference,state,bad,bad_q,10.9));
  REQUIRE(!bounded.windowSize());

  cfg.dup_t_m=.05;
  bounded.setConfig(cfg);
  bounded.advanceWindow(reference,state,anchors,12.);
  REQUIRE(bounded.buildVisualInfoForm(reference,state,bad,bad_q,12.4));
  bounded.advanceWindow(reference,state,{},12.4);
  REQUIRE(bounded.buildVisualInfoForm(reference,state,bad,bad_q,12.7));
  REQUIRE(bounded.window().front().t==12.); // keep the original pose and timestamp
  REQUIRE(!bounded.buildVisualInfoForm(reference,state,bad,bad_q,12.6));
  REQUIRE(!bounded.windowSize()); // rollback across a suppressed image
  bounded.advanceWindow(reference,state,anchors,13.);
  bounded.advanceWindow(reference,state,anchors,13.4);
  REQUIRE(bounded.window().front().t==13.4); // refresh before unsupported frames expire
  REQUIRE(!bounded.buildVisualInfoForm(reference,state,bad,bad_q,14.));

  auto tracker=makeTestMapper();
  auto& manager=*tracker->voxelmap_manager;
  manager.config_setting_.observability_en_=true;
  runVisualUpdate(*tracker);
  REQUIRE(manager.lastUpdateSucceeded());
  tracker->sa_vio_cfg=cfg;
  tracker->sa_vio=std::make_shared<SAVioManager>();
  tracker->sa_vio->setCamera(&camera);
  tracker->sa_vio->setConfig(cfg);
  tracker->sa_vio->setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  tracker->sa_vio->advanceWindow(reference,state,anchors,15.);
  REQUIRE(tracker->sa_vio->buildVisualInfoForm(reference,state,bad,bad_q,15.1));
  REQUIRE(tracker->sa_vio->localStats().blocks>=3);
  tracker->updateVisualTracking(1.,15.1); // visual-only update
  REQUIRE(!tracker->visual_established_ && !tracker->visual_ready_streak_);
  manager.fused_last_.geometric_rank=manager.fused_last_.observable_rank=6;
  manager.fused_last_.supports=10;
  tracker->updateVisualTracking(.2,15.2);
  tracker->updateVisualTracking(0.,15.3);
  tracker->updateVisualTracking(.2,15.4);
  REQUIRE(!tracker->visual_established_);
  tracker->updateVisualTracking(.2,15.5);
  REQUIRE(tracker->visual_established_);
}
void PhotometricBaMatchesByTime() {
  vk::PinholeCamera camera(160,120,1.,100,100,80,60);
  auto mapper=makeTestMapper();
  mapper->sa_vio=std::make_shared<SAVioManager>();
  auto& vio=*mapper->sa_vio;
  SAVioConfig cfg;
  cfg.dup_t_m=0.;
  cfg.parallax_min_px=0.;
  vio.setConfig(cfg);
  vio.setCamera(&camera);
  vio.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  cv::Mat image(120,160,CV_8UC1);
  for(int u=0;u<image.cols;++u) image.col(u).setTo(u);
  pointWithVar anchor{};
  anchor.point_b=anchor.point_w=V3D(0.,0.,3.);
  anchor.normal=V3D::UnitZ();
  anchor.var=anchor.body_var=M3D::Identity()*.0001;
  for(double t:{9.,10.}) vio.advanceWindow(image,mapper->_state,{anchor},t);
  REQUIRE(vio.windowSize()==2 && !vio.window().back().obs.empty());

  // Equal window sizes, but only the first BA pose has a matching image.
  // That image has zero photometric residual. Only the second pose should
  // receive the full 1 cm correction from its frozen prior.
  mapper->sa_ba_photometric_en_=true;
  mapper->sa_ba_iters_=1;
  mapper->sa_ba_anchor_weight_=100.;
  mapper->sa_ba_odom_weight_=1.;
  mapper->sa_ba_visual_weight_=1.;
  for(double t:{10.,11.}) {
    LIVMapper::BaFrame frame;
    frame.t=t;
    frame.info=testVisualInformation();
    frame.info.b(3)=1.;
    frame.has_vis=true;
    frame.q=1.;
    mapper->ba_window_.push_back(frame);
  }
  mapper->ba_rel0_.emplace_back(M3D::Identity(),V3D::Zero());
  REQUIRE(mapper->baRun());
  REQUIRE(mapper->ba_window_.front().p.norm()<.001);
  REQUIRE(std::abs(mapper->ba_window_.back().p.x()-.01)<.001);
  ColorFrameSnapshot snapshot;
  mapper->sa_ba_en_=mapper->ba_ok_=true;
  snapshot.cloud_time=10.5;
  REQUIRE(!mapper->applyBaColorPose(snapshot));
  REQUIRE(snapshot.world_point_pose.pos_end.isZero());
  snapshot.cloud_time=11.;
  REQUIRE(mapper->applyBaColorPose(snapshot));
  REQUIRE(snapshot.world_point_pose.pos_end==mapper->ba_window_.back().p);
  REQUIRE(snapshot.camera_projection_pose.pos_end==mapper->ba_window_.back().p);

  // At the default parallax threshold the matching image has no usable
  // residuals. Its frozen prior and the equally weighted anchor share the
  // first pose correction, while the second still takes approximately 1 cm.
  cfg.parallax_min_px=SAVioConfig{}.parallax_min_px;
  vio.setConfig(cfg);
  for(auto& frame:mapper->ba_window_) {
    frame.R=frame.R0;
    frame.p=frame.p0;
  }
  REQUIRE(mapper->baRun());
  REQUIRE(std::abs(mapper->ba_window_.front().p.x()-.005)<.0001);
  REQUIRE(std::abs(mapper->ba_window_.back().p.x()-.01)<.0001);
  // With only a frozen visual prior left, repeated solves must not reapply
  // its original increment to the same pose.
  mapper->sa_ba_anchor_weight_=0.;
  mapper->sa_ba_iters_=5;
  REQUIRE(mapper->baRun());
  REQUIRE(mapper->baRun());
  for (const auto& frame:mapper->ba_window_)
    REQUIRE(std::abs(frame.p.x()-.01)<1e-6);
}
void ForcedLioDegeneracyGuard() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  auto& cfg=m.config_setting_;
  cfg.degenerate_guard_en_=true;
  cfg.degenerate_guard_warmup_frames_=0;
  cfg.degenerate_trigger_frames_=2;
  cfg.baseline_lio_association_en_=true;
  // One valid plane match gives a solvable update and one low-support signal.
  std::vector<V3D> plane;
  for(int i=1;i<=3;++i) for(int j=1;j<=3;++j) plane.emplace_back(.125*i,.125*j,1.25);
  m.loadPriorMap(plane,.01);
  PointType p{};
  p.x=p.y=.25f; p.z=1.25f;
  m.feats_down_body_->push_back(p);
  const auto visual=testVisualInformation();
  auto run=[&](bool force,const InfoForm6* camera,double q,double speed,bool guarded,bool ready=true) {
    m.resetTracking();
    m.feats_down_size_=1;
    cfg.force_lio_only_en_=force;
    mapper->state_propagat.vel_end.x()=speed;
    for(int frame=1;frame<=2;++frame) {
      m.JointStateEstimation(mapper->state_propagat,camera,q,ready);
      REQUIRE(m.effct_feat_num_==1 && m.lastUpdateSucceeded());
      const bool active=guarded && frame==2;
      REQUIRE(m.degenerate_guard_active_==active && m.map_update_blocked_==active);
      REQUIRE(active ? m.last_lidar_info_scale_<1. : m.last_lidar_info_scale_==1.);
    }
    return m.fused_last_.Lambda_f;
  };
  for(bool directional:{false,true}) {
    cfg.observability_en_=directional;
    const auto lidar=run(false,nullptr,0.,0.,false);
    for(double q:{0.,1.}) REQUIRE(run(true,&visual,q,0.,false).isApprox(lidar));
    // Sparse but valid startup tracks contribute to the solve. Only a
    // previously established camera counts towards a dropout decision.
    const auto early=run(false,&visual,.01,0.,false,false);
    REQUIRE(!early.isApprox(lidar));
    run(false,&visual,.01,0.,true);
    run(false,&visual,0.,0.,true); // Genuine visual failure still counts in LIVO.
    run(true,&visual,1.,cfg.degenerate_velocity_warn_+1.,true);
  }
}
void configureOrderedSearch(VoxelMapManager& m) {
  auto& cfg=m.config_setting_;
  cfg.adaptive_support_en_=cfg.adaptive_voxel_en_=false;
  cfg.baseline_lio_association_en_=cfg.ordered_neighbors_en_=true;
  cfg.max_voxel_size_=.5;
  cfg.neighbor_radius_ratio_=.25;
  cfg.layer_init_num_[0]=8; // Fit all nine points of each patch together.
  cfg.sigma_num_=3.;
  cfg.dept_err_=.02;
}
void IndependentLidarGate() {
  // Symmetric lever arms give 2*I before whitening and guard scaling.
  Matrix6 P=.25*Matrix6::Identity();
  P(3,3)=.002;
  PlaneSupport6 geometry;
  size_t source=0;
  for(int axis=0;axis<3;++axis) for(double sign:{-1.,1.}) {
    const V3D n=V3D::Unit(axis);
    const V3D p=2.*n+sign*V3D::Unit((axis+1)%3);
    Vector6 h;
    h << p.cross(n),n;
    REQUIRE(geometry.add(source++,p,h,0.,1.,P));
  }
  // An oblique visual constraint hides the weak translation both in the
  // joint spectrum and on the diagonal of the projected laser matrix.
  InfoForm6 visual;
  Vector6 h=Vector6::Zero();
  h[3]=.5/std::sqrt(P(3,3));
  h[4]=.25/std::sqrt(P(4,4));
  visual.accumulate(h,1.,0.);
  const auto fused=saifObservable(geometry,visual,1.,P,1.,2.,.25);
  REQUIRE(fused.ok && fused.geometric_rank==6 && fused.observable_rank==6);
  REQUIRE(fused.gate_weights.front()>.15 && fused.lidar_gain.minCoeff()>.15*.15);
  REQUIRE(std::abs(fused.minimumLidarGate(1.)-std::sqrt(.001))<1e-10);
  const auto laser=saifObservable(geometry,visual,0.,P,4.,2.,.25);
  REQUIRE(laser.ok && std::abs(laser.minimumLidarGate(4.)-laser.gate_weights.front())<1e-10);
}
void IndependentScanRecovery() {
  auto mapper=makeTestMapper();
  mapper->slam_mode_=LIVO;
  mapper->LidarMeasures.lio_vio_flg=VIO;
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  m.loadPriorMap({V3D(.2,.2,1.)},.01);
  m.fixed_map_=false;
  m.config_setting_.observability_en_=true;
  m.config_setting_.degenerate_guard_en_=true;
  mapper->state_propagat.cov*=.001;
  runVisualUpdate(*mapper);
  REQUIRE(m.lastUpdateSucceeded());
  m.degenerate_guard_active_=true;
  m.fused_last_.geometric_rank=m.fused_last_.observable_rank=6;
  m.fused_last_.supports=10;
  m.fused_last_.mean_innovation=.5;
  m.fused_last_.gate_weights.assign(6,.15);
  m.fused_last_.whitened_lidar=.0225*Matrix6::Identity();
  m.feats_down_size_=100;
  m.effct_feat_num_=30;
  auto observe=[&](double t,std::vector<int64_t> ids, bool schedule=true) {
    m.map_update_blocked_=true;
    m.rejection_reason_.clear();
    mapper->LidarMeasures.last_lio_update_time=t;
    mapper->contributing_scans_=std::move(ids);
    mapper->admitFrame(schedule);
    REQUIRE(m.degenerate_guard_active_);
    return !m.map_update_blocked_;
  };
  REQUIRE(!observe(9.8,{8}) && !observe(9.9,{9})); // disabled
  mapper->scan_recovery_min_gate_=.10;
  REQUIRE(!observe(10.,{10,11}));
  REQUIRE(!observe(10.025,{11}) && !observe(10.05,{11,12}));
  m.fused_last_.geometric_rank=5;
  REQUIRE(!observe(10.075,{12}));
  m.fused_last_.geometric_rank=6;
  REQUIRE(observe(10.10,{12}));
  REQUIRE(!observe(10.125,{12}));
  REQUIRE(!observe(10.20,{13},false) && m.rejection_reason_=="insertion_schedule");
  REQUIRE(observe(10.225,{13}));
  REQUIRE(!observe(10.25,{13})); // the actual insertion consumed scan 12
  REQUIRE(!observe(10.50,{14})); // old evidence expired
  ++mapper->event_revision_;
  REQUIRE(!observe(10.55,{15}));
  m.fused_last_.mean_innovation=2.;
  REQUIRE(!observe(10.60,{16}));
  m.fused_last_.mean_innovation=.2;
  m.state_.cov(3,3)=1.;
  REQUIRE(!observe(10.65,{17}));
  m.state_.cov(3,3)=1e-5;
  REQUIRE(!observe(10.70,{18}));
  REQUIRE(observe(10.80,{19}));
  m.fused_last_.gate_weights.front()=.01;
  mapper->weak_since_=10.;
  REQUIRE(!observe(10.90,{20}) && m.rejection_reason_=="degenerate_guard");
  m.fused_last_.gate_weights.front()=.15;
  mapper->lio_only_event_=true;
  REQUIRE(!observe(11.,{21}));
  mapper->lio_only_event_=false;
  REQUIRE(!observe(11.025,{22}));
  REQUIRE(!observe(11.05,{}));
  REQUIRE(!observe(11.075,{23}));
  REQUIRE(!observe(11.10,{25,24}));
  REQUIRE(!observe(11.125,{26}));
  REQUIRE(observe(11.15,{27}));
  m.fused_last_.whitened_lidar(3,3)=.001;
  REQUIRE(!observe(11.175,{28}) && m.rejection_reason_=="degenerate_guard");
  m.fused_last_.whitened_lidar(3,3)=.0225;
  // Exact exposure times at the 200 ms boundary survive epoch rounding.
  mapper->LidarMeasures.measures.emplace_back();
  auto& exposure=mapper->LidarMeasures.measures.back().image_header_ns;
  exposure=1649856241000000000LL;
  REQUIRE(!observe(1649856241.,{29}));
  exposure+=200000000;
  REQUIRE(observe(1649856241.2,{30}));
  exposure+=200000001;
  REQUIRE(!observe(1649856241.4,{31}));
  exposure+=25000000;
  m.config_setting_.force_lio_only_en_=true;
  REQUIRE(!observe(1649856241.425,{32}) && m.rejection_reason_=="degenerate_guard");
}
void appendPatch(std::vector<V3D>& map,double x,double y,double z) {
  for(int i=0;i<3;++i) for(int j=0;j<3;++j)
    map.emplace_back(x+i*.1875,y+j*.1875,z);
}
pointWithVar queryPoint(double x,double y,double z) {
  pointWithVar p;
  p.point_w=p.point_b=V3D(x,y,z);
  p.var=p.body_var=p.var_nostate=M3D::Identity()*.0001;
  return p;
}
void OrderedNeighborBoundaries() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  for(double x:{-.5,.5}) {
    std::vector<V3D> map;
    appendPatch(map,x,0.,1.25);
    m.loadPriorMap(map,.001);
    // Points exactly on a negative face belong to the cell on its right.
    REQUIRE(m.voxel_map_.size()==1);
    REQUIRE(m.voxel_map_.count(VOXEL_LOCATION(x<0?-1:1,0,2))==1);
    std::vector<pointWithVar> points{
        queryPoint(x,.1875,1.25),
        queryPoint(x-.01,.1875,1.25),
        queryPoint(x+.51,.1875,1.25),
        queryPoint(x-.15,.1875,1.25),  // Outside the 0.125 m search radius.
        queryPoint(x-.01,.1875,1.35),  // Fails the normal-distance gate.
        queryPoint(x+.61,.46,1.25)};   // Outside the plane's tangent support.
    m.BuildResidualListOMP(points,m.ptpl_list_);
    REQUIRE(m.ptpl_list_.size()==3 && m.plane_cache_.size()==points.size());
    for(size_t i=0;i<points.size();++i) REQUIRE(m.plane_cache_[i].valid==(i<3));
  }
}
void OrderedNeighborLikelihood() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  std::vector<V3D> map;
  appendPatch(map,.5,.5,1.25);
  m.loadPriorMap(map,.001);
  // Both faces are close enough, but only the first point reaches the diagonal cell.
  std::vector<pointWithVar> points{queryPoint(.46,.46,1.25),queryPoint(.4,.4,1.25)};
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.ptpl_list_.size()==1 && m.plane_cache_[0].valid && !m.plane_cache_[1].valid);

  map.clear();
  appendPatch(map,.5,0.,1.265625);
  appendPatch(map,0.,.5,1.25);
  m.loadPriorMap(map,.001);
  points={queryPoint(.49,.46,1.25)};
  m.BuildResidualListOMP(points,m.ptpl_list_);
  // The nearer x cell passes the gate, but the y cell has the better residual.
  REQUIRE(m.ptpl_list_.size()==1 && m.plane_cache_[0].valid);
  REQUIRE(m.plane_cache_[0].center.y()>.5);
  REQUIRE(std::abs(m.ptpl_list_[0].dis_to_plane_)<1e-8);
}
void BatchParameterBounds() {
  ros::NodeHandle params("~batch_config");
  VoxelMapConfig config{};
  loadVoxelConfig(params,config);
  const auto invalid = [&](const std::string& name, auto value) {
    params.setParam("lio/"+name,value);
    bool caught=false;
    try { loadVoxelConfig(params,config); }
    catch(const std::invalid_argument&) { caught=true; }
    params.deleteParam("lio/"+name);
    REQUIRE(caught);
  };
  invalid("max_iterations",0);
  invalid("parallel_min_points",0);
  invalid("parallel_full_points",16);
  invalid("batch_min_ms",20.);
  invalid("batch_max_ms",0.);
  invalid("batch_min_supports",-1);
  invalid("batch_max_translation_m",0.);
  invalid("batch_max_rotation_rad",0.);
  invalid("query_cache_en",true);
  invalid("batch_weak_weight",1.1);
  invalid("batch_weak_weight",0.);
  invalid("sparse_plane_en",true);
  invalid("adaptive_batches_en",true); // requires directional fusion
}
void BatchAssociationEquivalence() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  std::vector<V3D> map;
  appendPatch(map,.5,0.,1.25);
  m.loadPriorMap(map,.001);
  std::vector<pointWithVar> points;
  for(int i=0;i<256;++i)
    points.push_back(queryPoint(i%3==0 ? -.4 : .49,.1875,1.25));
  m.BuildResidualListOMP(points,m.ptpl_list_);
  const auto expected=m.ptpl_list_;
  REQUIRE(expected.size()==170);
  auto& cfg=m.config_setting_;
  cfg.dynamic_parallel_en_=cfg.query_cache_en_=cfg.reuse_workspace_en_=true;
  cfg.parallel_min_points_=32;
  cfg.parallel_full_points_=256;
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.batch_stats_.workers==MP_PROC_NUM);
  REQUIRE(m.batch_stats_.cache_hits>0);
  REQUIRE(m.ptpl_list_.size()==expected.size());
  for(size_t i=0;i<expected.size();++i) {
    REQUIRE(m.ptpl_list_[i].point_w_==expected[i].point_w_);
    REQUIRE(m.ptpl_list_[i].normal_==expected[i].normal_);
    REQUIRE(m.ptpl_list_[i].plane_var_==expected[i].plane_var_);
  }
  std::vector<uint8_t> refresh(points.size(),0);
  refresh[0]=refresh[1]=1;
  points[0]=queryPoint(.625,.1875,1.25);
  points[1]=queryPoint(-.4,.1875,1.25);
  m.BuildResidualListOMP(points,m.ptpl_list_,&refresh);
  REQUIRE(m.batch_stats_.workers==1);
  REQUIRE(m.ptpl_list_.size()==expected.size());
  REQUIRE(m.plane_cache_[0].valid && !m.plane_cache_[1].valid);
  REQUIRE(m.ptpl_list_.front().point_w_==points[0].point_w);
  // A cached hit must not outlive a map replacement, even for the same key.
  map.clear();
  appendPatch(map,.5,0.,1.4375);
  m.loadPriorMap(map,.001);
  points.resize(32);
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.batch_stats_.workers==std::min(2,MP_PROC_NUM));
  REQUIRE(m.ptpl_list_.empty());
  points.clear();
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.plane_cache_.empty() && m.ptpl_list_.empty());
}
void BatchJointUpdate() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  m.config_setting_.observability_en_=true;
  m.config_setting_.max_iterations_=1;
  std::vector<V3D> map;
  for(int j=0;j<4;++j) for(int i=0;i<4;++i) {
    appendPatch(map,.5*i,.5*j,1.25);
    PointType p{};
    p.x=.1875f+.5f*i; p.y=.1875f+.5f*j; p.z=1.25f;
    p.curvature=(i==0 && j==0)?20.f:1.f;
    m.feats_down_body_->push_back(p);
  }
  m.loadPriorMap(map,.001);
  m.feats_down_size_=16;
  auto prior=mapper->state_propagat;
  auto visual=testVisualInformation();
  m.JointStateEstimation(prior,&visual,1.);
  const auto original=m.lidar_information_last_;
  REQUIRE(m.effct_feat_num_==16);
  m.config_setting_.adaptive_batches_en_=true;
  m.config_setting_.batch_weak_weight_=1.;
  m.JointStateEstimation(prior,&visual,1.);
  REQUIRE(m.batch_stats_.windows==2 && m.batch_stats_.weak==1);
  REQUIRE(m.lidar_information_last_==original && m.fused_last_.supports==16);
  m.config_setting_.batch_weak_weight_=.5;
  m.JointStateEstimation(prior,&visual,1.);
  REQUIRE(m.batch_stats_.weighted==1 && m.fused_last_.supports==16);
  REQUIRE(m.lidar_information_last_.trace()<original.trace());
  REQUIRE(m.effct_feat_num_==16);
  m.JointStateEstimation(prior,&visual,1.,true,true);
  REQUIRE(m.batch_stats_.windows==0 && m.lidar_information_last_==original);
  m.config_setting_.reuse_workspace_en_=true;
  prior.cov(0,0)=-1.;
  m.JointStateEstimation(prior,&visual,1.);
  REQUIRE(!m.lastUpdateSucceeded() && m.batch_stats_.windows==0);
  REQUIRE(m.ptpl_list_.empty());
  for(const auto& cp:m.plane_cache_) REQUIRE(!cp.valid);
}
void SparseFallback() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  m.config_setting_.observability_en_=true;
  m.loadPriorMap({{.10,.10,1.25},{.40,.10,1.25},{.25,.40,1.25}},.001);
  std::vector<pointWithVar> points;
  for(int i=-1;i<=1;++i) for(int j=-1;j<=1;++j)
    points.push_back(queryPoint(.25+i*.08,.25+j*.08,1.26));
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.ptpl_list_.empty());
  m.config_setting_.sparse_plane_en_=true;
  m.BuildResidualListOMP(points,m.ptpl_list_,nullptr,false);
  REQUIRE(m.ptpl_list_.empty());
  m.BuildResidualListOMP(points,m.ptpl_list_);
  REQUIRE(m.ptpl_list_.size()==points.size() && m.batch_stats_.sparse==points.size());
  for(const auto& p:m.ptpl_list_) REQUIRE(std::abs(std::abs(p.dis_to_plane_)-.01)<1e-6);
}
void BatchWeightOnlyChangesInformation() {
  PlaneSupport6 base,soft,cauchy;
  const Vector6 h=Vector6::Unit(3);
  const Matrix6 prior=Matrix6::Identity()*.01;
  REQUIRE(base.add(0,V3D::Zero(),h,.1,.01,prior));
  REQUIRE(soft.add(0,V3D::Zero(),h,.1,.01,prior,9.,.5));
  REQUIRE(!soft.add(0,V3D::Zero(),h,.1,.01,prior,9.,.5));
  REQUIRE(!soft.add(1,V3D::Zero(),h,1.,.01,prior,9.,.5));
  REQUIRE(!soft.add(2,V3D::Zero(),h,.1,.01,prior,9.,-1.));
  REQUIRE(soft.meanInnovation()==base.meanInnovation());
  double var;
  REQUIRE(soft.combined(var).Lambda.isApprox(.5*base.combined(var).Lambda));
  REQUIRE(soft.combined(var).b.isApprox(.5*base.combined(var).b));
  REQUIRE(cauchy.add(0,V3D::Zero(),h,.1,.01,prior,9.,1.,2.));
  REQUIRE(cauchy.combined(var).Lambda.isApprox(base.combined(var).Lambda/(1.+.5/4.)));
  REQUIRE(!cauchy.add(1,V3D::Zero(),h,.5,.01,prior,9.,1.,2.));
}
void CompactPlaneSupport() {
  PlaneSupport6 base,compact(500);
  Matrix6 marginal=Matrix6::Identity()*.002;
  std::mt19937 gen(331);
  std::uniform_real_distribution<double> unit(-1.,1.);
  for(int i=0;i<506;++i) {
    V3D p(unit(gen),unit(gen),unit(gen));
    V3D n=V3D::Unit(i%3);
    if(i%2) n=-n;
    Vector6 h; h << p.cross(n),n;
    const double r=unit(gen)*.08;
    const size_t source=i%7==0 ? 1 : i;
    REQUIRE(base.add(source,p,h,r,.003,marginal)==compact.add(source,p,h,r,.003,marginal));
    if(i%50==0 || i==505) {
      double a,b;
      const auto expected=base.combined(a),result=compact.combined(b);
      REQUIRE(base.supports()==compact.supports());
      REQUIRE(base.meanInnovation()==compact.meanInnovation());
      REQUIRE(expected.Lambda==result.Lambda && expected.b==result.b && a==b);
      REQUIRE(result.Lambda==compact.combined(b).Lambda);
    }
  }
  REQUIRE(compact.supports()>80);
  auto a=saifObservable(base,InfoForm6{},0.,marginal,1.,2.);
  auto b=saifObservable(compact,InfoForm6{},0.,marginal,1.,2.);
  REQUIRE(a.ok && b.ok && a.Lambda_f==b.Lambda_f && a.b_f==b.b_f);
}
void BootstrapPreservesAssociation() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  m.config_setting_.selective_reassoc_en_=true;
  m.config_setting_.max_iterations_=4;
  auto prior=mapper->state_propagat;
  prior.cov.topLeftCorner<6,6>()*=.001;
  REQUIRE(!m.refinementReady(prior));
  std::vector<V3D> map;
  appendPatch(map,.5,0.,1.25);
  m.loadPriorMap(map,.001);
  m.fixed_map_=false;
  REQUIRE(m.refinementReady(prior));
  REQUIRE(!m.refinementReady(mapper->state_propagat));
  PointType p{};
  p.x=.49f; p.y=.1875f; p.z=1.25f;
  m.feats_down_body_->push_back(p);
  m.feats_down_size_=1;
  // A provisional map may contain a nearby plane but has no committed
  // geometry yet. Neither expansion nor a second search may use it.
  auto visual=testVisualInformation();
  visual.Lambda*=1e6;
  visual.b(3)=.05*visual.Lambda(3,3);
  m.JointStateEstimation(prior,&visual,1.,false,true);
  REQUIRE(!m.plane_cache_[0].valid && m.reassociated_points_==0);
  m.JointStateEstimation(prior,&visual,1.,false);
  REQUIRE(m.plane_cache_[0].valid && m.reassociated_points_==0);
  m.JointStateEstimation(prior,&visual,.01,true);
  REQUIRE(m.plane_cache_[0].valid && m.reassociated_points_==0);
  m.JointStateEstimation(prior,&visual,.13,true);
  REQUIRE(m.plane_cache_[0].valid && m.reassociated_points_==0);
  m.JointStateEstimation(prior,&visual,1.);
  REQUIRE(m.plane_cache_[0].valid && m.reassociated_points_==1);
}
void SelectiveReassociation() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  configureOrderedSearch(m);
  std::vector<V3D> map;
  appendPatch(map,.5,0.,1.25);
  m.loadPriorMap(map,.001);
  // A 5 cm correction brings a miss into range, moves a match across the
  // cell boundary and leaves the last correspondence in its original cell.
  for(float x:{.35f,.48f,.67f}) {
    PointType p{};
    p.x=x; p.y=.1875f; p.z=1.25f;
    m.feats_down_body_->push_back(p);
  }
  m.feats_down_size_=3;
  auto run=[&](bool selective,int iterations,double shift,int refreshed,bool recovered) {
    m.config_setting_.selective_reassoc_en_=selective;
    m.config_setting_.max_iterations_=iterations;
    auto visual=testVisualInformation();
    visual.b(3)=200.*shift; // Both the prior and visual x information are 100.
    m.JointStateEstimation(mapper->state_propagat,&visual,1.);
    REQUIRE(m.lastUpdateSucceeded() && std::abs(m.state_.pos_end.x()-shift)<1e-6);
    REQUIRE(m.reassociated_points_==refreshed);
    REQUIRE(m.effct_feat_num_==(recovered?3:2));
    REQUIRE(m.ptpl_list_.size()==size_t(m.effct_feat_num_));
    REQUIRE(std::abs(m.ptpl_list_.back().point_b_.x()-.67)<1e-6);
    REQUIRE(m.plane_cache_[0].valid==recovered);
    REQUIRE(m.plane_cache_[1].valid && m.plane_cache_[2].valid);
    for(const auto& plane:m.plane_cache_) if(plane.valid) REQUIRE(plane.sigma2>0.);
  };
  for(bool directional:{false,true}) {
    m.config_setting_.observability_en_=directional;
    run(false,5,.05,0,false);
    run(true,1,.05,0,false);
    run(true,5,.05,2,true);
    run(true,5,.002,0,false);
  }

  // A normal displacement within one root cell invalidates the old plane.
  // The adjacent patch becomes the only consistent association.
  appendPatch(map,0.,0.,1.09375);
  m.loadPriorMap(map,.001);
  PointType p{};
  p.x=.48f; p.y=.1875f; p.z=1.09375f;
  m.feats_down_body_->clear();
  m.feats_down_body_->push_back(p);
  m.feats_down_size_=1;
  mapper->state_propagat.cov.topLeftCorner<6,6>()*=.01;
  auto visual=testVisualInformation();
  visual.Lambda*=1e6;
  visual.b(5)=visual.Lambda(5,5)*.15625;
  for(bool selective:{false,true}) {
    m.config_setting_.selective_reassoc_en_=selective;
    m.JointStateEstimation(mapper->state_propagat,&visual,1.);
    REQUIRE(m.lastUpdateSucceeded() && m.plane_cache_[0].valid);
    REQUIRE(m.reassociated_points_==(selective?1:0));
    REQUIRE(m.effct_feat_num_==(selective?1:0));
    REQUIRE((m.plane_cache_[0].center.x()>.5)==selective);
  }
}
void fusionFailure() {
  auto mapper=makeTestMapper();
  mapper->state_propagat.cov.setZero();
  runVisualUpdate(*mapper);
  REQUIRE(mapper->voxelmap_manager->fused_last_.ok);
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void noUpdateAndReset() {
  auto mapper=makeTestMapper();runVisualUpdate(*mapper);
  REQUIRE(mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->resetTracking();
  REQUIRE(!mapper->getTrackingQuality(false).solved);
  runVisualUpdate(*mapper);REQUIRE(mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->config_setting_.max_iterations_=0;
  runVisualUpdate(*mapper);
  REQUIRE(!mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->resetTracking();
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void legacyFailure() {
  auto mapper=makeTestMapper();
  mapper->baseline_lio_state_estimation_=true;
  mapper->voxelmap_manager->StateEstimation(mapper->state_propagat);
  mapper->_state=mapper->voxelmap_manager->state_;
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void finiteLimit() {
  auto mapper=makeTestMapper();
  mapper->voxelmap_manager->config_setting_.max_iterations_=1;
  runVisualUpdate(*mapper);
  REQUIRE(mapper->getTrackingQuality(false).solved);
  REQUIRE(mapper->getTrackingQuality(false).finite);
}
void laterFailure() {
  // A finite first update amplifies the frozen information vector beyond the
  // double range on rebase. This exercises a later failure without a mock solver.
  for(int iterations:{1,2}) {
    auto mapper=makeTestMapper();
    mapper->voxelmap_manager->config_setting_.max_iterations_=iterations;
    mapper->state_propagat.cov=MD(DIM_STATE,DIM_STATE)::Identity()*(-1./101.);
    auto visual=testVisualInformation();visual.b(3)=2e306;
    mapper->voxelmap_manager->JointStateEstimation(mapper->state_propagat,&visual,1.);
    REQUIRE(mapper->voxelmap_manager->state_.pos_end.allFinite());
    REQUIRE(mapper->voxelmap_manager->lastUpdateSucceeded()==(iterations==1));
  }
}
void healthyLegacy() {
  auto mapper=makeTestMapper();
  std::vector<V3D> map;
  for(int i=-30;i<=30;++i)for(int j=-30;j<=30;++j)map.emplace_back(i*.05,j*.05,1.);
  auto& manager=*mapper->voxelmap_manager;
  manager.loadPriorMap(map,.01);
  for(int i=-10;i<=10;++i)for(int j=-10;j<=10;++j) {
    PointType p;p.x=i*.1f;p.y=j*.1f;p.z=1.;mapper->feats_down_body->push_back(p);
  }
  manager.feats_down_size_=mapper->feats_down_size=mapper->feats_down_body->size();
  manager.StateEstimation(mapper->state_propagat);mapper->_state=manager.state_;
  REQUIRE(manager.effct_feat_num_>0);
  REQUIRE(manager.lastUpdateSucceeded());
  REQUIRE(mapper->getTrackingQuality(false).solved);
  REQUIRE(mapper->getTrackingQuality(false).finite);
  REQUIRE(std::isfinite(mapper->getTrackingQuality(false).raw_rms));
  mapper->state_propagat.cov(0,0)=std::numeric_limits<double>::quiet_NaN();
  manager.StateEstimation(mapper->state_propagat);
  REQUIRE(!manager.lastUpdateSucceeded());
}
}
#include "corridor_geometry_test.h"
#include "corridor_visual_test.h"
void MetricStructure();
void AmbiguousStructure();
void RepeatableIntensity();
void IntensityNullControls();
int main(int argc,char** argv) {
  ros::init(argc,argv,"estimation_result_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"MetricStructure",MetricStructure},
    {"AmbiguousStructure",AmbiguousStructure},
    {"RepeatableIntensity",RepeatableIntensity},
    {"IntensityNullControls",IntensityNullControls},
    {"DarkTextureFallback",DarkTextureFallback},
    {"IndependentLaserSources",IndependentLaserSources},{"LaserWindowPosterior",LaserWindowPosterior},
    {"SceneAxesIndependent",SceneAxesIndependent},
    {"StableAxesAndRelease",StableAxesAndRelease},
    {"ProjectedLaserOnly",ProjectedLaserOnly},
    {"ProjectedNoiseAndResidual",ProjectedNoiseAndResidual},

    {"MarginalGainEndWall",MarginalGainEndWall},{"WeakSubspaceInvariance",WeakSubspaceInvariance},
    {"RejectAmbiguousPlaneTracks",RejectAmbiguousPlaneTracks},{"RecoveryDirectMask",RecoveryDirectMask},
    {"RetainComplementaryClones",RetainComplementaryClones},{"RecoveryAtomicUpdate",RecoveryAtomicUpdate},
    {"UniqueEvidenceAcrossFrames",UniqueEvidenceAcrossFrames},
    {"LocalVisualEvidence",LocalVisualEvidence},
    {"PhotometricBaMatchesByTime",PhotometricBaMatchesByTime},
    {"ForcedLioDegeneracyGuard",ForcedLioDegeneracyGuard},
    {"IndependentLidarGate",IndependentLidarGate},
    {"IndependentScanRecovery",IndependentScanRecovery},
    {"OrderedNeighborBoundaries",OrderedNeighborBoundaries},
    {"OrderedNeighborLikelihood",OrderedNeighborLikelihood},
    {"BatchParameterBounds",BatchParameterBounds},
    {"BatchAssociationEquivalence",BatchAssociationEquivalence},
    {"BatchJointUpdate",BatchJointUpdate},
    {"BatchWeightOnlyChangesInformation",BatchWeightOnlyChangesInformation},
    {"CompactPlaneSupport",CompactPlaneSupport},
    {"SparseFallback",SparseFallback},
    {"BootstrapPreservesAssociation",BootstrapPreservesAssociation},
    {"SelectiveReassociation",SelectiveReassociation},
    {"DirectionalSupport",DirectionalSupport},
    {"LongLeverArmSupport",LongLeverArmSupport},
    {"NormalizedSupportInvariant",NormalizedSupportInvariant},
    {"RejectInvalidPriorAndReplayLegacy",RejectInvalidPriorAndReplayLegacy},
    {"FusionOkSolveFailed",fusionFailure},
    {"SuccessThenNoUpdateAndReset",noUpdateAndReset},
    {"LegacyUpdateFailure",legacyFailure},
    {"FiniteIterationLimit",finiteLimit},
    {"LaterIterationFailure",laterFailure},
    {"HealthyLegacyUpdate",healthyLegacy}
  });
}
