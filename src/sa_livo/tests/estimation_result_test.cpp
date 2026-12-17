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
  REQUIRE(!mapper->commitEstimate());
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
  auto once=run(1),twice=run(2);
  REQUIRE(once.Lambda.isApprox(twice.Lambda,1e-9));
  REQUIRE(once.b.isApprox(twice.b,1e-9));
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
int main(int argc,char** argv) {
  ros::init(argc,argv,"estimation_result_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"LocalVisualEvidence",LocalVisualEvidence},
    {"ForcedLioDegeneracyGuard",ForcedLioDegeneracyGuard},
    {"OrderedNeighborBoundaries",OrderedNeighborBoundaries},
    {"OrderedNeighborLikelihood",OrderedNeighborLikelihood},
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
