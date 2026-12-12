#include "directional_evidence.h"
#include "verified_visual_test.h"
#include "localization_fixture.h"
#include "map_evidence.h"
#include "ncd_search_trace.h"
#include "mapper_fixture.h"
#include "localization_state.h"
#include <opencv2/features2d.hpp>
#include <fstream>
#include <iomanip>
#include <map>

using namespace sa_localization;
namespace {
bool correctPose(const MatchResult& result) {
  return result.success && validTransform(result.T_map_lidar) &&
    (result.T_map_lidar.translation()-fixture::truth().translation()).norm()<=.2 &&
    rotationDistance(result.T_map_lidar.linear(),fixture::truth().linear())<=3.*kPi/180.;
}
void logMatch(const std::filesystem::path& path,const MatchResult& result) {
  std::ofstream stream(path);
  stream<<"success: "<<result.success<<"\nreason: "<<result.reason<<"\noverlap: "<<result.overlap
    <<"\nrmse: "<<result.rmse<<"\ninliers: "<<result.inliers<<"\nT_map_lidar:\n"<<result.T_map_lidar.matrix()<<'\n';
}
std::unique_ptr<RelocalizationManager> realCandidate(const Cloud& source) {
  auto manager=std::make_unique<RelocalizationManager>(fixture::config(),fixture::map("btc_observable"),Eigen::Matrix3d::Identity());
  fixture::launch(*manager,source);
  fixture::await([&]{manager->poll();return !manager->workerBusy();},35.);
  if(manager->state()!=State::VERIFYING)std::cerr<<manager->reason()<<'\n';
  REQUIRE(manager->state()==State::VERIFYING);return manager;
}
void knownPose() {
  const auto out=fixture::output("known_pose");auto map=fixture::map("btc_observable");const auto source=fixture::cloud("rich_query");
  std::atomic<bool> cancel{false};const auto result=KissRelocalizer(fixture::config()).match(source,*map,Eigen::Vector3d(0,0,-1),cancel);
  logMatch(out/"global.txt",result);REQUIRE(correctPose(result));
  auto manager=realCandidate(source);
  REQUIRE(!manager->ingest(fixture::packet(14.,source)));
  REQUIRE(manager->ingest(fixture::packet(14.25,source)));REQUIRE(correctPose(manager->recovery().match));
  logMatch(out/"verified.txt",manager->recovery().match);
  manager->committed(14.25);Quality q;q.matches=100;q.points=200;q.raw_rms=.05;
  for(int i=0;i<10;++i){q.stamp=15.+i*.1;manager->updateQuality(q);REQUIRE(!manager->valid());}
  q.stamp=16.;manager->updateQuality(q);REQUIRE(manager->valid());
}
void complete_unique_and_ambiguous_places() {
  auto cfg=fixture::config();
  auto source=fixture::cloud("rich_query");
  const Eigen::Vector3d down(0,0,-1);
  for(int mode=0;mode<3;++mode) {
    auto map=fixture::map(mode==0?"btc_observable":"rich_repeated_rooms");
    SearchPlan plan;plan.seconds=[](){return 0.;};
    const Eigen::Vector3d gravity=mode==2?-down:down;
    SearchTrace trace;const std::atomic<bool> cancel{false};
    KissRelocalizer matcher(cfg);
    auto fit=matcher.matchPlanned(source,*map,gravity,cancel,nullptr,plan,&trace);
    auto plain=matcher.matchPlanned(source,*map,gravity,cancel,nullptr,plan,nullptr);
    REQUIRE(trace.complete && fit.success==plain.success && fit.reason==plain.reason);
    if(mode==0) {REQUIRE(correctPose(fit)); REQUIRE(correctPose(plain));}
    if(mode==1) {REQUIRE(!fit.success && fit.reason=="ambiguous global candidates");}
    if(mode==2) {REQUIRE(!fit.success && trace.candidates.empty());}
  }
  MatchResult strong,weak;strong.success=weak.success=true;
  strong.overlap=.95;weak.overlap=.6;strong.rmse=.02;weak.rmse=.18;
  REQUIRE(selectGlobalCandidate({weak,strong},cfg).overlap==strong.overlap);
}
void ambiguous() {
  const auto out=fixture::output("ambiguous");KissRelocalizer matcher(fixture::config());std::atomic<bool> cancel{false};
  const auto query=fixture::cloud("rich_query");
  auto duplicate=matcher.match(query,*fixture::map("rich_repeated_rooms"),Eigen::Vector3d(0,0,-1),cancel);
  logMatch(out/"repeated.txt",duplicate);
  bool rejected_all=true;
  for(const std::string name:{"plane","corridor"}) {
    const auto cloud=fixture::cloud(name);const auto result=matcher.refine(cloud,cloud,Eigen::Isometry3d::Identity());
    logMatch(out/(name+".txt"),result);
    rejected_all &= !result.success && result.reason=="geometrically unobservable pose";
  }
  auto gravity=matcher.match(query,*fixture::map("btc_observable"),Eigen::Vector3d(0,0,1),cancel);
  logMatch(out/"gravity.txt",gravity);REQUIRE(!gravity.success);
  REQUIRE(rejected_all);REQUIRE(!duplicate.success);REQUIRE(duplicate.reason=="ambiguous global candidates");
}
void freshScans() {
  const auto source=fixture::cloud("rich_query");auto manager=realCandidate(source);
  REQUIRE(!manager->ingest(fixture::packet(14.,source)));
  REQUIRE(!manager->ingest(fixture::packet(14.,source)));REQUIRE(manager->state()==State::VERIFYING);
  REQUIRE(manager->ingest(fixture::packet(14.25,source)));REQUIRE(correctPose(manager->recovery().match));
  manager=realCandidate(source);
  REQUIRE(!manager->ingest(fixture::packet(14.,source)));
  REQUIRE(!manager->ingest(fixture::packet(13.,source)));REQUIRE(manager->state()!=State::VERIFYING);
  manager=realCandidate(source);auto wrong_gravity=fixture::packet(16.,source);
  for(auto& imu:wrong_gravity.imu)imu.acceleration.z()=-9.81;
  REQUIRE(!manager->ingest(wrong_gravity));REQUIRE(manager->state()!=State::VERIFYING);REQUIRE(!manager->valid());
  REQUIRE(manager->reason().find("independent scan verification failed")!=std::string::npos);
}
void snapshotTree(std::ostream& stream,const VoxelOctoTree* tree) {
  if(!tree){stream<<"null\n";return;}
  stream<<tree->layer_<<' '<<tree->octo_state_<<' '<<tree->new_points_<<' '<<tree->n_stats_<<' '
    <<tree->saturated_<<' '<<tree->planar_frozen_<<' '<<tree->init_octo_<<' '<<tree->update_enable_<<'\n'
    <<tree->s1_<<'\n'<<tree->S2_<<'\n'<<tree->covariance_sum_<<'\n';
  for(const auto& p:tree->temp_points_)stream<<p.point_b<<'\n'<<p.point_i<<'\n'<<p.point_w<<'\n'<<p.var<<'\n'<<p.body_var<<'\n';
  for(const auto& p:tree->stats_points_obs_)stream<<p<<'\n';
  for(const auto& c:tree->stats_cov_obs_)stream<<c<<'\n';
  const auto& plane=*tree->plane_ptr_;
  stream<<plane.is_plane_<<' '<<plane.is_init_<<' '<<plane.points_size_<<' '<<plane.d_<<' '<<plane.radius_<<' '
    <<plane.min_eigen_value_<<' '<<plane.mid_eigen_value_<<' '<<plane.max_eigen_value_<<'\n'
    <<plane.center_<<'\n'<<plane.normal_<<'\n'<<plane.covariance_<<'\n'<<plane.plane_var_<<'\n';
  for(const auto* child:tree->leaves_)snapshotTree(stream,child);
}
std::string snapshotMap(const VoxelMapManager& manager) {
  std::ostringstream stream;stream<<std::setprecision(17);
  for(const auto* map:{&manager.voxel_map_,&manager.voxel_map_coarse_}) {
    std::map<std::tuple<int64_t,int64_t,int64_t>,const VoxelOctoTree*> ordered;
    for(const auto& node:*map)ordered[{node.first.x,node.first.y,node.first.z}]=node.second;
    stream<<"map "<<ordered.size()<<'\n';
    for(const auto& node:ordered){stream<<std::get<0>(node.first)<<' '<<std::get<1>(node.first)<<' '<<std::get<2>(node.first)<<'\n';snapshotTree(stream,node.second);}
  }return stream.str();
}
void extrinsics() {
  auto mapper=makeTestMapper();mapper->localization_config_=fixture::config();mapper->localization_config_.enabled=true;
  mapper->prior_map_=fixture::map();const auto before=mapper->prior_map_->cloud();
  mapper->localization_=std::make_unique<RelocalizationManager>(mapper->localization_config_,mapper->prior_map_,Eigen::Matrix3d::Identity());
  mapper->localization_status_pub_=mapper->nh.advertise<sa_livo::LocalizationStatus>("/test/recovery_status",1);
  Eigen::Isometry3d extrinsic=Eigen::Isometry3d::Identity();extrinsic.linear()=Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitX()).toRotationMatrix();
  extrinsic.translation()=Eigen::Vector3d(.2,-.1,.3);mapper->extR=extrinsic.linear();mapper->extT=extrinsic.translation();
  std::vector<V3D> points;for(const auto& p:before)points.push_back(p.getVector3fMap().cast<double>());
  mapper->voxelmap_manager->loadPriorMap(points,.05);const auto map_nodes=mapper->voxelmap_manager->voxel_map_.size();
  const auto map_snapshot=snapshotMap(*mapper->voxelmap_manager);
  auto* probe=mapper->voxelmap_manager->voxel_map_.begin()->second->plane_ptr_;
  const auto original_d=probe->d_;probe->d_+=1.;REQUIRE(snapshotMap(*mapper->voxelmap_manager)!=map_snapshot);probe->d_=original_d;
  Recovery recovery;recovery.stamp=20.;recovery.match.success=true;recovery.match.T_map_lidar=fixture::truth();
  recovery.mean_acc=Eigen::Vector3d(0,0,9.81);recovery.mean_gyro=Eigen::Vector3d(.001,.002,.003);
  mapper->trusted_acc_bias_=Eigen::Vector3d(.02,.03,.04);
  auto boundary=boost::make_shared<sensor_msgs::Imu>();boundary->header.stamp.fromSec(20.);boundary->linear_acceleration.z=9.81;
  mapper->localization_boundary_=boundary;
  mapper->img_buffer.push_back(cv::Mat(1,1,CV_8UC1));mapper->img_time_buffer.push_back(19.);
  mapper->img2_buffer.push_back(cv::Mat(1,1,CV_8UC1));mapper->img2_time_buffer.push_back(19.);
  mapper->prop_imu_buffer.push_back(*boundary);mapper->path.poses.resize(3);
  mapper->applyRelocalization(recovery);
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.linear()=mapper->_state.rot_end;pose.translation()=mapper->_state.pos_end;
  REQUIRE((pose*extrinsic).matrix().isApprox(fixture::truth().matrix(),1e-9));
  REQUIRE(mapper->_state.vel_end.isZero());REQUIRE(mapper->_state.bias_g.isApprox(recovery.mean_gyro));
  REQUIRE(mapper->_state.bias_a.isApprox(mapper->trusted_acc_bias_));REQUIRE(mapper->_state.inv_expo_time==1.);
  REQUIRE(mapper->_state.cov.allFinite());REQUIRE(mapper->_state.cov.diagonal().minCoeff()>0.);
  REQUIRE(!mapper->p_imu->imu_need_init && mapper->p_imu->imu_time_init);
  REQUIRE(mapper->latest_ekf_time==20. && mapper->last_imu_prop_dt_==0.);
  REQUIRE(mapper->img_buffer.empty() && mapper->img2_buffer.empty() && mapper->prop_imu_buffer.empty() && mapper->path.poses.empty());
  REQUIRE(!mapper->localization_->valid());REQUIRE(mapper->voxelmap_manager->fixed_map_);
  REQUIRE(mapper->voxelmap_manager->voxel_map_.size()==map_nodes);
  REQUIRE(snapshotMap(*mapper->voxelmap_manager)==map_snapshot);
  const auto out=fixture::output("fixed_map");std::ofstream(out/"before.txt")<<map_snapshot;
  std::ofstream(out/"after.txt")<<snapshotMap(*mapper->voxelmap_manager);
  REQUIRE(before.size()==mapper->prior_map_->cloud().size());
  for(size_t i=0;i<before.size();++i)REQUIRE(before[i].getVector3fMap()==mapper->prior_map_->cloud()[i].getVector3fMap());
  recovery.moving=true;
  recovery.mean_gyro=Eigen::Vector3d(0.,0.,.8);
  mapper->trusted_gyro_bias_=Eigen::Vector3d(.01,0.,0.);
  recovery.angular_velocity_lidar=extrinsic.linear().transpose()*recovery.mean_gyro;
  recovery.velocity_lidar=Eigen::Vector3d(.45,.08,.0);
  mapper->applyRelocalization(recovery);
  const Eigen::Vector3d imu_velocity=mapper->_state.rot_end.transpose()*mapper->_state.vel_end;
  const Eigen::Vector3d lidar_velocity=imu_velocity+(recovery.mean_gyro-mapper->trusted_gyro_bias_).cross(extrinsic.translation());
  REQUIRE(lidar_velocity.isApprox(extrinsic.linear()*recovery.velocity_lidar,1e-8));
  REQUIRE(mapper->_state.bias_g.isApprox(mapper->trusted_gyro_bias_));
}
template<typename Function> void rejects(Function function) {bool rejected=false;try{function();}catch(const std::exception&){rejected=true;}REQUIRE(rejected);}
void BoundEvidenceAsset() {
  using namespace std::filesystem;
  const auto out=fixture::output("bound_evidence");
  auto cfg=fixture::config();
  cfg.map_path=(out/"observable.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  copy_file(fixture::directory()/"observable.pcd",cfg.map_path);
  copy_file(fixture::directory()/"observable.pcd.yaml",cfg.metadata_path);
  std::ofstream(out/"optimized_trajectory.tum")<<"pose\n";
  std::ofstream(out/"offline_summary.yaml")<<"sealed source\n";
  auto legacy=PriorMapManager::load(cfg);
  REQUIRE(!legacy->evidence());
  cfg.map_index_path=(out/"geometry.index").string();
  legacy->writeIndex(cfg.map_index_path);
  cfg.multi_hypothesis_en=true;
  cfg.evidence_path=(out/"evidence.bin").string();
  rejects([&]{PriorMapManager::load(cfg);});
  MapEvidence evidence;
  evidence.addRay({0,0,0},{6,0,0},12,9);
  evidence.addView(30,1,VisualLandmark{});
  evidence.save(cfg,cfg.evidence_path);
  rejects([&]{evidence.save(cfg,cfg.evidence_path);});
  cfg.evidence_sha256=evidence.digest(cfg.evidence_path);
  auto loaded=PriorMapManager::load(cfg);
  REQUIRE(loaded->evidence()->size()==1);
  REQUIRE(loaded->evidence()->landmarks.size()==1);
  REQUIRE(loaded->evidence()->visual_mask.empty());
  // Rebuild a verified catalogue. Only one neighbourhood contains the
  // query features, and both descriptors of a track may vote only once.
  auto stereo=cfg;
  stereo.evidence_path=(out/"verified.bin").string();
  MapEvidence bundle;
  bundle.addRay({0,0,0},{6,0,0},12,9);
  bundle.canonical_views=true;
  bundle.visual_mask=cv::Mat(240,320,CV_8UC1,cv::Scalar(255));
  bundle.visual_mask.at<uchar>(100,100)=0;
  cv::Mat features(80,32,CV_8UC1);
  cv::RNG(42).fill(features,cv::RNG::UNIFORM,0,256);
  for(int i=0;i<features.rows;++i) {
    VisualLandmark landmark;
    landmark.camera_position.x()=i<40?0.:40.;
    landmark.position=landmark.camera_position+Eigen::Vector3d(.15*i,0.,5.);
    std::copy_n(features.ptr<uint8_t>(i),32,landmark.descriptor.begin());
    bundle.addView(30+i/40,i,landmark);
    landmark.camera_position.x()+=.2;
    bundle.addView(40+i/40,i,landmark);
  }
  bundle.save(stereo,stereo.evidence_path);
  stereo.evidence_sha256=MapEvidence::digest(stereo.evidence_path);
  auto restored=MapEvidence::load(stereo);
  REQUIRE(restored->canonical_views);
  REQUIRE(cv::countNonZero(restored->visual_mask!=bundle.visual_mask)==0);
  for(int j=0;j<2;++j) {
    auto chosen=restored->retrieve(features.rowRange(40*j,40*j+40));
    REQUIRE(chosen.size()==40);
    for(const auto& row:chosen)REQUIRE(std::abs(row.camera_position.x()-40.*j)<.5);
  }
  // Equal place votes from different points or duplicated patterns in
  // distant places must not be decided by insertion order.
  REQUIRE(restored->retrieve(features).empty());
  // Three unique matches can nominate a neighbourhood but the remaining
  // 37 cross-place ties must not count again as local PnP correspondences.
  for(int j=6;j<80;++j)bundle.landmarks[j+80].descriptor=bundle.landmarks[j].descriptor;
  stereo.evidence_path=(out/"partial_duplicate.bin").string();
  bundle.save(stereo,stereo.evidence_path);
  stereo.evidence_sha256=MapEvidence::digest(stereo.evidence_path);
  auto mixed=MapEvidence::load(stereo);
  REQUIRE(mixed->retrieve(features.rowRange(0,40)).size()<=3);
  for(int reverse=0;reverse<2;++reverse) {
    for(int j=0;j<80;++j) {
      auto& first=bundle.landmarks[j];
      auto& other=bundle.landmarks[j+80];
      other.descriptor=first.descriptor;
      if(reverse) {
        std::swap(first.camera_position,other.camera_position);
        std::swap(first.position,other.position);
      }
    }
    stereo.evidence_path=(out/("ambiguous"+std::to_string(reverse)+".bin")).string();
    bundle.save(stereo,stereo.evidence_path);
    stereo.evidence_sha256=MapEvidence::digest(stereo.evidence_path);
    auto tied=MapEvidence::load(stereo);
    REQUIRE(tied->retrieve(features.rowRange(0,40)).empty());
  }
  bundle.landmarks.back().position.x()+=.30;
  stereo.evidence_path=(out/"inconsistent.bin").string();
  bundle.save(stereo,stereo.evidence_path);
  stereo.evidence_sha256=MapEvidence::digest(stereo.evidence_path);
  rejects([&]{MapEvidence::load(stereo);});
  std::ofstream(out/"optimized_trajectory.tum",std::ios::app)<<"extra";
  rejects([&]{PriorMapManager::load(cfg);});
  std::ofstream(out/"optimized_trajectory.tum")<<"pose\n";
  auto wrong=cfg;
  wrong.map_index_path=cfg.map_path;
  rejects([&]{MapEvidence::load(wrong);});
  wrong=cfg;
  wrong.map_path=cfg.metadata_path;
  rejects([&]{MapEvidence::load(wrong);});
  std::ofstream(cfg.evidence_path,std::ios::app)<<"x";
  rejects([&]{PriorMapManager::load(cfg);});
  cfg.evidence_sha256=evidence.digest(cfg.evidence_path);
  rejects([&]{PriorMapManager::load(cfg);});
}
void VisibilityProvenance() {
  MapEvidence x;
  x.addRay({0,0,0},{5,0,0},10,4);
  x.addRay({0,0,0},{5,0,0},10,4);
  REQUIRE(x.size()==1);
  REQUIRE(x.touchesSurface({5.1,0,0}));
  REQUIRE(!x.touchesSurface({5.3,0,0}));
  REQUIRE(!x.touchesSurface({3.,0,0}));
  for(bool reverse:{false,true}) {
    MapEvidence mixed;
    mixed.addRay({0,0,0},{reverse?5.24:5.01,0,0},100,0);
    mixed.addRay({0,0,0},{reverse?5.01:5.24,0,0},101,0);
    REQUIRE(mixed.touchesSurface({5.01,0,0}));
    REQUIRE(mixed.touchesSurface({5.24,0,0}));
    REQUIRE(!mixed.touchesSurface({5.45,0,0}));
  }
  MapEvidence distant;
  distant.addRay({0,0,0},{31.,0,0},12,1);
  REQUIRE(!distant.touchesSurface({31.,0,0}));
  distant.addRay({26.,0,0},{31.,0,0},13,1);
  REQUIRE(distant.touchesSurface({31.,0,0}));
  distant.addRay({0.,0,0},{38.,0,0},14,1);
  distant.addRay({0.,0,0},{39.,0,0},15,1);
  REQUIRE(distant.touchesSurface({31.,0,0}));
  REQUIRE(x.probe({0,0,0},{5,0,0},.25)==RayVote::Support);
  REQUIRE(x.probe({0,0,0},{7,0,0},.25)==RayVote::Unknown);
  REQUIRE(x.probe({6,0,0},{7,0,0},.25)==RayVote::Unknown);
  x.addRay({.2,0,0},{5,0,0},11,4);
  REQUIRE(x.probe({0,0,0},{7,0,0},.25)==RayVote::Conflict);
  REQUIRE(x.probe({0,0,0},{3,0,0},.25)==RayVote::Conflict);
  REQUIRE(x.probe({6,0,0},{7,0,0},.25)==RayVote::Unknown);
  VisualLandmark l;
  x.addView(1,1,l);
  x.addView(1,1,l);
  l.camera_position.x()=1.;
  x.addView(2,1,l);
  REQUIRE(x.landmarks.size()==2);
}
void checkImmutableMapAssets() {
  const auto out=fixture::output("immutable_assets");
  auto cfg=fixture::config();
  cfg.map_path=(fixture::directory()/"observable.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  auto legacy=PriorMapManager::load(cfg);
  REQUIRE(legacy->visualLandmarks().empty() && legacy->rootPreparation().levels>0);
  cfg.map_index_path=(out/"geometry.index").string();
  rejects([&]{ PriorMapManager::load(cfg); });
  VisualLandmark landmark;
  landmark.position=Eigen::Vector3d(2.,2.,1.);
  landmark.camera_position=Eigen::Vector3d(1.,1.,0.);
  landmark.descriptor[31]=0xff;
  legacy->writeIndex(cfg.map_index_path,{landmark});
  rejects([&]{ legacy->writeIndex(cfg.map_index_path); });
  auto bytes=[](const std::string& path) {
    std::ifstream stream(path,std::ios::binary);
    REQUIRE(stream);
    return std::string(std::istreambuf_iterator<char>(stream),{});
  };
  const auto map_before=bytes(cfg.map_path),index_before=bytes(cfg.map_index_path);
  cfg.multi_hypothesis_en=true;
  auto indexed=PriorMapManager::load(cfg);
  REQUIRE(indexed->rootPreparation().levels==0);
  REQUIRE(indexed->visualLandmarks().size()==1);
  const auto& restored=indexed->visualLandmarks().front();
  REQUIRE(restored.position==landmark.position && restored.camera_position==landmark.camera_position);
  REQUIRE(restored.descriptor==landmark.descriptor);
  const auto query=fixture::cloud("query");
  RelocalizationManager manager(cfg,indexed,Eigen::Matrix3d::Identity());
  fixture::launch(manager,query);
  fixture::await([&]{ manager.poll();return !manager.workerBusy(); },35.);
  REQUIRE(manager.state()==State::VERIFYING);
  REQUIRE(!manager.ingest(fixture::packet(14.,query)));
  REQUIRE(manager.ingest(fixture::packet(14.25,query)));
  REQUIRE(correctPose(manager.recovery().match));
  manager.committed(14.25);
  Quality quality;
  quality.points=200;quality.matches=100;quality.raw_rms=.05;
  for(int i=0;i<12;++i) {quality.stamp=15.+i*.1;manager.updateQuality(quality);}
  REQUIRE(manager.valid());
  REQUIRE(bytes(cfg.map_path)==map_before && bytes(cfg.map_index_path)==index_before);
  // Even a strong match in one room cannot hide another matching place.
  std::atomic<bool> cancel{false};
  auto repeated=fixture::map("rich_repeated_rooms");
  auto repeated_config=cfg;
  repeated_config.map_index_path.clear();
  const auto rich=fixture::cloud("rich_query");
  auto multi=KissRelocalizer(repeated_config).match(rich,*repeated,{0.,0.,-1.},cancel);
  REQUIRE(!multi.success && multi.search_complete && multi.candidates.size()>=2);
  REQUIRE(multi.reason=="ambiguous global candidates");
  for(const auto& fit:multi.candidates) REQUIRE(fit.success && fit.covariance.diagonal().minCoeff()>0.);
  // Ranking and duplicate detections must not remove a weaker but independently valid room.
  auto first=multi.candidates.front(),second=multi.candidates.back();
  second.overlap=cfg.overlap_min;second.rmse=cfg.rmse_max;
  const auto forward=selectGlobalCandidate({first,second,first},cfg);
  const auto reverse=selectGlobalCandidate({second,first,first},cfg);
  REQUIRE(!forward.success && !reverse.success);
  REQUIRE(forward.candidates.size()==2 && reverse.candidates.size()==2);
  REQUIRE(forward.candidates.front().T_map_lidar.matrix()==reverse.candidates.front().T_map_lidar.matrix());
  auto wrong=cfg;
  wrong.kiss_resolution*=1.1;
  rejects([&]{ PriorMapManager::load(wrong); });
  wrong=cfg;
  wrong.map_path=(fixture::directory()/"btc_observable.pcd").string();
  rejects([&]{ PriorMapManager::load(wrong); });
  wrong=cfg;
  auto meta=legacy->metadata();meta.version+="-other";
  wrong.metadata_path=(out/"other.yaml").string();meta.save(wrong.metadata_path);
  rejects([&]{ PriorMapManager::load(wrong); });
  auto corrupted=index_before;
  corrupted[corrupted.size()/2]^=1;
  wrong=cfg;wrong.map_index_path=(out/"corrupted.index").string();
  std::ofstream(wrong.map_index_path,std::ios::binary)<<corrupted;
  rejects([&]{ PriorMapManager::load(wrong); });
  std::ofstream(wrong.map_index_path,std::ios::binary)<<index_before.substr(0,index_before.size()-1);
  rejects([&]{ PriorMapManager::load(wrong); });
}
void metadata() {
  auto cfg=fixture::config();auto cloud=fixture::cloud("observable");const auto original=fixture::map()->metadata();
  for(int field=0;field<4;++field){auto m=original;
    if(field==0)m.frame_id="odom";if(field==1)m.calibration_id="wrong";if(field==2)m.gravity.setZero();if(field==3)m.version.clear();
    rejects([&]{PriorMapManager invalid(cfg,m,cloud);});}
  const auto out=fixture::output("metadata");
  std::ofstream bad(out/"bad.pcd");bad<<"# .PCD v0.7\nVERSION 0.7\nFIELDS intensity\nSIZE 4\nTYPE F\nCOUNT 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1\n";bad.close();
  cfg.map_path=(out/"bad.pcd").string();cfg.metadata_path=(fixture::directory()/"observable.pcd.yaml").string();
  rejects([&]{PriorMapManager::load(cfg);});
  cfg.map_path=(out/"missing.pcd").string();rejects([&]{PriorMapManager::load(cfg);});
  rejects([&]{PriorMapManager invalid(cfg,original,Cloud());});
}
void visualEvidence() {
  auto cfg=fixture::config();cfg.multi_hypothesis_en=true;
  auto camera=std::make_shared<QueryCamera>();camera->width=640;camera->height=480;camera->focal=320;
  camera->ray=[](const Eigen::Vector2d& p){return Eigen::Vector3d((p.x()-320)/320,(p.y()-240)/320,1);};
  camera->project=[](const Eigen::Vector3d& p){return Eigen::Vector2d(320+320*p.x()/p.z(),240+320*p.y()/p.z());};
  cv::Mat image(480,640,CV_8U),descriptors;
  cv::RNG rng(31);rng.fill(image,cv::RNG::UNIFORM,0,256);
  std::vector<cv::KeyPoint> points;
  cv::ORB::create(1200)->detectAndCompute(image,cv::Mat(),points,descriptors);
  REQUIRE(points.size()>100);
  std::vector<VisualLandmark> landmarks;
  for(size_t i=0;i<points.size();++i) {
    VisualLandmark lm;
    const auto& px=points[i].pt;
    lm.position=(5.+(i%8)*.5)*camera->ray({px.x,px.y});
    std::copy_n(descriptors.ptr<uint8_t>(i),32,lm.descriptor.begin());
    landmarks.push_back(lm);
    lm.position.x()+=31.5;lm.camera_position.x()+=31.5;landmarks.push_back(lm);
  }
  MatchResult a,b,unknown;b.T_map_lidar.translation().x()=30.;unknown.T_map_lidar.translation().x()=60.;
  std::deque<QueryImage> images;
  for(int i=1;i<=2;++i) {
    QueryImage sample;sample.header_ns=10000000000LL+i*100000000;sample.stamp=10.+.1*i;sample.session=1;
    sample.calibration_id=cfg.calibration_id;sample.model=camera;
    sample.pixels=std::make_shared<const cv::Mat>(image+i);
    images.push_back(sample);
  }
  auto compare=[&](double stamp,uint64_t session) {
    return compareVisualEvidence(cfg,images,landmarks,{a,b,unknown},10.,stamp,session);
  };
  auto votes=compare(10.3,1);
  REQUIRE(votes[0]==VisualVote::Support && votes[1]==VisualVote::Conflict && votes[2]==VisualVote::Unknown);
  for(const auto& v:{compare(10.15,1),compare(12.,1),compare(10.3,2)})
    for(auto vote:v) REQUIRE(vote==VisualVote::Unknown);
  images.back().pixels=std::make_shared<const cv::Mat>(cv::Mat::zeros(480,640,CV_8U));
  for(auto vote:compare(10.3,1)) REQUIRE(vote==VisualVote::Unknown);
}
void AmbiguityAndUnknownEvidence() {
  visualEvidence();
  auto cfg=fixture::config();cfg.multi_hypothesis_en=true;
  const auto source=fixture::cloud("query");
  for(const std::string why:{"truncated","timeout","cancelled","ambiguous global candidates"}) {
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
        [&](const auto&,const auto&,const auto&) {
      MatchResult result,a,b;
      a.success=b.success=true;a.T_map_lidar=b.T_map_lidar=fixture::truth();
      b.T_map_lidar.translation().x()+=60.;
      result.reason=why;result.search_complete=why=="ambiguous global candidates";
      result.success=!result.search_complete;result.candidates={b,a};
      return result;
    });
    fixture::launch(manager,source);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.reason().find(why)!=std::string::npos);
    for(int i=0;i<4;++i)REQUIRE(!manager.ingest(fixture::packet(11.5+i*.1,source)));
    REQUIRE(!manager.valid());
    if(why=="ambiguous global candidates") REQUIRE(manager.hypotheses()==2);
    else REQUIRE(manager.state()!=State::VERIFYING);
  }
  Recovery recovery;recovery.match.T_map_lidar=fixture::truth();recovery.moving=true;
  recovery.velocity_lidar.x()=.6;recovery.angular_velocity_lidar.z()=.4;
  auto ext=Eigen::Isometry3d::Identity();ext.translation().x()=2.;
  ext.linear()=Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitY()).toRotationMatrix();
  recovery.match.covariance.diagonal().setConstant(1e-6);
  recovery.match.covariance(2,2)=.04;
  recovery.match.covariance(3,3)=.2;
  auto state=makeRecoveredState(recovery,ext,Eigen::Vector3d(0,0,-9.81),Eigen::Vector3d::Zero(),cfg);
  const Eigen::Vector3d arm=-state.rot_end*ext.translation();
  const Eigen::Vector3d expected=fixture::truth().linear()*recovery.velocity_lidar+
      Eigen::Vector3d(0,0,.4).cross(arm);
  REQUIRE(state.vel_end.isApprox(expected));
  REQUIRE(state.cov(StateIndex::Position,StateIndex::Position)>.23);
  REQUIRE(state.cov(StateIndex::Position+1,StateIndex::Position+1)>.14);
  REQUIRE(state.cov(StateIndex::Rotation+2,StateIndex::Rotation+2)>.03);
  REQUIRE(state.cov.isApprox(state.cov.transpose()) && state.cov.llt().info()==Eigen::Success);
}
void checkers() {
  MatchResult result;result.success=true;result.T_map_lidar=fixture::truth();REQUIRE(correctPose(result));
  result.T_map_lidar.translation().x()+=1.;REQUIRE(!correctPose(result));
  result.T_map_lidar=fixture::truth();result.T_map_lidar.linear()*=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitZ()).toRotationMatrix();REQUIRE(!correctPose(result));
  result.T_map_lidar=fixture::truth();result.success=false;REQUIRE(!correctPose(result));
}
void sparsePose() {
  const auto out=fixture::output("sparse_pose");std::atomic<bool> cancel{false};
  auto result=KissRelocalizer(fixture::config()).match(fixture::cloud("query"),*fixture::map(),Eigen::Vector3d(0,0,-1),cancel);
  logMatch(out/"global.txt",result);REQUIRE(correctPose(result));
}
void trackingWatchdog() {
  auto mapper=makeTestMapper();
  ScopedTestClock clock;
  mapper->prior_map_=fixture::map();
  mapper->localization_config_=fixture::config();
  mapper->localization_=std::make_unique<RelocalizationManager>(mapper->localization_config_,mapper->prior_map_,
                                                                Eigen::Matrix3d::Identity());
  mapper->localization_status_pub_=mapper->nh.advertise<sa_livo::LocalizationStatus>("/test/watchdog_status",1);
  auto& manager=*mapper->localization_;
  manager.committed(10.);
  auto tick=[&](double now) {
    ros::Time::setNow(ros::Time(now));
    mapper->last_timestamp_imu=mapper->last_timestamp_lidar=now;
    return mapper->processLocalization();
  };
  Quality good;good.matches=100;good.points=200;good.raw_rms=.05;
  for(int i=0;i<30;++i) {
    good.stamp=10.+.1*i;
    manager.updateQuality(good);
    REQUIRE(!tick(good.stamp+1.5)); // fixed latency while both streams and the backend advance
  }
  REQUIRE(manager.valid() && !mapper->localizationOutputAllowed());
  good.stamp+=1.5;manager.updateQuality(good);
  REQUIRE(!tick(good.stamp+.1) && mapper->localizationOutputAllowed());
  for(int i=0;i<10;++i) REQUIRE(!tick(good.stamp+.1)); // paused simulation
  manager.updateQuality(good); // duplicate timestamp must not extend the deadline
  REQUIRE(tick(good.stamp+1.11));
  REQUIRE(manager.state()==State::WAIT_SENSOR && !mapper->localizationOutputAllowed());
  REQUIRE(manager.reason().find("no synchronized tracking updates")!=std::string::npos);
  auto epoch=manager.sensorEpoch();
  REQUIRE(tick(5.));
  REQUIRE(manager.sensorEpoch()>epoch && !mapper->localizationOutputAllowed());
}
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"relocalization_pipeline_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"AmbiguityAndUnknownEvidence",AmbiguityAndUnknownEvidence},
    {"SplitViewExclusions",SplitViewExclusions},
    {"RangeAndViewConsistency",RangeAndViewConsistency},{"IndependentVisualVotes",IndependentVisualVotes},
    {"EmptySearchVisualRecall",EmptySearchVisualRecall},
    {"CanonicalReverseDescriptors",CanonicalReverseDescriptors},
    {"ReverseWallVisibility",ReverseWallVisibility},
    {"VerifiedStereoGeometry",VerifiedStereoGeometry},{"MovingCameraMask",MovingCameraMask},
    {"BoundEvidenceAsset",BoundEvidenceAsset},{"VisibilityProvenance",VisibilityProvenance},
    {"CheckImmutableMapAssets",checkImmutableMapAssets},
    {"complete_unique_and_ambiguous_places",complete_unique_and_ambiguous_places},{"KnownPoseRealRecovery",knownPose}, {"AmbiguousAndUnobservableRejected",ambiguous},
    {"FreshVerificationScans",freshScans}, {"ExtrinsicRecoveryAndFixedMap",extrinsics},
    {"MetadataRejection",metadata}, {"RelocalizationCheckersDetectWrongResults",checkers},
    {"SparseKnownPoseRecovery",sparsePose}, {"DelayedTrackingAndActualStall",trackingWatchdog}
  });
}
