#include "localization_fixture.h"
#include "ncd_search_trace.h"
#include "mapper_fixture.h"
#include "localization_state.h"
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
    {"complete_unique_and_ambiguous_places",complete_unique_and_ambiguous_places},{"KnownPoseRealRecovery",knownPose}, {"AmbiguousAndUnobservableRejected",ambiguous},
    {"FreshVerificationScans",freshScans}, {"ExtrinsicRecoveryAndFixedMap",extrinsics},
    {"MetadataRejection",metadata}, {"RelocalizationCheckersDetectWrongResults",checkers},
    {"SparseKnownPoseRecovery",sparsePose}, {"DelayedTrackingAndActualStall",trackingWatchdog}
  });
}
