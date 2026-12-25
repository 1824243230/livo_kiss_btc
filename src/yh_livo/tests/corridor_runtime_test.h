#pragma once
#include "corridor_lio.h"
namespace {
void LaserModeIsolation() {
  using namespace yh_livo;
  CorridorMode off;
  off.validate(false,false);
  REQUIRE(!off.on());
  for(const std::string name: {"baseline","combined","shadow","project","intensity","structure","control"}) {
    CorridorMode mode{name,name=="baseline"};
    mode.validate(true,false);
    REQUIRE(mode.on());
    for(int i=0;i<2;++i) {
      bool rejected=false;
      try { mode.validate(i==0,i==0); }
      catch(const std::invalid_argument&) { rejected=true; }
      REQUIRE(rejected);
    }
  }
  for(const auto& mode: {CorridorMode{"baseline",false},CorridorMode{"shadow",true},
                         CorridorMode{"unknown",false},CorridorMode{"off",true}}) {
    bool rejected=false;
    try { mode.validate(true,false); }
    catch(const std::invalid_argument& e){rejected=std::string(e.what()).find("corridor_lio")!=std::string::npos;}
    REQUIRE(rejected);
  }
  auto mapper=makeTestMapper();
  REQUIRE(!mapper->corridor_ && !mapper->p_pre->recovery_inputs && !mapper->p_imu->recovery_echoes);
}
void MainStreamsOnly() {
  auto run=[](bool active) {
    auto m=makeTestMapper();
    inputs(*m);
    if(active) m->corridor_=std::make_shared<yh_livo::CorridorLio>();
    m->record_observations_=true;
    m->img_cbk(image(10.05));
    REQUIRE(m->sync_packages(m->LidarMeasures));
    REQUIRE(m->LidarMeasures.measures.back().imu_after_end);
    if(active) REQUIRE(m->quality_points_.size()==m->LidarMeasures.pcl_proc_cur->size());
    return std::make_tuple(m->event_point_hash_,m->event_imu_hash_,m->LidarMeasures.measures.back().image_header_ns);
  };
  REQUIRE(run(false)==run(true));
}
void OnlineZeroVisual() {
  auto m=makeTestMapper();
  m->corridor_=std::make_shared<yh_livo::CorridorLio>();
  m->corridor_->mode={"combined",true};
  m->visual_established_=true;
  InfoForm6 visual;
  visual.Lambda.setIdentity(); visual.b.setOnes();
  double q=1.;
  m->gateCorridorVision(visual,q);
  REQUIRE(q==0. && visual.Lambda.isZero() && visual.b.isZero());
  REQUIRE(!m->visual_established_);
  REQUIRE(m->corridor_->mode.auxiliary());
  REQUIRE(m->corridor_->mode.structure() && m->corridor_->mode.intensity());
  m->corridor_->mode={"baseline",true};
  REQUIRE(!m->corridor_->mode.auxiliary());
}
}
namespace {
void EchoTimeAndIdentity() {
  using namespace yh_livo;
  const int64_t lo=1690000000000000157LL;
  RecoveryInputs in;
  for(int i=0;i<6;++i)
    in.append({uint64_t(lo-10),uint64_t(i*3+1),1,lo+i-1,{1.,0.,0.}},3);
  auto echoes=in.takeNs(lo,lo+3);
  REQUIRE(echoes.size()==3 && echoes.front().index==4 && echoes.back().index==10);
  REQUIRE(in.takeNs(lo+3,lo+4).front().stamp_ns==lo+3);
  ImuProcess imu;
  StatesGroup state;
  state.gravity.z()=-G_m_s2;
  auto sample=[&](int i) {
    auto m=boost::make_shared<sensor_msgs::Imu>();
    m->header.stamp.fromNSec(lo+i*10000000LL);
    m->angular_velocity.z=1.;
    m->linear_acceleration.z=G_m_s2;
    return m;
  };
  const double t=sample(0)->header.stamp.toSec();
  imu.resetForRelocalization(t,sample(0),state,V3D(0.,0.,G_m_s2));
  imu.corridor_start_ns=lo;
  imu.recovery_echoes=&echoes;
  LidarMeasureGroup event;
  event.lio_vio_flg=LIO; event.last_lio_update_time=t;
  MeasureGroup measure;
  measure.lio_time=sample(2)->header.stamp.toSec();measure.imu={sample(1),sample(2)};
  event.measures.push_back(measure);
  PointType p{};p.x=1.;
  event.pcl_proc_cur->push_back(p);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
  REQUIRE(echoes.size()==3 && (echoes.front().point-out->front().getVector3fMap().cast<double>()).norm()<2e-6);
  REQUIRE(std::abs((echoes[1].point-echoes[0].point).norm()-1e-9)<1e-11);
  REQUIRE(!imu.recovery_transition.isIdentity());
}
void EchoResetAndMissing() {
  using namespace yh_livo;
  RecoveryInputs in;
  in.corridor=true;
  Preprocess pre; pre.recovery_inputs=&in;
  pre.lidar_type=VELO16; pre.point_filter_num=3; pre.N_SCANS=16;
  pre.SCAN_RATE=10; pre.feature_enabled=false; pre.blind=pre.blind_sqr=0.; pre.max_range=100.;
  pcl::PointCloud<velodyne_ros::Point> raw;
  for(int i=0;i<10;++i) {
    velodyne_ros::Point p{};p.x=4;p.time=.001f*i;p.intensity=83;p.ring=i==4?16:3;raw.push_back(p);
  }
  auto msg=boost::make_shared<sensor_msgs::PointCloud2>();
  pcl::toROSMsg(raw,*msg);
  msg->header.stamp.fromSec(10.);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  for(int i=0;i<3;++i) {
    if(i==1) for(auto& f:msg->fields) if(f.name=="intensity") f.name="absent";
    in.collect_aux=i<2;
    pre.process(msg,out);
    auto group=in.takeNs(10000000000LL,10100000000LL);
    REQUIRE(in.regular.at(10000000000LL).size()==4);
    if(i<2) {
      REQUIRE(group.size()==2 && group.front().index==1 && group.back().index==7);
      REQUIRE(group[0].intensity_valid==(i==0) && group[0].distance==4.);
      REQUIRE(group[0].ray.isApprox(V3D::UnitX()));
    } else REQUIRE(group.empty());
    in.clear();
    REQUIRE(in.regular.empty() && in.checkpoint()==0);
  }
}
}
namespace {
void BootstrapAndRejection() {
  auto mapper=makeTestMapper();
  mapper->corridor_=std::make_shared<yh_livo::CorridorLio>();
  auto& c=*mapper->corridor_;
  c.mode={"combined",false};
  auto& m=*mapper->voxelmap_manager;
  m.config_setting_.observability_en_=true;
  mapper->LidarMeasures.last_lio_update_time=1.;
  mapper->estimateJoint(nullptr,0.);
  REQUIRE(!m.lastUpdateSucceeded() && m.state_.cov==mapper->state_propagat.cov);
  mapper->propagation_revision_=mapper->event_revision_+1;
  auto v=mapper->estimate_generation_;
  REQUIRE(!mapper->commitEstimate());
  mapper->finishCorridor(false);
  REQUIRE(mapper->estimate_generation_==v && !c.last && c.frames.empty());
  REQUIRE(!mapper->provisional_map_ && m.voxel_map_.empty());
}
void CommitAndAdmission() {
  auto mapper=makeTestMapper();
  mapper->corridor_=std::make_shared<yh_livo::CorridorLio>();
  auto& c=*mapper->corridor_;
  c.mode={"combined",true};
  mapper->LidarMeasures.last_lio_update_time=1.;
  auto& m=*mapper->voxelmap_manager;
  m.config_setting_.observability_en_=true;
  auto v=mapper->estimate_generation_;
  mapper->_state.pos_end.x()=1.234;
  REQUIRE(mapper->commitEstimate());
  REQUIRE(mapper->estimate_generation_==v+1 && mapper->latest_ekf_state.pos_end.x()==1.234);
  REQUIRE(m.voxel_map_.empty() && c.frames.empty());
  QualityAdmissionAndContinuity();
}
}
