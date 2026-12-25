#include "corridor_recovery.h"
#include "corridor_mapping.h"
#include "mapper_fixture.h"
#include "recovery_runtime_test.h"
#include <filesystem>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <vikit/pinhole_camera.h>

namespace {
sensor_msgs::Image::Ptr image(double stamp, unsigned char value=80) {
  auto msg=boost::make_shared<sensor_msgs::Image>();
  msg->header.stamp.fromSec(stamp);msg->height=msg->width=64;
  msg->encoding="bgr8";msg->step=192;msg->data.assign(64*192,value);return msg;
}
void inputs(LIVMapper& mapper,int scans=3) {
  mapper.img_en=1;mapper.imu_en=true;mapper.slam_mode_=LIVO;mapper.img_rate_hz=0;
  mapper.img_buffer_max=1;
  for(int i=0;i<scans;++i) {
    PointCloudXYZI::Ptr scan(new PointCloudXYZI);
    for(float offset:{0.f,90.f}) {
      PointType p;p.x=1;p.y=p.z=0;p.curvature=offset;p.intensity=i*2+(offset>0);scan->push_back(p);
    }
    mapper.lid_raw_data_buffer.push_back(scan);mapper.lid_header_time_buffer.push_back(10.+.1*i);
  }
  mapper.first_lidar_header_time_=10.;mapper.last_timestamp_lidar=10.+.1*(scans-1);
  for(double stamp:{9.9,10.,10.05,10.1,30.}) {
    auto imu=boost::make_shared<sensor_msgs::Imu>();imu->header.stamp.fromSec(stamp);
    imu->linear_acceleration.z=9.81;mapper.imu_buffer.push_back(imu);
  }
  mapper.last_timestamp_imu=30.;
}
void CorridorExactImageStamp() {
  auto mapper=makeTestMapper();
  mapper->corridor_mapping_=std::make_unique<yh_livo::CorridorMapping>(.15);
  mapper->slam_mode_=LIVO;
  auto& measures=mapper->LidarMeasures;
  measures.lio_vio_flg=VIO;
  measures.measures.emplace_back();
  auto& event=measures.measures.back();
  // Epoch-sized seconds cannot represent every nanosecond. Exercise a
  // signed correction across the second boundary in both directions.
  for(int64_t shift : {-137LL, 137LL}) {
    event.image_header_ns=1517157362000000000LL+(shift<0 ? 51 : -51);
    event.image_correction_ns=shift;
    const auto expected=static_cast<uint64_t>(event.image_header_ns+shift);
    ros::Time t;
    t.fromNSec(expected);
    measures.last_lio_update_time=event.lio_time=event.vio_time=t.toSec();
    REQUIRE(mapper->measurementStamp().toNSec()==expected);
    const auto pose=Eigen::Isometry3d::Identity();
    mapper->corridor_mapping_->commit(expected,mapper->_state,pose,false);
    std::ostringstream tum;
    mapper->writeFramePose(tum,event.vio_time,pose);
    const std::string exact=shift<0 ? "1517157361.999999914 " : "1517157362.000000086 ";
    REQUIRE(tum.str().rfind(exact,0)==0);
    mapper->corridor_mapping_->insert(expected,PointCloudXYZI{},pose,false);
  }
  event.image_header_ns=5;
  event.image_correction_ns=-10;
  bool invalid=false;
  try { mapper->measurementStamp(); }
  catch(const std::invalid_argument&) { invalid=true; }
  REQUIRE(invalid);
}

void CorridorInterruptedMapFails() {
  const auto dir=std::filesystem::temp_directory_path()/
      ("corridor-interrupted-"+std::to_string(ros::WallTime::now().toNSec()));
  auto mapper=makeTestMapper();
  mapper->corridor_mapping_=std::make_unique<yh_livo::CorridorMapping>(.15,dir.string());
  mapper->slam_mode_=LIVO;
  mapper->imu_en=mapper->gyro_heading_en_=true;
  mapper->corridor_tau_s_=11.;
  mapper->p_imu->IMU_mean_acc_norm=G_m_s2;
  mapper->voxelmap_manager->config_setting_.observability_en_=true;
  auto& measures=mapper->LidarMeasures;
  measures.lio_vio_flg=VIO;
  measures.measures.emplace_back();
  auto& event=measures.measures.back();
  event.image_header_ns=10000000000LL;
  event.image_correction_ns=0;
  measures.last_lio_update_time=event.lio_time=event.vio_time=10.;
  for(int i=100; i>=0; --i)
    mapper->heading_samples_.push_back({10.-.005*i,V3D::Zero(),V3D(0.,0.,G_m_s2)});
  REQUIRE(mapper->commitEstimate());
  REQUIRE(mapper->lidar_map_inited && mapper->ekf_finish_once);
  PointCloudXYZI cloud;
  PointType p{};
  p.x=1.f;
  cloud.push_back(p);
  mapper->corridor_mapping_->insert(event.image_header_ns,cloud,Eigen::Isometry3d::Identity(),true);
  REQUIRE(mapper->corridor_mapping_->cloud().size()==1);

  // Trigger the real callback's gap detector after the first insertion.
  mapper->localization_config_.sensor_timeout=.1;
  for(int second : {10,11}) {
    auto sample=boost::make_shared<sensor_msgs::Imu>();
    sample->header.stamp=ros::Time(second,0);
    sample->linear_acceleration.z=G_m_s2;
    mapper->imu_cbk(sample);
  }
  REQUIRE(mapper->imu_discontinuous_ && !mapper->ekf_finish_once);
  bool revoked=false;
  try { mapper->publish_odometry(mapper->pubOdomAftMapped); }
  catch(const std::runtime_error&) { revoked=true; }
  REQUIRE(revoked);
  mapper->direct_done_=true;  // The failure path must also terminate at EOF.
  bool failed=false;
  try { mapper->run(); }
  catch(const std::runtime_error&) { failed=true; }
  const bool exported=std::filesystem::exists(dir/"corridor_map.pcd");
  std::filesystem::remove_all(dir);
  REQUIRE(failed && !exported);
}

void RecoveryCausalPrefix() {
  using namespace yh_livo;
  // Replace all three streams beyond the last IMU sample required for the
  // first cut. Only the pinned pair may reach a commit, including echo IDs.
  auto run=[](int suffix) {
    auto mapper=makeTestMapper();
    inputs(*mapper);
    mapper->recovery_=std::make_shared<CorridorRecovery>();
    auto& r=*mapper->recovery_;
    r.config.mode="active"; r.config.stage="joint";
    mapper->img_cbk(image(10.05,70));
    mapper->record_observations_=true;
    auto& m=mapper->LidarMeasures;
    mapper->lid_raw_data_buffer.back()->points[0].x=suffix;
    auto imu=boost::make_shared<sensor_msgs::Imu>(*mapper->imu_buffer.back());
    imu->linear_acceleration.x=suffix;
    mapper->imu_buffer.back()=imu;
    r.inputs.append({10000000000,1,1,10010000000,{1,2,3}},3);
    r.inputs.append({10200000000,4,1,10230000000,{double(suffix),2,3}},3);
    REQUIRE(mapper->sync_packages(m));
    auto prefix=r.inputs.take(10.,10.05);
    REQUIRE(prefix.size()==1 && prefix[0].index==1);
    REQUIRE(m.measures.back().imu_after_end);
    const auto boundary=m.measures.back().imu_after_end->header.stamp.toNSec();
    REQUIRE(boundary<=10100000000ULL);
    mapper->img_cbk(image(10.25,suffix));
    const auto revision=mapper->event_revision_;
    ++mapper->propagation_revision_;
    m.last_lio_update_time=m.measures.back().lio_time;
    REQUIRE(mapper->sync_packages(m));
    REQUIRE(m.measures.back().img.at<cv::Vec3b>(0,0)[0]==70);
    REQUIRE(mapper->event_revision_==revision);
    mapper->propagation_revision_=revision;
    mapper->_state.pos_end=prefix[0].point;
    REQUIRE(mapper->commitEstimate());
    mapper->geoQuat.w=1.;
    mapper->publish_odometry(mapper->pubOdomAftMapped);
    const auto& odom=mapper->odomAftMapped;
    REQUIRE(odom.header.stamp==mapper->measurementStamp());
    return std::make_tuple(boundary,odom.header.stamp.toNSec(),mapper->event_point_hash_,
                           mapper->event_imu_hash_,odom.pose.pose.position.x,odom.pose.covariance);
  };
  REQUIRE(run(20)==run(200));
}
void RecoveryBreakAndPublish() {
  using namespace yh_livo;
  auto mapper=makeTestMapper();
  mapper->recovery_=std::make_shared<CorridorRecovery>();
  auto& r=*mapper->recovery_;
  r.config.mode="active"; r.config.stage="joint";
  auto& win=r.history.window;
  auto I=Eigen::MatrixXd::Identity(DIM_STATE,DIM_STATE).eval();
  REQUIRE(win.propagate(I,I,10.,2.));
  REQUIRE(win.update(I,Eigen::VectorXd::Zero(DIM_STATE),{},M3D::Identity(),true,128,24).ok);
  REQUIRE(win.retain(1,M3D::Identity(),V3D::Zero(),0.,5,true));
  auto& measures=mapper->LidarMeasures;
  measures.measures.emplace_back();
  measures.last_lio_update_time=measures.measures.back().vio_time=10.;
  mapper->_state.pos_end=V3D(2.,3.,4.);
  REQUIRE(mapper->commitEstimate());
  const auto generation=mapper->estimate_generation_;
  mapper->geoQuat.w=1.;
  mapper->publish_odometry(mapper->pubOdomAftMapped);
  const auto& msg=mapper->odomAftMapped;
  REQUIRE(msg.header.stamp==ros::Time(10,0) && msg.pose.pose.position.x==2.);
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI),world(new PointCloudXYZI);
  PointType p{};p.x=1.;p.y=2.;p.z=3.;cloud->push_back(p);
  mapper->transformLidar(mapper->_state.rot_end,mapper->_state.pos_end,cloud,world);
  REQUIRE(world->size()==1 && world->front().x==3. && world->front().z==7.);
  // A camera outage enters LIO mode. No pre-gap clone can be used after it.
  mapper->p_imu->imu_need_init=false;
  mapper->lio_only_event_=true;
  measures.measures.back().lio_time=10.1;
  mapper->prepareRecovery();
  REQUIRE(r.history.window.clones().empty());
  mapper->lio_only_event_=false;
  REQUIRE(win.propagate(I,I,10.2,2.));
  REQUIRE(win.update(I,Eigen::VectorXd::Zero(DIM_STATE),{},M3D::Identity(),true,128,24).ok);
  REQUIRE(win.retain(2,M3D::Identity(),V3D::Zero(),0.,5,true));
  ++mapper->propagation_revision_;
  REQUIRE(!mapper->commitEstimate());
  mapper->finishRecovery(false);
  REQUIRE(r.history.window.clones().empty());
  REQUIRE(mapper->estimate_generation_==generation);
  REQUIRE(mapper->voxelmap_manager->voxel_map_.empty());
}
void compressedCamShift() {
  for(double shift:{0.,.0018008003299918548}) {
    auto mapper=makeTestMapper();
    inputs(*mapper);
    mapper->img_time_offset=shift;
    auto message=boost::make_shared<sensor_msgs::CompressedImage>();
    message->header.stamp.fromSec(100.);
    message->format="jpeg";
    REQUIRE(cv::imencode(".jpg",cv::Mat(64,64,CV_8UC3,cv::Scalar(100,90,80)),message->data));
    const auto imu=mapper->imu_buffer.front()->header.stamp;
    const auto lidar=mapper->lid_header_time_buffer.front();
    mapper->img_compressed_cbk(message);
    REQUIRE(message->header.stamp.toSec()==100.);
    REQUIRE(!mapper->img_time_buffer.empty());
    REQUIRE(std::abs(mapper->img_time_buffer.front()-100.-shift)<=1e-6);
    REQUIRE(mapper->imu_buffer.front()->header.stamp==imu);
    REQUIRE(mapper->lid_header_time_buffer.front()==lidar);
  }
}
void cameraBeforeFirstScan() {
  for (bool serialized : {false, true}) {
    auto mapper = makeTestMapper();
    mapper->img_en = 1;
    mapper->lidar_en = 1;
    mapper->slam_mode_ = LIVO;
    mapper->img_buffer_max = 2;
    if (serialized) mapper->direct_bag_path_ = "test.bag";
    auto& measures = mapper->LidarMeasures;

    // Two early images and one valid exposure arrive before the first LiDAR
    // callback. Only the oldest image exceeds the bounded startup buffer.
    mapper->img_cbk(image(9.8));
    mapper->img_cbk(image(9.9));
    auto compressed = boost::make_shared<sensor_msgs::CompressedImage>();
    compressed->header.stamp.fromSec(10.05);
    compressed->format = "jpeg";
    REQUIRE(cv::imencode(".jpg", cv::Mat(64,64,CV_8UC3,cv::Scalar(80,80,80)), compressed->data));
    mapper->img_compressed_cbk(compressed);
    mapper->img_cbk(image(10.05));  // A duplicate still fails the monotonicity check.
    REQUIRE(mapper->primary_images_queued_ == 3 && mapper->camera_queue_evictions_ == 1);
    REQUIRE(mapper->img_time_buffer.size() == 2);
    REQUIRE(!mapper->sync_packages(measures));

    inputs(*mapper);
    REQUIRE(!mapper->sync_packages(measures));  // 9.9 precedes the first scan at 10.
    REQUIRE(mapper->img_time_buffer.size() == 1);
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg == LIO);
    REQUIRE(measures.measures.back().image_header_ns == compressed->header.stamp.toNSec());
    measures.last_lio_update_time = measures.measures.back().lio_time;
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg == VIO);
    REQUIRE(measures.measures.back().vio_time == 10.05);
  }
}
void pinImage() {
  auto mapper=makeTestMapper();inputs(*mapper);mapper->img_cbk(image(10.05,50));
  auto& measures=mapper->LidarMeasures;
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==LIO);
  const double stamp=measures.measures.back().lio_time;
  measures.last_lio_update_time=stamp;
  mapper->img_cbk(image(10.15,100));mapper->img_cbk(image(10.25,150));
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==VIO);
  REQUIRE(measures.measures.back().vio_time==stamp);
  REQUIRE(measures.measures.back().img.at<cv::Vec3b>(0,0)[0]==50);
  REQUIRE(mapper->img_time_buffer.front()==10.25); // completing the old pair must not consume the new image
}
void pendingAtEof() {
  auto mapper=makeTestMapper();inputs(*mapper);mapper->img_cbk(image(10.05));
  auto& measures=mapper->LidarMeasures;
  REQUIRE(mapper->sync_packages(measures));measures.last_lio_update_time=10.05;
  mapper->img_buffer.clear();mapper->img_time_buffer.clear();
  mapper->lid_raw_data_buffer.clear();mapper->lid_header_time_buffer.clear();mapper->imu_buffer.clear();
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==VIO);
  REQUIRE(measures.measures.back().vio_time==10.05);
}
void futureReserve() {
  auto mapper=makeTestMapper();inputs(*mapper,50);mapper->img_cbk(image(10.05));
  REQUIRE(mapper->sync_packages(mapper->LidarMeasures));
  REQUIRE(mapper->LidarMeasures.pcl_proc_cur->points.capacity()<=64);
  REQUIRE(mapper->LidarMeasures.pcl_proc_next->points.capacity()<=64);
  REQUIRE(mapper->lid_raw_data_buffer.size()==49);
}
void roundedCameraBoundary() {
  auto mapper=makeTestMapper();
  inputs(*mapper);
  mapper->lid_raw_data_buffer.front()->points.front().curvature=50.f;
  // 50.000001 ms rounds to 50 ms in a PCL point. The half-open split
  // defers this return to the next event. It must still be deskewed there.
  mapper->img_cbk(image(10.050000001));
  auto& measures=mapper->LidarMeasures;
  REQUIRE(mapper->sync_packages(measures));
  REQUIRE(measures.pcl_proc_cur->empty() && measures.pcl_proc_next->size()==2);
  REQUIRE(measures.pcl_proc_next->points.front().curvature==0.f);
  REQUIRE(measures.pcl_proc_next->points.back().curvature>39.99f);
}
void organizedScanAcrossCameras() {
  auto mapper=makeTestMapper();
  inputs(*mapper,1);
  auto scan=mapper->lid_raw_data_buffer.front();
  scan->clear();
  // Native organized order, every third return retained before any sorting.
  // The final retained point is early in its ring, well before the true scan end.
  for(int i=0;i<128*1024;i+=3) {
    PointType point{};
    point.x=1.;point.intensity=i;
    point.curvature=((i%1024+2)%1024)*1000.f/8192.f;
    scan->push_back(point);
  }
  mapper->accuracy_trace_=true;
  auto& measures=mapper->LidarMeasures;
  double previous=10.;
  for(double cut:{10.03125,10.0625,10.09375,10.109375,10.15625}) {
    if(cut>10.125) {
      mapper->lid_header_time_buffer.push_back(10.25);
      mapper->lid_raw_data_buffer.push_back(scan);
    }
    mapper->img_cbk(image(cut));
    REQUIRE(mapper->sync_packages(measures));
    REQUIRE(measures.lio_vio_flg==LIO);
    size_t consumed=0,remaining=0;
    for(size_t i=0;i<scan->size();++i) {
      const double stamp=10.+(*scan)[i].curvature/1000.;
      if(stamp>=previous && stamp<cut) {
        REQUIRE(consumed<measures.pcl_proc_cur->size());
        const auto& point=(*measures.pcl_proc_cur)[consumed++];
        REQUIRE(point.intensity==(*scan)[i].intensity);
        REQUIRE(std::abs(point.curvature-(stamp-previous)*1000.)<1e-5);
      } else if(stamp>=cut) {
        REQUIRE(remaining<mapper->accuracy_pending_points_.size());
        const auto& id=mapper->accuracy_pending_points_[remaining++];
        REQUIRE(id.first==10000000000ULL && id.second==i);
      }
    }
    REQUIRE(consumed==measures.pcl_proc_cur->size());
    REQUIRE(remaining==measures.pcl_proc_next->size());
    REQUIRE(mapper->lid_raw_data_buffer.size()==size_t(cut>10.125));
    measures.last_lio_update_time=cut;
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==VIO);
    previous=cut;
  }
}

void deskewUsesSampleInterval() {
  const double d=1./64.;
  auto sample=[d](int i) {
    auto msg=boost::make_shared<sensor_msgs::Imu>();
    msg->header.stamp.fromSec(10.+i*d);
    msg->angular_velocity.z=2.*i;
    msg->linear_acceleration.z=G_m_s2+2.*i;
    return msg;
  };
  for(const auto& times:std::vector<std::vector<double>>{{1.5*d,0,d,.5*d,2*d,.5*d},{1.5*d}}) {
    ImuProcess imu;
    StatesGroup state;
    state.gravity.z()=-G_m_s2;
    imu.resetForRelocalization(10.,sample(0),state,V3D(0.,0.,G_m_s2));
    LidarMeasureGroup event;
    event.lio_vio_flg=LIO; event.last_lio_update_time=10.;
    MeasureGroup measure;
    measure.lio_time=10.+2*d;measure.imu={sample(1),sample(2)};
    event.measures.push_back(measure);
    for(size_t i=0;i<times.size();++i) {
      PointType p{};p.x=1.;p.intensity=i;p.curvature=times[i]*1000.;
      event.pcl_proc_cur->push_back(p);
    }
    PointCloudXYZI::Ptr out(new PointCloudXYZI);
    REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
    REQUIRE(out->size()==times.size());
    float previous=-1.f;
    for(const auto& point:*out) {
      const double t=times.at(size_t(point.intensity));
      REQUIRE(point.curvature>=previous);
      previous=point.curvature;
      const double angle=t<=d ? t : d+3.*(t-d);
      const double z=t<=d ? .5*t*t : .5*d*d+d*(t-d)+1.5*(t-d)*(t-d);
      const Eigen::Vector3d expected(std::cos(angle-4.*d),std::sin(angle-4.*d),z-3.*d*d);
      REQUIRE((point.getVector3fMap().cast<double>()-expected).norm()<2e-6);
    }
  }
}

void midpointAcrossCameraCuts() {
  // Three camera events share one IMU interval. Both sensor signals ramp
  // from 0 to 8 after subtracting bias and gravity.
  constexpr double d=1./32.;
  auto sample=[](double stamp,double value) {
    auto msg=boost::make_shared<sensor_msgs::Imu>();
    msg->header.stamp.fromSec(stamp);
    msg->angular_velocity.z=value+.25;
    msg->linear_acceleration.z=G_m_s2+value+.5;
    return msg;
  };
  auto yaw=[](double angle){return Eigen::AngleAxisd(angle,V3D::UnitZ()).toRotationMatrix();};
  const auto right=sample(10.+d,8.);
  const M3D extrinsic=Eigen::AngleAxisd(.7,V3D::UnitX()).toRotationMatrix();
  const V3D lever(.3,-.2,.5);
  for(bool midpoint:{false,true}) {
    ImuProcess imu;
    if(midpoint) imu.setImuMidpoint(true); // Exercise the default path too.
    imu.set_extrinsic(lever,extrinsic);
    StatesGroup state;
    state.gravity.z()=-G_m_s2;
    state.bias_g.z()=.25;
    state.bias_a.z()=.5;
    imu.resetForRelocalization(10.,sample(10.,0.),state,V3D(0.,0.,G_m_s2));
    PointCloudXYZI::Ptr out(new PointCloudXYZI);
    double previous=0.;
    for(double end:{d/4.,3.*d/4.,d}) {
      LidarMeasureGroup event;
      event.lio_vio_flg=LIO;
      event.last_lio_update_time=10.+previous;
      event.measures.emplace_back();
      event.measures.back().lio_time=10.+end;
      if(end<d) event.measures.back().imu_after_end=right;
      else event.measures.back().imu.push_back(right);
      if(previous==0.) {
        for(double t:{end,end/2.,0.}) {
          PointType p{};p.x=1.;p.curvature=t*1000.;
          event.pcl_proc_cur->push_back(p);
        }
      }
      REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
      const double angle=midpoint ? 4.*end*end/d : 4.*end;
      REQUIRE(state.rot_end.isApprox(yaw(angle),1e-12));
      REQUIRE(std::abs(state.vel_end.z()-angle)<1e-12);
      REQUIRE(std::abs(imu.angularSpeedRadps()-8.*end/d)<1e-12);
      if(previous==0.) {
        REQUIRE(out->size()==3);
        for(const auto& point:*out) {
          const double t=point.curvature/1000.;
          const double delta=(midpoint ? 4.*t*t/d : 4.*t)-angle;
          const V3D shift(0.,0.,.5*(angle/end)*(t*t-end*end));
          const V3D expected=extrinsic.transpose()*
              (yaw(delta)*(extrinsic*V3D::UnitX()+lever)+shift-lever);
          REQUIRE((point.getVector3fMap().cast<double>()-expected).norm()<2e-6);
        }
      } else REQUIRE(out->empty());
      previous=end;
    }
  }
}

void midpointAccelerationAndEventPeak() {
  constexpr double d=1./64.;
  auto sample=[d](int i,double rate) {
    auto msg=boost::make_shared<sensor_msgs::Imu>();
    msg->header.stamp.fromSec(10.+i*d);
    msg->angular_velocity.z=rate;
    msg->linear_acceleration.x=2.;
    msg->linear_acceleration.z=G_m_s2;
    return msg;
  };
  ImuProcess imu;
  imu.setImuMidpoint(true);
  StatesGroup state;
  state.gravity.z()=-G_m_s2;
  imu.resetForRelocalization(10.,sample(0,4.),state,V3D(0.,0.,G_m_s2));
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  LidarMeasureGroup event;
  event.lio_vio_flg=LIO;
  event.last_lio_update_time=10.;
  event.measures.emplace_back();
  auto& m=event.measures.back();
  m.lio_time=10.+d;
  m.imu={sample(1,4.)};
  REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
  const V3D acc(2.*std::cos(2.*d),2.*std::sin(2.*d),0.);
  REQUIRE((state.vel_end-d*acc).norm()<1e-12);
  REQUIRE((state.pos_end-.5*d*d*acc).norm()<1e-12);
  REQUIRE(imu.angularSpeedRadps()==4. && out->empty());

  m.lio_time=10.+4.*d;
  m.imu={sample(2,12.),sample(3,0.),sample(4,0.)};
  REQUIRE(imu.Process2(event,state,out,[]{return false;})==ImuProcess::Result::Rejected);
  REQUIRE(imu.angularSpeedRadps()==4. && event.last_lio_update_time==10.+d);
  REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
  REQUIRE(imu.angularSpeedRadps()==12. && out->empty());
  // A quiet event must not inherit the peak or poses of the empty events.
  m.lio_time=10.+5.*d;
  m.imu={sample(5,0.)};
  PointType point{};point.x=1.;point.curvature=d*1000.;
  event.pcl_proc_cur->push_back(point);
  REQUIRE(imu.Process2(event,state,out)==ImuProcess::Result::Propagated);
  REQUIRE(imu.angularSpeedRadps()==0. && out->size()==1);
  REQUIRE((out->front().getVector3fMap().cast<double>()-V3D::UnitX()).norm()<2e-6);
}

void cameraGap() {
  auto mapper=makeTestMapper();inputs(*mapper,25);mapper->img_cbk(image(12.));
  auto& measures=mapper->LidarMeasures;measures.last_lio_update_time=10.;
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==LIO);
  REQUIRE(measures.measures.back().lio_time<10.11);
  REQUIRE(measures.pcl_proc_cur->size()<=2);
  double last=measures.measures.back().lio_time;bool reached_image=false;
  for(int i=0;i<40;++i) {
    measures.last_lio_update_time=last;
    REQUIRE(mapper->sync_packages(measures));
    REQUIRE(measures.measures.size()==1);
    if(measures.lio_vio_flg==VIO) {REQUIRE(measures.measures.back().vio_time==12.);reached_image=true;break;}
    const double next=measures.measures.back().lio_time;
    REQUIRE(next>=last && next-last<=.6);REQUIRE(measures.pcl_proc_cur->size()<20);last=next;
  }
  REQUIRE(reached_image);
}
void carryAcrossGap() {
  auto mapper=makeTestMapper();inputs(*mapper,25);mapper->img_cbk(image(10.05));
  auto& measures=mapper->LidarMeasures;
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.pcl_proc_next->size()==1);
  REQUIRE(measures.pcl_proc_cur->points.front().intensity==0);
  measures.last_lio_update_time=10.05;REQUIRE(mapper->sync_packages(measures));
  REQUIRE(measures.lio_vio_flg==VIO);
  REQUIRE(mapper->sync_packages(measures));
  REQUIRE(measures.lio_vio_flg==LIO);REQUIRE(!measures.measures.back().imu.empty());
  REQUIRE(measures.pcl_proc_cur->size()==3);
  REQUIRE(measures.pcl_proc_cur->points.front().intensity==1);
  REQUIRE(std::abs(measures.pcl_proc_cur->points.front().curvature-40.)<1e-3);
  REQUIRE(measures.pcl_proc_cur->points[1].intensity==2);
  REQUIRE(std::abs(measures.pcl_proc_cur->points[1].curvature-50.)<1e-3);
  REQUIRE(std::abs(measures.pcl_proc_cur->points[2].curvature-140.)<1e-3);
  REQUIRE(std::abs(measures.measures.back().lio_time-10.19)<1e-5);
  measures.last_lio_update_time=10.19;mapper->img_cbk(image(10.25));
  REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==LIO);
  REQUIRE(measures.pcl_proc_cur->size()==1);REQUIRE(measures.pcl_proc_cur->points.front().intensity==4);
  REQUIRE(std::abs(measures.pcl_proc_cur->points.front().curvature-10.)<1e-3);
  measures.last_lio_update_time=10.25;REQUIRE(mapper->sync_packages(measures));REQUIRE(measures.lio_vio_flg==VIO);
}
void scanSourcesWithoutRecording() {
  auto mapper=makeTestMapper();
  mapper->img_en=mapper->lidar_en=1;
  mapper->imu_en=true;
  mapper->slam_mode_=LIVO;
  mapper->collect_scan_ids_=true;
  REQUIRE(!mapper->record_observations_ && !mapper->accuracy_trace_);
  mapper->p_pre->set(false,XT32,.1,1);
  // These header nanoseconds cannot be reconstructed from double seconds.
  const ros::Time first(1649856240,17),second(1649856240,100000023);
  const int64_t a=first.toNSec(),b=second.toNSec();
  for(const auto stamp:{first,second}) {
    pcl::PointCloud<xt32_ros::Point> raw;
    for(double offset:{0.,.06,.09}) {
      xt32_ros::Point point{};
      point.x=2.;
      point.timestamp=stamp.toSec()+offset;
      raw.push_back(point);
    }
    auto message=boost::make_shared<sensor_msgs::PointCloud2>();
    pcl::toROSMsg(raw,*message);
    message->header.stamp=stamp;
    mapper->standard_pcl_cbk(message);
  }
  auto imu=boost::make_shared<sensor_msgs::Imu>();
  imu->header.stamp=ros::Time(1649856240,300000000);
  mapper->imu_buffer.push_back(imu);
  mapper->last_timestamp_imu=imu->header.stamp.toSec();
  auto& measures=mapper->LidarMeasures;
  auto cut=[&](double offset,const std::vector<int64_t>& ids,size_t count) {
    mapper->img_cbk(image(first.toSec()+offset));
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==LIO);
    REQUIRE(measures.pcl_proc_cur->size()==count);
    REQUIRE(mapper->contributing_scans_==ids);
    measures.last_lio_update_time=measures.measures.back().lio_time;
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==VIO);
    REQUIRE(mapper->contributing_scans_==ids);
  };
  cut(.04,{a},1);
  cut(.14,{a,b},3);
  cut(.17,{b},1);
}
void interruptedLioMergeHasNoScanIdentity() {
  for(bool record:{false,true}) {
    auto mapper=makeTestMapper();
    inputs(*mapper,8);
    mapper->record_observations_=record;
    mapper->collect_scan_ids_=true;
    mapper->scan_recovery_min_gate_=.15;
    for(double stamp:mapper->lid_header_time_buffer)
      mapper->scan_source_ns_[stamp]=ros::Time(stamp).toNSec();
    mapper->imu_buffer.pop_back(); // IMU coverage ends at 10.10, before the merged scan ends.
    mapper->last_timestamp_imu=mapper->imu_buffer.back()->header.stamp.toSec();
    auto& measures=mapper->LidarMeasures;
    mapper->img_cbk(image(10.05));
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==LIO);
    measures.last_lio_update_time=measures.measures.back().lio_time;
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==VIO);
    REQUIRE(mapper->contributing_scans_==std::vector<int64_t>{10000000000LL});
    mapper->recovery_scans_.push_back({10050000000LL,10000000000LL,mapper->event_revision_});

    // The camera queue is empty. Merge the old tail with the next scan,
    // then wait for IMU coverage without ever reaching LIO map admission.
    REQUIRE(!mapper->sync_packages(measures));
    REQUIRE(mapper->lio_only_event_ && mapper->combined_tail_);
    REQUIRE(mapper->recovery_scans_.empty());
    mapper->img_cbk(image(10.095));
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==LIO);
    REQUIRE(!mapper->lio_only_event_ && measures.pcl_proc_cur->size()==1);
    REQUIRE(measures.pcl_proc_cur->front().intensity==1); // Only the 10.00 scan's tail.
    measures.last_lio_update_time=measures.measures.back().lio_time;
    REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==VIO);
    const auto& ids=mapper->contributing_scans_;
    REQUIRE(ids.empty() || ids.front()==0);

    // A later cut mixes the unidentified tail and the next real scan.
    // Only the following cut has an unambiguous physical source again.
    auto imu=boost::make_shared<sensor_msgs::Imu>();
    imu->header.stamp.fromSec(10.4);
    mapper->imu_buffer.push_back(imu);
    mapper->last_timestamp_imu=imu->header.stamp.toSec();
    for(double stamp:{10.25,10.295}) {
      mapper->img_cbk(image(stamp));
      REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==LIO);
      measures.last_lio_update_time=measures.measures.back().lio_time;
      REQUIRE(mapper->sync_packages(measures) && measures.lio_vio_flg==VIO);
      if(stamp==10.25) REQUIRE(ids.empty() || ids.front()==0);
      else REQUIRE(ids==std::vector<int64_t>{10200000000LL});
    }
  }
}
void queueLimit() {
  ros::NodeHandle params("~");params.setParam("common/max_lidar_buffer",3);
  auto mapper=makeTestMapper();mapper->lidar_en=1;
  mapper->p_pre->point_filter_num=1;
  auto msg=boost::make_shared<livox_ros_driver2::CustomMsg>();msg->point_num=6;msg->points.resize(6);
  for(int i=0;i<6;++i){msg->points[i].x=1.f+.1f*i;msg->points[i].line=0;msg->points[i].offset_time=i*1000000;}
  bool rejected=false;
  for(int i=0;i<4;++i) {
    msg->header.stamp.fromSec(10.+.1*i);
    try {mapper->livox_pcl_cbk(msg);}catch(const std::runtime_error&){rejected=true;break;}
    REQUIRE(!mapper->lid_raw_data_buffer.back()->empty());
  }
  REQUIRE(rejected);REQUIRE(mapper->lid_raw_data_buffer.size()<=3);
  params.deleteParam("common/max_lidar_buffer");
}
void imuTimeOffset() {
  ros::NodeHandle params("~");
  const std::string key="time_offset/imu_time_offset";
  for(int64_t delta : {0LL,-9000000LL,9000000LL}) {
    if(delta) params.setParam(key,delta*1.e-9);
    auto mapper=makeTestMapper();
    if(delta) params.deleteParam(key);
    mapper->imu_en=true;
    mapper->imu_prop_enable=true;
    mapper->p_imu->imu_need_init=false;
    const uint64_t ns=1517157223000000000ULL+(delta>0?997000013:3000013);
    const uint64_t expected=static_cast<int64_t>(ns)+delta;
    auto msg=boost::make_shared<sensor_msgs::Imu>();
    msg->header.stamp.fromNSec(ns);
    msg->linear_acceleration.z=9.81;
    mapper->imu_cbk(msg);
    REQUIRE(msg->header.stamp.toNSec()==ns);
    REQUIRE(mapper->imu_headers_.first_ns==ns && mapper->imu_headers_.last_ns==ns);
    REQUIRE(mapper->imu_headers_.count==1 && mapper->imu_buffer.size()==1);
    REQUIRE(mapper->imu_buffer.front()->header.stamp.toNSec()==expected);
    REQUIRE(mapper->last_imu_stamp_.toNSec()==expected);
    REQUIRE(mapper->newest_imu.header.stamp.toNSec()==expected);
    REQUIRE(mapper->prop_imu_buffer.size()==1);
    REQUIRE(mapper->prop_imu_buffer.front().header.stamp.toNSec()==expected);
    mapper->imu_cbk(msg);
    REQUIRE(mapper->imu_buffer.size()==1 && mapper->imu_headers_.count==2);
  }
  for(double delta : {-0.009,0.009}) {
    params.setParam(key,delta);
    auto mapper=makeTestMapper();
    params.deleteParam(key);
    mapper->imu_en=true;
    auto msg=boost::make_shared<sensor_msgs::Imu>();
    msg->header.stamp=delta<0?ros::Time(0,3000000):ros::Time(4294967295U,999000000);
    msg->linear_acceleration.z=9.81;
    mapper->imu_cbk(msg);
    REQUIRE(mapper->imu_rejections_==1 && mapper->imu_buffer.empty());
    REQUIRE(mapper->imu_headers_.first_ns==msg->header.stamp.toNSec());
  }
}
void imuLimit() {
  ros::NodeHandle params("~");params.setParam("common/max_imu_buffer",3);
  auto mapper=makeTestMapper();mapper->imu_en=true;bool rejected=false;
  for(int i=0;i<4;++i) {
    auto msg=boost::make_shared<sensor_msgs::Imu>();msg->header.stamp.fromSec(10.+.005*i);msg->linear_acceleration.z=9.81;
    try{mapper->imu_cbk(msg);}catch(const std::runtime_error&){rejected=true;break;}
  }
  REQUIRE(rejected);REQUIRE(mapper->imu_buffer.size()<=3);params.deleteParam("common/max_imu_buffer");
}
void sparseVoxelExtent() {
  auto mapper=makeTestMapper();PointCloudXYZI::Ptr cloud(new PointCloudXYZI);
  for(int i=0;i<4;++i) {
    PointType point;const float value=(i<2 ? 0.f : 1000.f)+.01f+.02f*(i%2);
    point.x=point.y=point.z=value;point.intensity=2.f+2.f*i;cloud->push_back(point);
  }
  mapper->downSizeFilterSurf.setLeafSize(.1f,.1f,.1f);mapper->downSizeFilterSurf.setInputCloud(cloud);
  PointCloudXYZI filtered;mapper->downSizeFilterSurf.filter(filtered);
  REQUIRE(filtered.size()==2);
  REQUIRE(std::abs(filtered.front().x-.02f)<1e-5 && std::abs(filtered.front().intensity-3.f)<1e-5);
  REQUIRE(std::abs(filtered.back().x-1000.02f)<1e-3 && std::abs(filtered.back().intensity-7.f)<1e-5);
}
void BiasAndGravityTrace() {
  auto mapper=makeTestMapper();
  auto& imu=*mapper->p_imu;
  imu.set_stationary_init(true,.1,.05,.1);
  imu.set_imu_init_frame_num(10);
  for(int phase=0;phase<3;++phase) {
    LidarMeasureGroup event;
    event.lio_vio_flg=LIO;
    MeasureGroup m;
    for(int i=0;i<16;++i) {
      auto msg=boost::make_shared<sensor_msgs::Imu>();
      msg->header.stamp.fromNSec(10000000000ULL+phase*200000000ULL+i*10000000ULL);
      msg->linear_acceleration.z=G_m_s2+(phase==0?2.:0.);
      msg->angular_velocity.x=phase==1?.6:.012;
      m.imu.push_back(msg);
    }
    m.lio_time=m.imu.back()->header.stamp.toSec();
    event.measures.push_back(m);
    REQUIRE(imu.Process2(event,mapper->_state,mapper->feats_undistort)==ImuProcess::Result::Initializing);
    REQUIRE(imu.imu_need_init==(phase!=2));
    REQUIRE(std::abs(mapper->_state.bias_g.x()-(phase==2?.012:0.))<1e-10);
  }
  REQUIRE(std::abs(mapper->_state.gravity.z()+G_m_s2)<1e-10);
  REQUIRE(imu.initializationWindow().first>=10400000000ULL);
  REQUIRE(imu.initializationWindow().second==10550000000ULL);
  mapper->state_propagat=mapper->_state;
  runVisualUpdate(*mapper);
  auto before=mapper->_state;
  mapper->sa_vio=std::make_shared<SAVioManager>();
  MeasureGroup event;
  event.image_header_ns=10600000001ULL;
  event.image_correction_ns=-1;
  event.vio_time=10.6;
  mapper->LidarMeasures.measures.push_back(event);
  mapper->recordLivoFrame(InfoForm6{},0.,0.);
  const auto path=std::filesystem::temp_directory_path()/("bias-trace-"+std::to_string(ros::WallTime::now().toNSec()));
  mapper->evaluation_output_dir_=path.string();
  mapper->record_observations_=true;
  mapper->initializeLoopClosure();
  mapper->recordLivoFrame(InfoForm6{},0.,0.);
  mapper->observation_stream_.flush();
  REQUIRE(mapper->_state.cov==before.cov && mapper->_state.bias_g==before.bias_g &&
          mapper->_state.gravity==before.gravity && mapper->_state.pos_end==before.pos_end);
  std::ifstream trace(path/"observations.csv");
  std::string header,row;
  REQUIRE(std::getline(trace,header) && std::getline(trace,row));
  REQUIRE(header.find("innovation")!=std::string::npos && header.find("correction")!=std::string::npos);
  const std::string identity="10600000000,10600000001,-1,";
  REQUIRE(row.find(identity)==0 && std::abs(std::stod(row.substr(identity.size()))-.012)<1e-10);
  REQUIRE(row.find(",10550000000,")!=std::string::npos);
  REQUIRE(std::count(header.begin(),header.end(),',')==std::count(row.begin(),row.end(),','));
  // A guard-only rejection must also reach the loop/export snapshot.
  mapper->voxelmap_manager->map_update_blocked_=true;
  mapper->admitFrame();
  mapper->recordLivoFrame(InfoForm6{},0.,0.);
  mapper->observation_stream_.flush();
  REQUIRE(std::getline(trace,row));
  REQUIRE(row.find(",1,0,degenerate_guard,")!=std::string::npos);
  mapper->revokeImuLocked("test discontinuity");
  REQUIRE(!mapper->commitEstimate());
  std::filesystem::remove_all(path);
}
void NoSupportKeepsImuTurn() {
  auto mapper=makeTestMapper();
  mapper->imu_en=true;
  mapper->degenerate_attitude_hold_=true;
  mapper->have_last_good_att_=true;
  mapper->last_good_att_state_=mapper->_state;
  mapper->state_propagat.rot_end=Eigen::AngleAxisd(.08,V3D::UnitZ()).toRotationMatrix();
  mapper->state_propagat.bias_g=V3D(.01,0.,0.);
  mapper->_state=mapper->state_propagat;
  mapper->voxelmap_manager->state_=mapper->_state;
  mapper->voxelmap_manager->degenerate_update_=true;
  mapper->applyDegenerateAttitudeHold();
  REQUIRE(mapper->_state.rot_end==mapper->state_propagat.rot_end);
  REQUIRE(mapper->voxelmap_manager->state_.rot_end==mapper->state_propagat.rot_end);
  REQUIRE(mapper->_state.bias_g==mapper->state_propagat.bias_g);
}
void SplitScanBootstrap() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  m.config_setting_.observability_en_=true;
  m.config_setting_.adaptive_support_en_=false;
  m.config_setting_.baseline_lio_association_en_=true;
  auto observe=[&](double stamp,int mask) {
    mapper->LidarMeasures.last_lio_update_time=stamp;
    mapper->feats_down_body->clear();
    for(int k=0;k<3;++k) if(mask & (1<<k)) {
      for(int i=-18;i<=18;++i) for(int j=-18;j<=18;++j) {
        PointType p{};
        p.data[k]=2.25;
        p.data[(k+1)%3]=i*.06;
        p.data[(k+2)%3]=j*.06;
        mapper->feats_down_body->push_back(p);
      }
    }
    m.feats_down_size_=mapper->feats_down_body->size();
    mapper->estimateJoint(nullptr,0.);
    mapper->_state=m.state_;
    REQUIRE(mapper->commitEstimate());
    if(mask==1) {
      auto marker=m.pv_list_.front();
      marker.point_w=V3D::Constant(100.5*m.config_setting_.max_voxel_size_);
      m.pv_list_.push_back(marker);
    }
    mapper->admitFrame();
  };
  // A stale scan cannot supply the other two walls. Repeated views of
  // one wall also cannot authorise insertion.
  observe(.2,7);
  observe(1.,7);
  REQUIRE(!m.lastUpdateSucceeded() && m.voxel_map_.empty());
  REQUIRE(mapper->weak_since_==.2);
  ++mapper->event_revision_;
  ++mapper->propagation_revision_;
  observe(1.025,7);
  REQUIRE(!m.lastUpdateSucceeded() && m.voxel_map_.empty());
  REQUIRE(mapper->weak_since_==1.025);
  observe(1.025,7);
  REQUIRE(!m.lastUpdateSucceeded() && m.voxel_map_.empty());
  observe(2.,1);
  observe(2.025,1);
  REQUIRE(m.voxel_map_.empty() && m.map_update_blocked_);
  // Three partial camera-time slices together cover all three walls.
  observe(2.05,2);
  observe(2.075,4);
  REQUIRE(m.voxel_map_.empty() && m.map_update_blocked_);
  observe(2.1,7);
  REQUIRE(m.lastUpdateSucceeded() && !m.map_update_blocked_);
  REQUIRE(!m.voxel_map_.empty() && !mapper->provisional_map_);
  REQUIRE(m.voxel_map_.count(VOXEL_LOCATION(100,100,100))==0);
}
void AdaptiveBootstrapOverlap() {
  // Three independent surfaces. Each narrow slice has only 16 returns
  // per patch, so the first admitted slice alone cannot support a fit.
  enum Scenario { Disabled, Sparse, Dense, Expired, SinglePlane, InvalidPrior };
  for (auto mode : {Disabled, Sparse, Dense, Expired, SinglePlane, InvalidPrior}) {
    const bool overlap = mode != Disabled;
    const bool dense = mode == Dense;
    const bool expired = mode == Expired;
    auto mapper=makeTestMapper();
    mapper->bootstrap_overlap_en_=overlap;
    auto& m=*mapper->voxelmap_manager;
    m.config_setting_.observability_en_=true;
    m.config_setting_.adaptive_support_en_=true;
    AdaptiveVoxelConfig cfg;
    cfg.n_pca=25;
    cfg.voxel_size=1.;
    cfg.support_radius_m=1.;
    m.adaptive_map_=std::make_unique<AdaptiveVoxelGrid>(cfg);
    m.config_setting_.max_voxel_size_=1.;
    m.config_setting_.scale1_radius_=1.;
    m.config_setting_.adaptive_n_pca_=25;
    m.config_setting_.max_points_num_=50;
    auto frame=[&](double stamp,int size,bool one_dense_plane=false) {
      mapper->LidarMeasures.last_lio_update_time=stamp;
      mapper->feats_down_body->clear();
      for(int k=0;k<3;++k) {
        const int width=one_dense_plane && k==0 ? 6 : size;
        for(int i=0;i<width;++i) for(int j=0;j<width;++j) {
          PointType p{};
          p.data[k]=4.5f;
          p.data[(k+1)%3]=.5f+.1f*(i-.5f*(width-1));
          p.data[(k+2)%3]=.5f+.1f*(j-.5f*(width-1));
          mapper->feats_down_body->push_back(p);
        }
      }
      m.feats_down_size_=mapper->feats_down_body->size();
      mapper->estimateJoint(nullptr,0.);
      mapper->_state=m.state_;
      REQUIRE(mapper->commitEstimate());
      mapper->admitFrame();
    };
    frame(1.,6);
    REQUIRE(mapper->provisional_map_ && m.adaptive_map_->size()==0);
    // 16 matches on just one plane occupy only four independent patches.
    frame(1.1,dense ? 6 : 4,mode==SinglePlane);
    REQUIRE(!m.map_update_blocked_ && m.adaptive_map_->size()==3);
    auto full=[&](const AdaptiveVoxelKey& key){return dense || (mode==SinglePlane && key.x==4);};
    for(const auto& cell:m.adaptive_map_->cells()) REQUIRE(cell.second.n==(full(cell.first) ? 36 : 16));
    if(mode==InvalidPrior) {
      REQUIRE(mapper->provisional_map_);
      mapper->LidarMeasures.last_lio_update_time=1.2;
      mapper->state_propagat.cov(10,10)=-1.;
      mapper->estimateJoint(nullptr,0.);
      REQUIRE(!mapper->commitEstimate());
      REQUIRE(!mapper->provisional_map_);
      continue;
    }
    // If the permanent grid can support a solve, missing seed planes must
    // have no effect. An expired seed cannot rescue an underfull grid.
    if(dense) {
      REQUIRE(mapper->provisional_map_);
      mapper->provisional_map_->adaptive_map_->clear();
    }
    frame(expired ? 1.6 : 1.2,4);
    REQUIRE(m.map_update_blocked_==(!overlap || expired));
    REQUIRE(!mapper->provisional_map_);
    if(overlap && !expired) {
      for(const auto& cell:m.adaptive_map_->cells()) REQUIRE(cell.second.n==(full(cell.first) ? 50 : 32));
      frame(1.3,4);
      REQUIRE(!m.map_update_blocked_ && !mapper->provisional_map_);
    }
  }
}
void QualityAdmissionAndContinuity() {
  auto mapper=makeTestMapper();
  auto& m=*mapper->voxelmap_manager;
  m.config_setting_.observability_en_=true;
  m.config_setting_.adaptive_support_en_=false;
  mapper->LidarMeasures.last_lio_update_time=1.;
  auto frame=[&](int surfaces) {
    mapper->feats_down_body->clear();
    for(int k=0;k<surfaces;++k) for(int i=-18;i<=18;++i) for(int j=-18;j<=18;++j) {
      PointType p{};
      p.data[k]=2.25;
      p.data[(k+1)%3]=i*.06;
      p.data[(k+2)%3]=j*.06;
      mapper->feats_down_body->push_back(p);
    }
    m.feats_down_size_=mapper->feats_down_size=mapper->feats_down_body->size();
    mapper->estimateJoint(nullptr,0.);
    mapper->_state=m.state_;
    REQUIRE(mapper->commitEstimate());
    // Give the withheld frame a uniquely identifiable, distant point.
    if(surfaces==1) {
      REQUIRE(!m.pv_list_.empty());
      auto marker=m.pv_list_.front();
      marker.point_w=V3D::Constant(100.5*m.config_setting_.max_voxel_size_);
      m.pv_list_.push_back(marker);
    }
    mapper->admitFrame();
    mapper->LidarMeasures.last_lio_update_time+=.1;
  };
  frame(3);
  REQUIRE(!m.lastUpdateSucceeded() && m.map_update_blocked_);
  REQUIRE(m.voxel_map_.empty() && mapper->provisional_map_);
  frame(3);
  REQUIRE(m.lastUpdateSucceeded() && !m.map_update_blocked_);
  REQUIRE(!m.voxel_map_.empty() && !mapper->provisional_map_);
  const auto count=m.voxel_map_.size();
  auto contents=[&] {
    std::map<const VoxelOctoTree*,std::vector<double>> result;
    std::function<void(const VoxelOctoTree*)> visit=[&](const VoxelOctoTree* node) {
      if(!node) return;
      auto& stats=result[node];
      stats={double(node->n_stats_),double(node->temp_points_.size()),double(node->new_points_)};
      stats.insert(stats.end(),node->s1_.data(),node->s1_.data()+3);
      stats.insert(stats.end(),node->S2_.data(),node->S2_.data()+9);
      for(auto child:node->leaves_) visit(child);
    };
    for(const auto& kv:m.voxel_map_) visit(kv.second);
    return result;
  };
  const auto saved=contents();
  const auto generation=mapper->estimate_generation_;
  frame(1);
  REQUIRE(m.lastUpdateSucceeded() && m.map_update_blocked_);
  REQUIRE(mapper->estimate_generation_==generation+1);
  REQUIRE(m.voxel_map_.size()==count);
  REQUIRE(contents()==saved);
  frame(0);
  REQUIRE(!m.lastUpdateSucceeded() && m.map_update_blocked_ && m.voxel_map_.size()==count);
  REQUIRE(contents()==saved);
  frame(3);
  REQUIRE(m.lastUpdateSucceeded() && !m.map_update_blocked_);
  REQUIRE(m.voxel_map_.count(VOXEL_LOCATION(100,100,100))==0);
  REQUIRE(!mapper->provisional_map_);
}
void featureOverlay() {
  auto mapper=makeTestMapper();
  vk::PinholeCamera camera(64,64,1.,40,40,32,32);
  mapper->sa_vio=std::make_shared<SAVioManager>();mapper->sa_vio->setCamera(&camera);
  mapper->sa_vio->setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  SAVioConfig config;config.min_obs=1;config.parallax_min_px=0.;mapper->sa_vio->setConfig(config);
  cv::Mat raw(64,64,CV_8UC3,cv::Scalar(80,80,80));InfoForm6 info;double q;
  mapper->sa_vio->buildVisualInfoForm(raw,mapper->_state,info,q);
  pointWithVar point;point.point_b=point.point_w=V3D(0,0,3);point.normal=V3D(0,0,1);
  mapper->sa_vio->advanceWindow(raw,mapper->_state,{point},10.);
  REQUIRE(mapper->sa_vio->window().back().obs.size()==1);
  image_transport::ImageTransport transport(mapper->nh);
  auto publisher=transport.advertise("/test/feature_image",1);
  sensor_msgs::Image::ConstPtr received;
  auto subscriber=mapper->nh.subscribe<sensor_msgs::Image>("/test/feature_image",1,
    [&](const sensor_msgs::Image::ConstPtr& msg){received=msg;});
  const auto end=ros::WallTime::now()+ros::WallDuration(3);
  while(subscriber.getNumPublishers()==0 && ros::WallTime::now()<end){ros::spinOnce();ros::WallDuration(.01).sleep();}
  REQUIRE(subscriber.getNumPublishers()>0);
  mapper->LidarMeasures.last_lio_update_time=10.;mapper->publish_img_rgb(publisher,mapper->sa_vio);
  const auto deadline=ros::WallTime::now()+ros::WallDuration(3);
  while(!received && ros::WallTime::now()<deadline){ros::spinOnce();ros::WallDuration(.01).sleep();}
  REQUIRE(received);auto displayed=cv_bridge::toCvCopy(received,"bgr8")->image;
  REQUIRE(cv::norm(displayed(cv::Rect(29,29,7,7)),raw(cv::Rect(29,29,7,7)),cv::NORM_INF)>0);
  REQUIRE(cv::norm(mapper->sa_vio->debugImage(),raw,cv::NORM_INF)==0);
  REQUIRE(received->header.stamp.toSec()==10.);
  cv::Mat full(128,128,CV_8UC3,cv::Scalar(80,80,80));mapper->sa_vio->setDebugImage(full);
  received.reset();mapper->publish_img_rgb(publisher,mapper->sa_vio);
  const auto full_end=ros::WallTime::now()+ros::WallDuration(3);
  while(!received && ros::WallTime::now()<full_end){ros::spinOnce();ros::WallDuration(.01).sleep();}
  REQUIRE(received);displayed=cv_bridge::toCvCopy(received,"bgr8")->image;
  REQUIRE(cv::norm(displayed(cv::Rect(61,61,7,7)),full(cv::Rect(61,61,7,7)),cv::NORM_INF)>0);
  REQUIRE(cv::norm(mapper->sa_vio->debugImage(),full,cv::NORM_INF)==0);
}
}
#include "corridor_runtime_test.h"
int main(int argc,char** argv) {
  ros::init(argc,argv,"replay_runtime_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"BootstrapAndRejection",BootstrapAndRejection},{"CommitAndAdmission",CommitAndAdmission},
    {"MainStreamsOnly",MainStreamsOnly},
    {"CorridorExactImageStamp",CorridorExactImageStamp},
    {"CorridorInterruptedMapFails",CorridorInterruptedMapFails},
    {"EchoTimeAndIdentity",EchoTimeAndIdentity},
    {"EchoResetAndMissing",EchoResetAndMissing},
    {"OnlineZeroVisual",OnlineZeroVisual},
    {"LaserModeIsolation",LaserModeIsolation},
    {"RecoveryCausalPrefix",RecoveryCausalPrefix},{"RecoveryBreakAndPublish",RecoveryBreakAndPublish},
    {"RecoveryInvalidSetup",RecoveryInvalidSetup},{"RecoveryOffShadowParity",RecoveryOffShadowParity},
    {"BiasAndGravityTrace",BiasAndGravityTrace},{"CompressedCamShift",compressedCamShift},{"PinnedImageAcrossCallbacks",pinImage},{"PendingVioAtEof",pendingAtEof},
    {"CameraBeforeFirstScan",cameraBeforeFirstScan},{"ReserveOnlyConsumedScans",futureReserve},{"CameraGapUsesBoundedLioEvents",cameraGap},
    {"OrganizedScanAcrossCameras",organizedScanAcrossCameras},{"DeskewUsesSampleInterval",deskewUsesSampleInterval},
    {"ImuTimeOffset",imuTimeOffset},
    {"RoundedCameraBoundary",roundedCameraBoundary},
    {"MidpointAcrossCameraCuts",midpointAcrossCameraCuts},
    {"MidpointAccelerationAndEventPeak",midpointAccelerationAndEventPeak},
    {"CarrySurvivesLivoLioTransitions",carryAcrossGap},{"MappingQueueHasFiniteLimit",queueLimit},
    {"ScanSourcesWithoutRecording",scanSourcesWithoutRecording},
    {"InterruptedLioMergeHasNoScanIdentity",interruptedLioMergeHasNoScanIdentity},
    {"ImuQueueHasFiniteLimit",imuLimit},{"SparseVoxelExtentPreservesResolution",sparseVoxelExtent},
    {"NoSupportKeepsImuTurn",NoSupportKeepsImuTurn},{"SplitScanBootstrap",SplitScanBootstrap},
    {"QualityAdmissionAndContinuity",QualityAdmissionAndContinuity},
    {"AdaptiveBootstrapOverlap",AdaptiveBootstrapOverlap},
    {"FeatureOverlayKeepsColorImageRaw",featureOverlay}});
}
