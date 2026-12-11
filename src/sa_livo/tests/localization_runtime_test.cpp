#include "mapper_fixture.h"
#include <opencv2/imgcodecs.hpp>
#include <tf2_msgs/TFMessage.h>
#include <rosbag/bag.h>
#include <future>
#include <filesystem>
#include <unistd.h>

namespace {
sensor_msgs::Image::Ptr imageAt(double stamp) {
  auto image=boost::make_shared<sensor_msgs::Image>();
  image->header.stamp.fromSec(stamp);image->height=8;image->width=8;
  image->encoding="bgr8";image->step=24;image->data.assign(192,127);
  return image;
}
void enableLocalization(LIVMapper& mapper) {
  mapper.localization_config_.enabled=true;
  sa_localization::Cloud cloud;
  for(int i=0;i<15;++i)for(int j=0;j<15;++j)cloud.push_back(pcl::PointXYZ(i*.2f,j*.2f,0));
  sa_localization::MapMetadata metadata;
  metadata.frame_id="map";metadata.calibration_id="default";metadata.version="runtime-test";
  metadata.gravity=Eigen::Vector3d(0,0,-9.81);
  mapper.prior_map_=std::make_shared<sa_localization::PriorMapManager>(mapper.localization_config_,metadata,cloud);
  mapper.localization_=std::make_unique<sa_localization::RelocalizationManager>(
    mapper.localization_config_,mapper.prior_map_,Eigen::Matrix3d::Identity());
  mapper.localization_status_pub_=mapper.nh.advertise<sa_livo::LocalizationStatus>("/test/status",1);
  mapper.img_en=1;mapper.img_rate_hz=10.;mapper.last_timestamp_lidar=100.;
}
void sendImage(LIVMapper& mapper,double stamp,int mode) {
  if(mode==1) {
    auto compressed=boost::make_shared<sensor_msgs::CompressedImage>();
    compressed->header.stamp.fromSec(stamp);compressed->format="png";
    cv::imencode(".png",cv::Mat(8,8,CV_8UC3,cv::Scalar(127,127,127)),compressed->data);
    mapper.img_compressed_cbk(compressed);
  } else if(mode==2) {
    char name[]="/tmp/sa-livo-image-XXXXXX";
    const int fd=mkstemp(name);REQUIRE(fd>=0);close(fd);
    {
      rosbag::Bag bag(name,rosbag::bagmode::Write);
      bag.write(mapper.img_topic,ros::Time(stamp),*imageAt(stamp));
    }
    mapper.direct_bag_path_=name;
    mapper.feedDirectBag();
    std::filesystem::remove(name);
    REQUIRE(!mapper.direct_failed_);
  } else mapper.img_cbk(imageAt(stamp));
}
void rollback() {
  for(int mode=0;mode<3;++mode) {
    auto mapper=makeTestMapper();enableLocalization(*mapper);
    sendImage(*mapper,100.,mode);REQUIRE(mapper->img_buffer.size()==1);
    const auto old_generation=mapper->localization_->attemptId();
    sendImage(*mapper,10.,mode);REQUIRE(mapper->localization_clock_reset_);
    mapper->processLocalization();
    REQUIRE(mapper->localization_->attemptId()>old_generation);
    REQUIRE(mapper->img_buffer.empty());
    mapper->last_timestamp_lidar=10.;
    sendImage(*mapper,10.1,mode);
    REQUIRE(mapper->img_buffer.size()==1);
    REQUIRE(std::abs(mapper->img_time_buffer.front()-10.1)<1e-9);
  }
}
void duplicates() {
  auto mapper=makeTestMapper();enableLocalization(*mapper);
  sendImage(*mapper,100.,0);sendImage(*mapper,100.,0);sendImage(*mapper,100.04,0);
  REQUIRE(mapper->img_buffer.size()==1);
  sendImage(*mapper,100.1,0);REQUIRE(mapper->img_buffer.size()==2);
}
void requestKeepsThrottle() {
  auto mapper=makeTestMapper();enableLocalization(*mapper);
  sendImage(*mapper,100.,0);
  std_srvs::Trigger::Request request;std_srvs::Trigger::Response response;
  REQUIRE(mapper->requestRelocalization(request,response));REQUIRE(response.success);
  sendImage(*mapper,100.04,0);REQUIRE(mapper->img_buffer.size()==1);
}
void inFlightRollback() {
  auto mapper=makeTestMapper();enableLocalization(*mapper);
  mapper->direct_bag_path_="queue-test";mapper->img_buffer_max=1;
  sendImage(*mapper,100.,0);
  std::promise<void> started;
  auto pending=std::async(std::launch::async,[&] {started.set_value();sendImage(*mapper,100.1,0);});
  started.get_future().wait();
  REQUIRE(pending.wait_for(std::chrono::milliseconds(30))==std::future_status::timeout);
  mapper->localization_clock_reset_=true;mapper->processLocalization();
  REQUIRE(pending.wait_for(std::chrono::seconds(2))==std::future_status::ready);
  pending.get();REQUIRE(mapper->img_buffer.empty());
  mapper->last_timestamp_lidar=10.;sendImage(*mapper,10.1,0);
  REQUIRE(mapper->img_buffer.size()==1);
}
sa_localization::Quality goodQuality(double stamp) {
  sa_localization::Quality q;q.stamp=stamp;q.matches=100;q.points=200;q.raw_rms=.05;
  return q;
}
void spinFor(double seconds) {
  const auto end=ros::WallTime::now()+ros::WallDuration(seconds);
  while(ros::WallTime::now()<end) {ros::spinOnce();ros::WallDuration(.005).sleep();}
}
void processedProgress() {
  auto mapper=makeTestMapper();enableLocalization(*mapper);
  mapper->localization_progress_pub_=mapper->nh.advertise<sa_livo::LocalizationProgress>("/test/progress",10,true);
  std::vector<sa_livo::LocalizationProgress> messages;
  auto subscriber=mapper->nh.subscribe<sa_livo::LocalizationProgress>("/test/progress",10,
    [&](const sa_livo::LocalizationProgress::ConstPtr& value){messages.push_back(*value);});
  const auto deadline=ros::WallTime::now()+ros::WallDuration(3);
  while(subscriber.getNumPublishers()==0 && ros::WallTime::now()<deadline)spinFor(.02);
  REQUIRE(subscriber.getNumPublishers()>0);
  mapper->publishLocalizationStatus(true);spinFor(.05);REQUIRE(messages.empty());
  auto consume=[&](double stamp) {
    sa_localization::Packet packet;packet.stamp=stamp;packet.cloud=mapper->prior_map_->cloud();
    for(double offset:{-.02,-.01,0.})packet.imu.push_back({stamp+offset,V3D(0,0,9.81),V3D(1,0,0)});
    REQUIRE(!mapper->localization_->ingest(packet));
    mapper->publishLocalizationStatus(true);spinFor(.05);
    REQUIRE(!messages.empty());REQUIRE(messages.back().header.stamp.toSec()==stamp);
    REQUIRE(!messages.back().valid);REQUIRE(mapper->localization_->quality().stamp==0.);
  };
  consume(10.);REQUIRE(messages.back().epoch==0);
  const auto count=messages.size();
  for(int i=0;i<20;++i)mapper->publishLocalizationStatus();
  spinFor(.05);REQUIRE(messages.size()==count); // no 5 kHz duplicate progress stream
  consume(11.);REQUIRE(messages.back().epoch==0);
  mapper->direct_bag_path_="consumed-imu-gap-test";
  mapper->last_timestamp_lidar=mapper->last_timestamp_imu=12.;
  PointCloudXYZI::Ptr scan(new PointCloudXYZI);
  for(float x:{1.f,2.f}) {PointType point;point.x=x;point.y=point.z=1.f;point.curvature=0;scan->push_back(point);}
  mapper->lid_raw_data_buffer.push_back(scan);mapper->lid_header_time_buffer.push_back(12.);
  for(double stamp:{11.,12.}) {
    auto imu=boost::make_shared<sensor_msgs::Imu>();imu->header.stamp.fromSec(stamp);
    imu->linear_acceleration.z=9.81;mapper->imu_buffer.push_back(imu);
  }
  REQUIRE(mapper->processLocalization());
  REQUIRE(mapper->lid_raw_data_buffer.empty()); // EOF may exit without another processing iteration
  spinFor(.05);
  REQUIRE(messages.back().header.stamp.toSec()==12.);
  REQUIRE(!messages.back().valid && mapper->localization_->quality().stamp==0.);
  consume(2.);REQUIRE(messages.back().epoch==1);
}
void outputGates(bool test_bad_payload = false) {
  auto mapper=makeTestMapper();enableLocalization(*mapper);
  ScopedTestClock clock;
  mapper->world_frame_=mapper->path.header.frame_id="map";
  mapper->geoQuat.w=1.;mapper->imu_prop_timer.stop();mapper->imu_prop_enable=true;
  mapper->localization_pose_pub_=mapper->nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/test/pose",10);
  auto odom=mapper->nh.advertise<nav_msgs::Odometry>("/test/odom",10);
  auto mavros=mapper->nh.advertise<geometry_msgs::PoseStamped>("/test/mavros",10);
  auto path=mapper->nh.advertise<nav_msgs::Path>("/test/path",10);
  mapper->pubImuPropOdom=mapper->nh.advertise<nav_msgs::Odometry>("/test/imu",10);
  std::array<int,6> count{};
  auto a=mapper->nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>("/test/pose",10,[&](const auto&){++count[0];});
  auto b=mapper->nh.subscribe<nav_msgs::Odometry>("/test/odom",10,[&](const auto&){++count[1];});
  auto c=mapper->nh.subscribe<geometry_msgs::PoseStamped>("/test/mavros",10,[&](const auto&){++count[2];});
  auto d=mapper->nh.subscribe<nav_msgs::Path>("/test/path",10,[&](const auto&){++count[3];});
  auto e=mapper->nh.subscribe<nav_msgs::Odometry>("/test/imu",10,[&](const auto&){++count[4];});
  auto f=mapper->nh.subscribe<tf2_msgs::TFMessage>("/tf",10,[&](const tf2_msgs::TFMessage::ConstPtr& msg){
    for(const auto& t:msg->transforms) if(t.header.frame_id=="map" && t.child_frame_id=="aft_mapped")++count[5];
  });
  bool valid=false;int statuses=0;
  auto s=mapper->nh.subscribe<sa_livo::LocalizationStatus>("/test/status",10,[&](const sa_livo::LocalizationStatus::ConstPtr& msg){valid=msg->valid;++statuses;});
  const auto deadline=ros::WallTime::now()+ros::WallDuration(3);
  while((a.getNumPublishers()==0 || b.getNumPublishers()==0 || c.getNumPublishers()==0 ||
         d.getNumPublishers()==0 || e.getNumPublishers()==0 || f.getNumPublishers()==0 || s.getNumPublishers()==0) &&
        ros::WallTime::now()<deadline) spinFor(.02);
  REQUIRE(a.getNumPublishers()>0 && b.getNumPublishers()>0 && c.getNumPublishers()>0 &&
          d.getNumPublishers()>0 && e.getNumPublishers()>0 && f.getNumPublishers()>0 && s.getNumPublishers()>0);
  auto publish=[&](bool expect,double delay=.02) {
    auto before=count;const int before_status=statuses;
    const double source=mapper->localization_->quality().stamp;
    ros::Time::setNow(ros::Time(source+delay));
    mapper->last_timestamp_lidar=mapper->last_timestamp_imu=source+delay;
    mapper->LidarMeasures.last_lio_update_time=source;
    mapper->new_imu=true;mapper->p_imu->imu_need_init=false;
    mapper->p_imu->IMU_mean_acc_norm=9.81;
    const auto previous_generation=mapper->estimate_generation_;
    const bool pending=mapper->localization_clock_reset_ || mapper->localization_buffer_overrun_;
    REQUIRE(mapper->commitEstimate()==!pending);
    REQUIRE(mapper->estimate_generation_==previous_generation+(pending ? 0 : 1));
    if (expect) REQUIRE(mapper->estimate_generation_ > 0);
    mapper->newest_imu.header.stamp.fromSec(source+.01);mapper->newest_imu.linear_acceleration.z=9.81;
    mapper->prop_imu_buffer.clear();mapper->prop_imu_buffer.push_back(mapper->newest_imu);
    mapper->publish_odometry(odom);mapper->publish_mavros(mavros);mapper->publish_path(path);mapper->imu_prop_callback();
    mapper->publishLocalizationStatus(true);spinFor(.15);
    for(size_t i=0;i<count.size();++i) {
      if(count[i]-before[i]!=(expect?1:0))std::cerr<<"output="<<i<<" count="<<count[i]-before[i]<<" expect="<<expect
        <<" state="<<sa_localization::stateName(mapper->localization_->state())<<" imu_prop="<<mapper->imu_prop_enable<<'\n';
      REQUIRE(count[i]-before[i]==(expect?1:0));
    }
    REQUIRE(statuses>before_status);REQUIRE(valid==mapper->localizationOutputAllowed());
  };
  mapper->localization_->committed(10.);publish(false);
  for(int i=0;i<=10;++i)mapper->localization_->updateQuality(goodQuality(10.+.1*i));
  REQUIRE(mapper->localization_->valid());publish(true);
  if (test_bad_payload) {
    const auto before = count;
    mapper->geoQuat.w = 0.;
    mapper->publish_odometry(odom); mapper->publish_mavros(mavros); mapper->publish_path(path);
    spinFor(.1);
    REQUIRE(count == before);
    mapper->geoQuat.w = 1.;
    mapper->path.poses.front().pose.position.x = std::numeric_limits<double>::infinity();
    mapper->publish_path(path);
    spinFor(.1);
    REQUIRE(count == before);
    mapper->path.poses.clear();
  }
  auto bad=goodQuality(12.);bad.solved=false;
  mapper->localization_->updateQuality(bad);REQUIRE(mapper->localization_->state()==sa_localization::State::DEGRADED);publish(false);
  bad.stamp=12.5;mapper->localization_->updateQuality(bad);REQUIRE(mapper->localization_->state()==sa_localization::State::LOST);publish(false);
  mapper->localization_->committed(13.);publish(false);
  for(int i=0;i<=10;++i)mapper->localization_->updateQuality(goodQuality(13.+.1*i));
  REQUIRE(mapper->localization_->valid());publish(true);
  publish(false,1.1); // Internally tracked, but too old to release any live pose.
  mapper->localization_clock_reset_=true;publish(false);
  mapper->localization_clock_reset_=false;mapper->localization_buffer_overrun_=true;publish(false);
}

sensor_msgs::Imu::Ptr imuSample(double stamp)
{
  auto sample=boost::make_shared<sensor_msgs::Imu>();
  sample->header.stamp.fromSec(stamp);
  sample->linear_acceleration.z=9.81;
  return sample;
}

void imuInputAdmission()
{
  auto mapper=makeTestMapper();
  mapper->imu_en=true;
  mapper->imu_prop_enable=true;
  mapper->p_imu->imu_need_init=false;
  mapper->imu_cbk(imuSample(10.));
  REQUIRE(mapper->imu_buffer.size()==1);
  REQUIRE(mapper->prop_imu_buffer.size()==1);
  const double stamp=mapper->last_timestamp_imu;
  for(double invalid : {std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::infinity(),
                        -std::numeric_limits<double>::infinity()}) {
    for(int axis=0;axis<6;++axis) {
      auto sample=imuSample(10.01);
      double* fields[]={&sample->linear_acceleration.x,&sample->linear_acceleration.y,
                        &sample->linear_acceleration.z,&sample->angular_velocity.x,
                        &sample->angular_velocity.y,&sample->angular_velocity.z};
      *fields[axis]=invalid;
      mapper->imu_cbk(sample);
      REQUIRE(mapper->last_timestamp_imu==stamp);
      REQUIRE(mapper->newest_imu.header.stamp==ros::Time(10,0));
      for(const auto& retained:mapper->imu_buffer)
        REQUIRE(std::isfinite(retained->linear_acceleration.x) && std::isfinite(retained->angular_velocity.x));
    }
  }
  auto invalid_stamp = imuSample(11.);
  invalid_stamp->header.stamp.nsec = 1000000000u;
  mapper->imu_cbk(invalid_stamp);
  REQUIRE(mapper->last_timestamp_imu == stamp);
}

LidarMeasureGroup imuEvent(double end, sensor_msgs::Imu::Ptr sample)
{
  LidarMeasureGroup event;
  event.lio_vio_flg = LIO;
  event.last_lio_update_time = 10.;
  event.pcl_proc_cur->resize(1);
  auto &point = event.pcl_proc_cur->front();
  point.x=1.; point.y=0.; point.z=0.; point.curvature=0.;
  MeasureGroup measure;
  measure.lio_time=end;
  if (sample) measure.imu.push_back(sample);
  event.measures.push_back(std::move(measure));
  return event;
}

void imuAtomicCommit()
{
  ImuProcess imu;
  StatesGroup state;
  state.gravity.z()=-9.81;
  imu.resetForRelocalization(10.,imuSample(10.),state,V3D(0.,0.,9.81));
  auto output=boost::make_shared<PointCloudXYZI>();
  output->resize(1);
  output->front().x=42.;
  auto bad = imuEvent(10.01, imuSample(10.01));
  auto sample = imuSample(10.01);
  sample->linear_acceleration.x=std::numeric_limits<double>::max();
  bad.measures.back().imu.front()=sample;
  REQUIRE(imu.Process2(bad,state,output)==ImuProcess::Result::Rejected);
  REQUIRE(bad.last_lio_update_time==10.);
  REQUIRE(state.pos_end.isZero() && state.vel_end.isZero());
  REQUIRE(output->size()==1 && output->front().x==42.);
  auto negative=imuEvent(9.98,imuSample(9.98));
  REQUIRE(imu.Process2(negative,state,output)==ImuProcess::Result::Rejected);
  auto good=imuEvent(10.01,imuSample(10.01));
  state.cov(0,0)=std::numeric_limits<double>::infinity();
  REQUIRE(imu.Process2(good,state,output)==ImuProcess::Result::Rejected);
  state.cov.setIdentity();
  good.pcl_proc_cur->front().intensity = std::numeric_limits<float>::quiet_NaN();
  REQUIRE(imu.Process2(good,state,output)==ImuProcess::Result::Rejected);
  REQUIRE(good.last_lio_update_time==10. && output->front().x==42.);
  good.pcl_proc_cur->front().intensity = 0.f;
  REQUIRE(imu.Process2(good,state,output,[]{ return false; })==ImuProcess::Result::Rejected);
  REQUIRE(good.last_lio_update_time==10. && state.pos_end.isZero() && output->front().x==42.);
  REQUIRE(imu.Process2(good,state,output)==ImuProcess::Result::Propagated);
  REQUIRE(good.last_lio_update_time==10.01 && output->size()==1);
  ImuProcess cold;
  cold.set_imu_init_frame_num(2);
  cold.set_stationary_init(true, .05, .1, .1);
  auto initialization = imuEvent(10.1, sample);
  auto later = imuSample(10.1);
  later->linear_acceleration.x = std::numeric_limits<double>::max();
  initialization.measures.back().imu.push_back(later);
  REQUIRE(cold.Process2(initialization,state,output)==ImuProcess::Result::Rejected);
  REQUIRE(cold.imu_need_init && initialization.last_lio_update_time == 10.);
}

void imuPositiveContinuity()
{
  ImuProcess imu;
  StatesGroup state;
  state.gravity.z()=-9.81;
  state.vel_end.x()=1.;
  imu.resetForRelocalization(10.,imuSample(10.),state,V3D(0.,0.,9.81));
  auto output=boost::make_shared<PointCloudXYZI>();
  auto first=imuEvent(10.005, {});
  const auto right=imuSample(10.01);
  first.measures.back().imu_after_end=right;
  REQUIRE(imu.Process2(first,state,output)==ImuProcess::Result::Propagated);
  REQUIRE(std::abs(state.pos_end.x()-.005)<1e-9);
  auto second=imuEvent(10.01,right);
  REQUIRE(imu.Process2(second,state,output)==ImuProcess::Result::Propagated);
  REQUIRE(std::abs(state.pos_end.x()-.01)<1e-9);
}

void imuBrokenSegment()
{
  ImuProcess imu;
  StatesGroup state;
  state.gravity.z()=-9.81;
  imu.resetForRelocalization(10.,imuSample(10.),state,V3D(0.,0.,9.81));
  auto output=boost::make_shared<PointCloudXYZI>();
  auto unsupported=imuEvent(10.03,imuSample(10.01));
  REQUIRE(imu.Process2(unsupported,state,output)==ImuProcess::Result::Rejected);
  REQUIRE(unsupported.last_lio_update_time==10.);

  auto mapper=makeTestMapper();
  mapper->imu_en=true;
  mapper->imu_cbk(imuSample(10.));
  auto invalid=imuSample(10.01);
  invalid->angular_velocity.x=std::numeric_limits<double>::infinity();
  mapper->imu_cbk(invalid);
  mapper->imu_cbk(imuSample(10.02));
  REQUIRE(mapper->imu_discontinuous_);
  REQUIRE(!mapper->localizationOutputAllowed());
  REQUIRE(mapper->processImu()==ImuProcess::Result::Rejected);
}

void restorePendingRecovery(bool actually_restore)
{
  auto mapper = makeTestMapper();
  enableLocalization(*mapper);
  mapper->imu_en = true;
  mapper->imu_prop_enable = true;
  mapper->extR.setIdentity();
  mapper->extT.setZero();
  mapper->localization_boundary_ = imuSample(20.);
  const auto old_revision = mapper->propagation_revision_;
  auto bad = imuSample(20.01);
  bad->angular_velocity.x = std::numeric_limits<double>::quiet_NaN();
  mapper->imu_cbk(bad);
  REQUIRE(!mapper->localizationOutputAllowed());
  REQUIRE(!mapper->localization_boundary_ && mapper->propagation_revision_ != old_revision);
  auto recovery = sa_localization::Recovery{};
  recovery.stamp = 21.;
  recovery.match.success = true;
  recovery.match.T_map_lidar = Eigen::Isometry3d::Identity();
  recovery.mean_acc = V3D(0.,0.,9.81);
  recovery.mean_gyro.setZero();
  mapper->localization_boundary_ = imuSample(21.);
  mapper->imu_cbk(imuSample(21.01));
  mapper->applyRelocalization(recovery, old_revision);
  REQUIRE(mapper->imu_discontinuous_ && mapper->latest_ekf_time == 0.);
  if (actually_restore) {
    const auto prior = mapper->prior_map_;
    mapper->applyRelocalization(recovery, mapper->propagation_revision_);
    REQUIRE(!mapper->imu_discontinuous_ && mapper->latest_ekf_time == 21.);
    REQUIRE(mapper->estimate_generation_ > 0 && mapper->prior_map_ == prior);
    REQUIRE(mapper->prop_imu_buffer.size() == 1 && mapper->new_imu);
    REQUIRE(!mapper->localizationOutputAllowed());  // RECOVERING precedes valid TRACKING.
  }
}

void predictionAndTrace(bool inspect_trace)
{
  auto mapper = makeTestMapper();
  mapper->imu_en = true;
  mapper->imu_prop_enable = true;
  mapper->imu_prop_timer.stop();
  mapper->p_imu->imu_need_init = false;
  mapper->p_imu->IMU_mean_acc_norm = 9.81;
  mapper->_state.gravity.z() = -9.81;
  mapper->LidarMeasures.last_lio_update_time = 10.;
  REQUIRE(mapper->commitEstimate() && mapper->estimate_generation_ > 0);
  mapper->pubImuPropOdom = mapper->nh.advertise<nav_msgs::Odometry>("/test/prediction",10);
  std::vector<ros::Time> received;
  auto subscriber = mapper->nh.subscribe<nav_msgs::Odometry>("/test/prediction",10,[&](const auto &message) {
    received.push_back(message->header.stamp);
  });
  const auto deadline = ros::WallTime::now()+ros::WallDuration(3.);
  while (!subscriber.getNumPublishers() && ros::WallTime::now()<deadline) spinFor(.01);
  REQUIRE(subscriber.getNumPublishers()>0);
  std::string trace;
  if (inspect_trace) {
    trace = (std::filesystem::temp_directory_path() / ("sa-livo-trace-" + std::to_string(getpid()))).string();
    mapper->pose_trace_session_ = "fixture";
    mapper->pose_trace_stream_.open(trace);
    REQUIRE(mapper->pose_trace_stream_.is_open());
  }
  mapper->imu_cbk(imuSample(10.01));
  mapper->imu_prop_callback();
  spinFor(.05);
  REQUIRE(received.size()==1 && received[0]==ros::Time(10,10000000));
  mapper->imu_cbk(imuSample(10.02));
  if (inspect_trace) {
    mapper->imu_prop_callback();
    spinFor(.05);
    REQUIRE(received.size()==2);
    mapper->flushPoseTrace(true);
    std::ifstream input(trace);
    const std::string contents((std::istreambuf_iterator<char>(input)),{});
    std::filesystem::remove(trace);
    REQUIRE(contents.find("\"publication_id\":2") != std::string::npos);
    REQUIRE(contents.find("\"source_ns\":10020000000") != std::string::npos);
    REQUIRE(contents.find("\"output\":\"prediction\"") != std::string::npos);
    REQUIRE(contents.find("\"dropped\":0") != std::string::npos);
  } else {
    auto invalid = imuSample(10.03);
    invalid->linear_acceleration.y = std::numeric_limits<double>::infinity();
    auto revoke = std::async(std::launch::async,[&] { mapper->imu_cbk(invalid); });
    revoke.get();
    mapper->imu_prop_callback();
    spinFor(.05);
    REQUIRE(received.size()==1);
    REQUIRE(std::abs(mapper->last_imu_prop_dt_-.01) < 1e-10);

    enableLocalization(*mapper);
    mapper->direct_bag_path_ = "direct-clock-fixture";
    mapper->last_timestamp_lidar = 10.;
    mapper->last_timestamp_imu = -1.;
    mapper->imu_discontinuous_ = false;
    mapper->state_update_flg = mapper->ekf_finish_once = true;
    mapper->localization_->committed(9.);
    for (int i=0;i<=10;++i) mapper->localization_->updateQuality(goodQuality(9.+.1*i));
    REQUIRE(mapper->localization_->valid());
    mapper->imu_cbk(imuSample(10.6));
    REQUIRE(!mapper->imu_discontinuous_);
    mapper->imu_prop_callback();
    spinFor(.05);
    REQUIRE(mapper->imu_discontinuous_ && received.size()==1);

    mapper->localization_config_.max_lidar_buffer = 2;
    for (double stamp : {10.7, 10.8}) {
      auto scan = boost::make_shared<PointCloudXYZI>();
      scan->resize(2);
      mapper->lid_raw_data_buffer.push_back(scan);
      mapper->lid_header_time_buffer.push_back(stamp);
    }
    REQUIRE(mapper->processLocalization());
    REQUIRE(mapper->lid_header_time_buffer.size() == 1);
    REQUIRE(mapper->lid_header_time_buffer.front() == 10.8);
    REQUIRE(mapper->localization_->state() == sa_localization::State::WAIT_SENSOR);
  }
}
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"localization_runtime_test",ros::init_options::AnonymousName);
  const std::vector<test_support::Case> regressions{
    {"ImuInputAdmission",imuInputAdmission}, {"ImuAtomicCommit",imuAtomicCommit},
    {"ImuPositiveContinuity",imuPositiveContinuity}, {"ImuBrokenSegment",imuBrokenSegment},
    {"ProtectedOutputs",[] { outputGates(true); }},
    {"InvalidateGeneration",[] { restorePendingRecovery(false); }},
    {"RecoverFreshGeneration",[] { restorePendingRecovery(true); }},
    {"PublishInvalidationRace",[] { predictionAndTrace(false); }},
    {"ProducerEvidence",[] { predictionAndTrace(true); }}
  };
  if(argc==3 && std::string(argv[1])=="--case")
    for (const auto &test : regressions)
      if (test.first==argv[2]) return test_support::run(argc,argv,{test});
  return test_support::run(argc,argv,{
    {"ClockRollbackAllImageInputs",rollback},
    {"DuplicateAndSameSlotDropped",duplicates},
    {"RelocalizeKeepsImageThrottle",requestKeepsThrottle},
    {"InFlightImageDiscardedOnReset",inFlightRollback},
    {"RecoveryBlocksPose",[] { outputGates(); }},
    {"CriticalQualityBlocksEveryPoseOutput",[] { outputGates(); }},
    {"ProcessedProgressPublished",processedProgress}
  });
}
