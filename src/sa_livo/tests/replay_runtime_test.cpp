#include "mapper_fixture.h"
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
int main(int argc,char** argv) {
  ros::init(argc,argv,"replay_runtime_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{{"CompressedCamShift",compressedCamShift},{"PinnedImageAcrossCallbacks",pinImage},{"PendingVioAtEof",pendingAtEof},
    {"ReserveOnlyConsumedScans",futureReserve},{"CameraGapUsesBoundedLioEvents",cameraGap},
    {"CarrySurvivesLivoLioTransitions",carryAcrossGap},{"MappingQueueHasFiniteLimit",queueLimit},
    {"ImuQueueHasFiniteLimit",imuLimit},{"SparseVoxelExtentPreservesResolution",sparseVoxelExtent},
    {"FeatureOverlayKeepsColorImageRaw",featureOverlay}});
}
