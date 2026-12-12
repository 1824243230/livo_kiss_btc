// SPDX-License-Identifier: GPL-2.0-only
#include "offline_mapping.h"
#include "offline_clock.h"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <openssl/evp.h>
#include <yaml-cpp/yaml.h>
#include <array>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace sa_offline {
namespace {
void require(bool ok,const std::string& what) {
  if(!ok) throw std::runtime_error("input: "+what);
}
Eigen::Isometry3d transform(const YAML::Node& r,const YAML::Node& t) {
  auto R=r.as<std::vector<double>>(), T=t.as<std::vector<double>>();
  require(R.size()==9 && T.size()==3,"extrinsic dimensions");
  Eigen::Isometry3d h=Eigen::Isometry3d::Identity();
  h.linear()=Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(R.data());
  h.translation()=Eigen::Map<Vec3>(T.data());
  require(h.matrix().allFinite() && h.linear().isUnitary(1.e-5) && h.linear().determinant()>0,"extrinsics");
  return h;
}
Time readRig(Recording& r) {
  const auto s=YAML::LoadFile(r.input.paths.at("sensor"));
  const auto c=YAML::LoadFile(r.input.paths.at("camera"))["camera"];
  const auto x=s["extrin_calib"];
  Rig& a=r.rig;
  a.imu_lidar=transform(x["extrinsic_R"],x["extrinsic_T"]);
  a.camera_imu=transform(x["Rcl"],x["Pcl"])*a.imu_lidar.inverse();
  a.width=c["width"].as<int>(); a.height=c["height"].as<int>();
  a.fx=c["fx"].as<double>(); a.fy=c["fy"].as<double>();
  a.cx=c["cx"].as<double>(); a.cy=c["cy"].as<double>();
  require(c["model"].as<std::string>()=="Pinhole" && c["scale"].as<double>(1)==1 &&
          a.fx>0 && a.fy>0 && std::isfinite(a.fx+a.fy+a.cx+a.cy),"rectified camera required");
  for(int i=0;i<4;i++) require(c["d"+std::to_string(i)].as<double>(0)==0,"distortion");
  a.blind=s["preprocess"]["blind"].as<double>();
  a.max_range=s["preprocess"]["max_range"].as<double>();
  a.gravity.z()=-s["imu"]["gravity_norm"].as<double>();
  require(a.blind>=0 && a.max_range>a.blind && a.gravity.z()<-9 && a.gravity.z()>-10,"scale or gravity");
  a.imu_topic=s["common"]["imu_topic"].as<std::string>();
  a.laser_topic=s["common"]["lid_topic"].as<std::string>();
  a.camera_topic=s["common"]["img_topic"].as<std::string>();
  const auto mask=cv::imread(r.input.paths.at("mask"),cv::IMREAD_GRAYSCALE);
  require(!mask.empty() && mask.rows==a.height && mask.cols==a.width,"mask size");
  r.mask.assign(mask.datastart,mask.dataend);
  const auto time=s["time_offset"];
  if(r.profile.enabled()) {
    const auto imu=s["imu"];
    require(imu["imu_en"].as<bool>() && imu["stationary_init"].as<bool>() &&
            time["imu_time_offset"].as<double>(0)==0 &&
            time["lidar_time_offset"].as<double>(0)==0,"unsupported IMU mode or clock correction");
    r.origin.minimum=imu["imu_int_frame"].as<size_t>();
    r.origin.duration=imu["stationary_duration"].as<double>();
    r.origin.max_gyro=imu["stationary_gyro_max"].as<double>();
    r.origin.max_std=imu["stationary_acc_std"].as<double>();
  }
  return std::llround(time["img_time_offset"].as<double>()*1.e9)+
         std::llround(time["exposure_time_init"].as<double>()*1.e9);
}

void readFrames(Recording& r,Time correction) {
  std::ifstream events(r.input.paths.at("observations")),trajectory(r.input.paths.at("trajectory"));
  std::string row,pose;
  std::getline(events,row);
  require(row.rfind("stamp_ns,header_ns,correction_ns,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz,vx,vy,vz,solved,admitted,reason,rank",0)==0,
          "unknown observations schema");
  require(row.substr(row.rfind(',')+1)=="calibration_id","unbound event calibration");
  if(r.profile.enabled())
    require(row.find(",rank,init_start_ns,init_end_ns,")!=std::string::npos,"initialization schema");
  while(std::getline(events,row)) {
    require(row.substr(row.rfind(',')+1)==r.input.calibration,"calibration mismatch");
    std::istringstream csv(row);
    std::array<std::string,19> f;
    for(auto& v:f) require(bool(std::getline(csv,v,',')),"short event");
    State a;
    a.stamp=std::stoll(f[0]); a.header=std::stoll(f[1]);
    require(a.header>0 && a.header<r.input.stop && a.stamp>0 && a.stamp<r.input.stop &&
            std::stoll(f[2])==correction && a.stamp-a.header==correction &&
            (r.frames.empty() || r.frames.back().stamp<a.stamp),"event clock "+f[0]);
    auto vec=[&](int j) {return Vec3(std::stod(f[j]),std::stod(f[j+1]),std::stod(f[j+2]));};
    a.bg=vec(3); a.ba=vec(6); a.v=vec(12);
    if(r.profile.enabled()) {
      std::string first,last;
      require(bool(std::getline(csv,first,',') && std::getline(csv,last,',')),"missing IMU origin");
      if(r.frames.empty()) {
        r.origin.first=std::stoll(first);
        r.origin.last=std::stoll(last);
        require((vec(9)-r.rig.gravity).norm()<1.e-6,"bootstrap gravity mismatch");
      }
      require(r.origin.first==std::stoll(first) && r.origin.last==std::stoll(last),"IMU origin changed");
    }
    a.solved=std::stoi(f[15]); a.admitted=std::stoi(f[16]); a.reason=f[17]; a.rank=std::stoi(f[18]);
    require(bool(std::getline(trajectory,pose)),"missing TUM row");
    std::istringstream in(pose);
    require(bool(in>>a.tum>>a.p.x()>>a.p.y()>>a.p.z()>>a.q.x()>>a.q.y()>>a.q.z()>>a.q.w()) &&
            std::abs(std::stold(a.tum)*1.e9L-a.stamp)<500 && (in>>std::ws).eof(),"pose clock "+f[0]);
    require(a.bg.allFinite() && a.ba.allFinite() && vec(9).allFinite() && a.v.allFinite() &&
            a.p.allFinite() && std::abs(a.q.norm()-1)<1.e-5,"non-finite state");
    a.q.normalize();
    r.frames.push_back(a);
  }
  require(trajectory.eof() || (trajectory>>std::ws).eof(),"extra TUM rows");
  require(events.eof() && r.frames.size()>=2,"incomplete events");
}

Scan decode(const sensor_msgs::PointCloud2& m,Time stop) {
  using Field=sensor_msgs::PointField;
  Scan scan{static_cast<Time>(m.header.stamp.toNSec()),{}};
  const size_t count=size_t(m.width)*m.height;
  require(!m.is_bigendian && m.height==1 && count>0 && m.point_step>=20 &&
          m.data.size()==count*m.point_step,"raw PointCloud2 format");
  std::array<size_t,5> offsets;
  int n=0;
  for(const std::string key:{"x","y","z","intensity","time"}) {
    const auto it=std::find_if(m.fields.begin(),m.fields.end(),[&](const Field& f){return f.name==key;});
    require(it!=m.fields.end() && it->datatype==Field::FLOAT32 && it->count==1 &&
            it->offset<=m.point_step-4,"expected FLOAT32 "+key);
    offsets[n++]=it->offset;
  }
  scan.points.reserve(count);
  const auto channel=std::find_if(m.fields.begin(),m.fields.end(),[](const Field& f){return f.name=="ring";});
  const bool has_ring=channel!=m.fields.end() && channel->datatype==Field::UINT16 &&
                      channel->count==1 && channel->offset<=m.point_step-2;
  for(size_t i=0;i<count;++i) {
    float f[5];
    for(int j=0;j<5;++j) std::memcpy(&f[j],m.data.data()+i*m.point_step+offsets[j],sizeof(float));
    require(f[4]>=0 && f[4]<1,"relative point time in seconds");
    const int32_t offset=std::llround(double(f[4])*1.e9);
    if(scan.stamp+offset>=stop)
      throw std::runtime_error("point crosses split: "+std::to_string(scan.stamp)+" index "+std::to_string(i));
    uint16_t ring=UINT16_MAX;
    if(has_ring) std::memcpy(&ring,m.data.data()+i*m.point_step+channel->offset,sizeof(ring));
    scan.points.push_back({{f[0],f[1],f[2]},f[3],offset,ring});
  }
  return scan;
}
template<class V> Vec3 xyz(const V& v) {return Vec3(v.x,v.y,v.z);}
template<class Msg> typename Msg::ConstPtr checked(const rosbag::MessageInstance& item,Time stop) {
  auto m=item.instantiate<Msg>();
  require(m && item.getTime()==m->header.stamp && !m->header.stamp.isZero() && Time(m->header.stamp.toNSec())<stop,"message type or stamp");
  return m;
}
} // namespace

std::string sha256(const Path& path) {
  std::ifstream in(path,std::ios::binary);
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  require(ctx && EVP_DigestInit_ex(ctx.get(),EVP_sha256(),nullptr)==1,"SHA-256 init");
  std::vector<char> buf(1<<20);
  while(in) {
    in.read(buf.data(),buf.size());
    require(EVP_DigestUpdate(ctx.get(),buf.data(),in.gcount())==1,"SHA-256 update");
  }
  unsigned char hash[32]; unsigned int len;
  require(in.eof() && EVP_DigestFinal_ex(ctx.get(),hash,&len)==1 && len==32,"SHA-256 "+path.string());
  std::ostringstream out;
  for(auto c:hash) out<<std::setfill('0')<<std::setw(2)<<std::hex<<int(c);
  return out.str();
}

std::string sha256Bytes(const std::string& bytes) {
  unsigned char hash[32]; unsigned int len=0;
  require(EVP_Digest(bytes.data(),bytes.size(),hash,&len,EVP_sha256(),nullptr)==1 && len==32,"SHA-256");
  std::ostringstream out;
  for(auto c:hash) out<<std::setfill('0')<<std::setw(2)<<std::hex<<int(c);
  return out.str();
}

Manifest manifest(const Path& file) {
  auto doc=YAML::LoadFile(file);
  Manifest m;
  m.stop=doc["stop_ns"].as<Time>();
  m.calibration=doc["calibration_id"].as<std::string>();
  require(m.stop>0 && !m.calibration.empty() && doc.IsMap() && doc.size()==9,"manifest fields");
  for(const std::string name:{"bag","sensor","camera","mask","trajectory","observations"}) {
    auto& path=m.paths[name];
    path=std::filesystem::canonical(file.parent_path()/doc[name].as<std::string>());
    require(std::filesystem::is_regular_file(path),"not a file: "+name);
    m.hashes[name]=doc["sha256"][name].as<std::string>();
    require(m.hashes[name]==sha256(path),"digest mismatch: "+name);
  }
  return m;
}

Profile profile(const Path& file) {
  const auto doc=YAML::LoadFile(file);
  require(doc.IsMap() && doc.size()==1 && doc["variant"].IsScalar(),"profile fields");
  const std::string variant=doc["variant"].as<std::string>();
  const std::set<std::string> allowed={"C1","C1f","C2","C3v","C3n","C4","C5"};
  require(allowed.count(variant),"unknown profile");
  return {variant,sha256(file)};
}

void calibrateImu(Recording& r) {
  auto& origin=r.origin;
  require(!origin.count && r.frames.size()>=2 && r.imu.size()>=2,"missing or already calibrated IMU");
  require(origin.first>0 && origin.last>origin.first && origin.minimum>=2 &&
          origin.duration>0 && origin.max_gyro>0 && origin.max_std>0 &&
          (origin.last-origin.first)*1.e-9>=origin.duration,"invalid initialization window");
  const auto& frame=r.frames.front();
  auto before=[](const Imu& u,Time t){return u.stamp<t;};
  const auto begin=std::lower_bound(r.imu.begin(),r.imu.end(),origin.first,before);
  const auto end=std::lower_bound(r.imu.begin(),r.imu.end(),origin.last,before);
  require(begin!=r.imu.end() && end!=r.imu.end() && begin->stamp==origin.first &&
          end->stamp==origin.last && size_t(end-begin+1)>=origin.minimum,
          "missing IMU initialization samples at "+std::to_string(origin.first));
  require(std::next(end)!=r.imu.end() && std::next(end)->stamp<=frame.stamp,
          "initialization prior overlaps interpolation bracket");
  std::vector<Time> steps;
  Vec3 acc=Vec3::Zero(),gyro=Vec3::Zero();
  for(auto it=begin;it<=end;++it) {
    if(it!=begin) steps.push_back(it->stamp-std::prev(it)->stamp);
    require(it->gyro.norm()<=origin.max_gyro,"moving initialization sample "+std::to_string(it->stamp));
    acc+=it->acc; gyro+=it->gyro;
  }
  std::sort(steps.begin(),steps.end());
  const auto period=steps[steps.size()/2];
  require(steps.front()>0 && steps.back()<=std::min(maxImuGap,period+period/2) &&
          end->stamp-std::next(begin)->stamp<origin.duration*1.e9,"incomplete or stale initialization");
  const auto count=steps.size()+1;
  acc/=count; gyro/=count;
  double variance=0;
  for(auto it=begin;it<=end;++it) variance+=(it->acc-acc).squaredNorm();
  require(std::sqrt(variance/count)<=origin.max_std && std::abs(acc.norm()-r.rig.gravity.norm())<=.5 &&
          acc.norm()>0 && (gyro-frame.bg).norm()<1.e-10,"initialization statistics or gyro units");
  preintegrate(r.imu,origin.last,r.frames.back().stamp,frame.bg,frame.ba);
  origin.period=period; origin.count=count; origin.acc=acc; origin.gyro=gyro;
  origin.scale=r.rig.gravity.norm()/acc.norm();
  for(auto& u:r.imu) u.acc*=origin.scale;
}

Recording readRecording(const Manifest& input) {return readRecording(input,{});}
Recording readRecording(const Manifest& input,const Profile& settings) {
  Recording r;
  r.input=input;
  r.profile=settings;
  readFrames(r,readRig(r));
  r.gray.resize(r.frames.size());
  auto& a=r.rig;
  rosbag::Bag bag(input.paths.at("bag").string(),rosbag::bagmode::Read);
  size_t frame=0;
  Time lastImage=0;
  sensor_msgs::ImageConstPtr previousImage;
  sensor_msgs::PointCloud2ConstPtr previousScan;
  for(const auto& item:rosbag::View(bag)) {
    const auto topic=item.getTopic();
    if(topic==a.imu_topic) {
      auto m=checked<sensor_msgs::Imu>(item,input.stop);
      const Time stamp=m->header.stamp.toNSec();
      if(!r.imu.empty() && r.imu.back().stamp==stamp) r.duplicates.push_back({Source::Inertial,stamp,0});
      r.imu.push_back({stamp,xyz(m->angular_velocity),xyz(m->linear_acceleration)});
    } else if(topic==a.camera_topic) {
      auto m=checked<sensor_msgs::Image>(item,input.stop);
      const Time stamp=m->header.stamp.toNSec();
      require(stamp>=lastImage,"image time rollback");
      if(stamp==lastImage) {
        require(previousImage->data==m->data && previousImage->width==m->width &&
                previousImage->height==m->height && previousImage->encoding==m->encoding &&
                previousImage->step==m->step,"conflicting duplicate image");
        r.duplicates.push_back({Source::Image,stamp,0});
        continue;
      }
      previousImage=m;
      lastImage=stamp;
      if(!consumeImage(r.frames,frame,stamp)) continue;
      require(stamp==r.frames[frame].header && m->width==a.width && m->height==a.height &&
              m->encoding=="bgr8" && m->step>=3*m->width && m->data.size()==size_t(m->step)*m->height,
              "image time or calibration");
      auto& gray=r.gray[frame++];
      gray.resize(a.width*a.height);
      cv::Mat src(a.height,a.width,CV_8UC3,const_cast<uint8_t*>(m->data.data()),m->step);
      cv::Mat dest(a.height,a.width,CV_8UC1,gray.data());
      cv::cvtColor(src,dest,cv::COLOR_BGR2GRAY);
    } else if(topic==a.laser_topic) {
      auto m=checked<sensor_msgs::PointCloud2>(item,input.stop);
      auto scan=decode(*m,input.stop);
      if(!r.scans.empty()) {
        require(scan.stamp>=r.scans.back().stamp,"scan time rollback");
        if(scan.stamp==r.scans.back().stamp) {
          require(previousScan->data==m->data && previousScan->fields==m->fields &&
                  previousScan->width==m->width && previousScan->point_step==m->point_step,
                  "conflicting duplicate scan");
          r.duplicates.push_back({Source::Laser,scan.stamp,0});
          continue;
        }
      }
      previousScan=m;
      r.points+=scan.points.size();
      r.scans.push_back(std::move(scan));
    } else throw std::runtime_error("undeclared topic "+topic);
  }
  deduplicate(r.imu);
  require(frame==r.frames.size() && r.imu.size()>=2 && r.points>0,"missing stream or image");
  const auto bounds=r.bounds();
  require(bounds.first<bounds.last,"no common interval");
  if(settings.enabled()) calibrateImu(r);
  preintegrate(r.imu,bounds.first,bounds.last,Vec3::Zero(),Vec3::Zero());
  for(const auto& scan:r.scans) for(const auto& p:scan.points)
    if(!bounds.usable(scan.stamp+p.offset) || scan.stamp+p.offset>=r.frames.back().stamp) ++r.unsupported;
  return r;
}
} // namespace sa_offline
