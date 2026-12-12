// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace sa_offline {
using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Time = int64_t;
using Path = std::filesystem::path;
constexpr Time maxImuGap = 30000000;
struct Source {
  enum Mode { Inertial, Laser, Image } kind;
  Time stamp;
  int64_t index;
  auto key() const { return std::tie(kind,stamp,index); }
  bool operator<(const Source& b) const { return key()<b.key(); }
  bool operator==(const Source& b) const { return key()==b.key(); }
};
class Support {
 public:
  bool insert(const std::vector<Source>& sources);
  struct Observation {size_t state; const std::vector<Source>* sources;};
  std::vector<size_t> independent(const std::vector<Observation>& obs,size_t minimum);
  size_t size() const {return used_.size();}
  size_t rejected() const {return rejected_.size();}
  const std::vector<Source>& conflicts() const { return rejected_; }
 private:
  std::set<Source> used_;
  std::vector<Source> rejected_;
};

struct Imu {
  Time stamp;
  Vec3 gyro,acc;
};
struct Delta {
  double dt=0;
  Quat dq=Quat::Identity();
  Vec3 dv=Vec3::Zero(), dp=Vec3::Zero();
  // Error order is right rotation, velocity, position, gyro bias, accel bias.
  Eigen::MatrixXd covariance;
};
struct ImuOrigin {
  Time first=0,last=0,period=0;
  size_t count=0,minimum=30;
  double duration=1.,max_gyro=.05,max_std=.1,scale=1.;
  Vec3 gyro=Vec3::Zero(),acc=Vec3::Zero();
};
struct Profile {
  std::string variant,digest;
  bool enabled() const {return !variant.empty();}
  bool frozen() const {return variant=="C1f" || variant=="C2" || variant=="C3v" || variant=="C3n";}
  bool guarded() const {return variant=="C4" || variant=="C5";}
};
Profile profile(const Path& file);
struct Bounds {
  Time first,last,stop;
  bool usable(Time t) const;
};
void deduplicate(std::vector<Imu>& imu);
Delta preintegrate(const std::vector<Imu>& imu,Time begin,Time end,const Vec3& bg,const Vec3& ba,
                   bool covariance=false,bool shared_bias=false);
struct State {
  Time stamp=0, header=0;
  std::string tum;
  Quat q=Quat::Identity();
  Vec3 p=Vec3::Zero(), v=Vec3::Zero(), bg=Vec3::Zero(), ba=Vec3::Zero();
  bool admitted=true, solved=true;
  std::string reason;
  int rank=6;
};
struct Rig {
  Eigen::Isometry3d imu_lidar=Eigen::Isometry3d::Identity();
  Eigen::Isometry3d camera_imu=Eigen::Isometry3d::Identity();
  Vec3 gravity{0,0,-9.81};
  double fx=0,fy=0,cx=0,cy=0,blind=0,max_range=0;
  int width=0,height=0;
  std::string camera_topic,laser_topic,imu_topic;
};
struct Manifest {
  std::map<std::string,Path> paths;
  std::map<std::string,std::string> hashes;
  std::string calibration;
  Time stop;
};
struct RawPoint {
  Eigen::Vector3f xyz;
  float intensity;
  int32_t offset;
  uint16_t ring=0;
};
struct Scan {
  Time stamp;
  std::vector<RawPoint> points;
};
struct Recording {
  Rig rig;
  Manifest input;
  std::vector<State> frames;
  std::vector<Imu> imu;
  std::vector<Scan> scans;
  std::vector<std::vector<uint8_t>> gray;
  std::vector<uint8_t> mask;
  std::vector<Source> duplicates;
  size_t points=0, unsupported=0;
  Profile profile;
  ImuOrigin origin;
  Bounds bounds() const {
    return {std::max(imu.front().stamp,frames.front().stamp),
            std::min(imu.back().stamp,frames.back().stamp),input.stop};
  }
};
std::string sha256(const Path& path);
std::string sha256Bytes(const std::string& bytes);
Manifest manifest(const Path& file);
Recording readRecording(const Manifest& input);
Recording readRecording(const Manifest& input,const Profile& profile);
void calibrateImu(Recording& r);
} // namespace sa_offline

namespace sa_offline {
struct PlaneObservation {
  size_t index;
  Vec3 center, normal;
  std::vector<Source> support;
  double radius=0;
  // Largest tangent-axis normal variance (rad²) and finite patch extent (m).
  double normal_variance=0,extent=0;
};
struct Plane {
  Vec3 origin, normal;
  std::vector<PlaneObservation> measurements;
  // Local chart: signed displacement at origin and two tangent components.
  Vec3 correction=Vec3::Zero();
};
struct View {
  size_t index;
  double u,v;
  Source support;
};
struct Track {
  Vec3 world;
  std::vector<View> measurements;
};
struct Bundle {
  std::vector<State> states;
  std::vector<Plane> planes;
  std::vector<Track> tracks;
};
struct Weak {
  Time stamp;
  Vec3 axis;
  double ratio;
};
// Coordinates are left SO(3) tangent (rad), p, v, bg, ba. Each component
// is divided by one physical step before comparing information spectra.
inline constexpr double physicalStep[]={.02,.20,.20,.001,.03};
inline constexpr double nullThreshold=1.e-8, weakThreshold=1., weakLimit=.5;
struct JointWindow {
  size_t first=0,last=0;
  Eigen::VectorXd measured,with_prior,proposed,accepted;
  Eigen::MatrixXd modes;
  Eigen::Vector4d trace=Eigen::Vector4d::Zero();
  size_t nullity=0;
};
struct Report {
  size_t loops=0,inertial=0,plane=0,vision=0,conflicts=0;
  size_t normal=0;
  size_t normal_groups=0,normal_correlated=0,normal_max_group=0;
  double normal_effective=0;
  std::string initial_bias_sha256,association_sha256,plane_sha256,vision_sha256;
  std::vector<JointWindow> windows;
  std::map<Time,std::vector<bool>> laser_support;
  double step=1.;
  size_t geometry_rejected=0;
  size_t cross_accepted=0,cross_rejected=0;
  double max_span_s=0.;
  bool converged=false;
  size_t stationary=0;
  double stationary_tilt_sigma=0.; // Transverse acceleration (m/s²), zero when gated out.
  Vec3 initial=Vec3::Zero(),cost=Vec3::Zero();
  std::vector<Weak> weak;
  std::set<Time> trusted;
  std::vector<Source> duplicates;
  std::string termination;
};
void initializeBiases(std::vector<State>& states,const Recording& r);
void connectSurfaces(Bundle& model,Report& report);
bool compatible(const Plane& a,const Vec3& center,const Vec3& normal);
Report solve(Bundle& model,const std::vector<Imu>& imu,const Rig& rig,int maxIterations=45);
Report solve(Bundle& model,const Recording& recording,int maxIterations=45);
} // namespace sa_offline

namespace sa_offline {
struct Pose {
  Time stamp;
  Quat q;
  Vec3 p,v;
};
class Curve {
 public:
  Curve(const std::vector<State>& states,const std::vector<Imu>& imu,const Vec3& gravity);
  Pose at(Time stamp) const;
 private:
  std::vector<Pose> knots_;
};
struct Solution {
  std::vector<State> states;
  std::vector<Report> iterations;
  std::vector<Track> tracks;
};
Solution optimize(const Recording& r);
} // namespace sa_offline
