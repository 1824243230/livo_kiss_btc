// SPDX-License-Identifier: GPL-2.0-only
#include "offline_export.h"
#include "offline_clock.h"
#include "localization.h"
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>
#include <Eigen/Eigenvalues>
#include <fcntl.h>
#include <sys/stat.h>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <unordered_map>

namespace sa_offline {
namespace {
namespace fs=std::filesystem;
constexpr double voxel=.18;
struct Cell {
  int64_t x,y,z;
  explicit Cell(const Vec3& p):x(std::floor(p.x()/voxel)),y(std::floor(p.y()/voxel)),z(std::floor(p.z()/voxel)) {}
  bool operator==(const Cell& b) const {return x==b.x && y==b.y && z==b.z;}
};
struct Hash {
  size_t operator()(const Cell& a) const {
    return (a.x*73856093ULL)^(a.y*19349663ULL)^(a.z*83492791ULL);
  }
};
struct Accum {
  Vec3 sum=Vec3::Zero();
  double intensity=0;
  size_t n=0;
  Time first=0,last=0;
  void add(const Vec3& p,double value,Time stamp) {
    if(!n) first=stamp;
    last=stamp;
    ++n; sum+=p; intensity+=value;
  }
};
using Grid=std::unordered_map<Cell,Accum,Hash>;
void check(bool ok,const std::string& message) {
  if(!ok) throw std::runtime_error("export: "+message);
}
std::ofstream write(const Path& file) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(file);
  out<<std::setprecision(17);
  return out;
}
void xyz(std::ostream& out,const Vec3& x) {out<<','<<x.x()<<','<<x.y()<<','<<x.z();}
void numbers(std::ostream& out,const Count& c) {
  out<<','<<c.early<<','<<c.late<<','<<c.invalid<<','<<c.restricted<<','<<c.kept<<','<<c.rechecked;
}
constexpr const char* columns=",early,late,invalid,restricted,kept,rechecked";
std::vector<double> values(const Vec3& x) {return {x[0],x[1],x[2]};}

const std::vector<std::string> assets={"raw_trajectory.tum","optimized_trajectory.tum","optimized_map.pcd",
   "optimized_map.pcd.yaml","keyframes.csv","tracks.csv","coverage.csv","scan_coverage.csv",
   "uncertainty.csv","duplicates.csv"};

constexpr double minCoverage=.05,maxHoldoutRmse=.5;
constexpr auto schema="offline-degenerate-v1";
const std::vector<std::string> extraAssets={"holdout.csv","observability.csv"};

void summary(const Path& dir,const YAML::Node& doc) {
  auto out=write(dir/"offline_summary.yaml");
  out<<doc<<"\n"; out.close();
  if(doc["schema"]) {
    auto digest=write(dir/"offline_summary.sha256");
    digest<<sha256(dir/"offline_summary.yaml")<<'\n';
    digest.close();
  }
}

// Only non-held echoes from *other* scans may define this finite patch.
// No correspondence is drawn from the final dense map.
struct Sample {Time stamp; size_t index; Vec3 world;};
using Patch=std::tuple<int,int,int>;
Patch patch(const Vec3& xyz) {
  return {int(std::floor(xyz.x())),int(std::floor(xyz.y())),int(std::floor(xyz.z()))};
}
bool compare(const Sample& query,const std::vector<Sample>& samples,Time& ref,double& distance) {
  size_t count=0;
  Vec3 sum=Vec3::Zero();
  Eigen::Matrix3d outer=Eigen::Matrix3d::Zero();
  for(const auto& s:samples) {
    if(s.stamp==query.stamp) continue;
    if(!count) ref=s.stamp;
    const Vec3 d=s.world-query.world;
    sum+=d; outer.noalias()+=d*d.transpose(); ++count;
  }
  if(count<5) return false;
  const Vec3 center=sum/count;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(outer/count-center*center.transpose());
  const auto& lambda=eig.eigenvalues();
  if(eig.info()!=Eigen::Success || lambda[1]<.0004 || lambda[0]>std::min(.01,.25*lambda[1])) return false;
  distance=std::abs(eig.eigenvectors().col(0).dot(center));
  return std::isfinite(distance);
}

bool holdout(const Path& dir,const Recording& r,const Solution& s,YAML::Node& doc) {
  check(s.states.size()>=2 && s.states.front().stamp==r.frames.front().stamp &&
        s.states.back().stamp==r.frames.back().stamp,"incomplete corrected time coverage");
  const Curve curve(s.states,r.imu,r.rig.gravity);
  std::vector<Sample> held;
  std::map<Patch,std::vector<Sample>> training;
  std::string identities;
  size_t overlap=0;
  std::set<Time> headers;
  for(const auto& scan:r.scans) {
    check(headers.insert(scan.stamp).second,"duplicate holdout scan");
    for(size_t i=0;i<scan.points.size();i++) {
      const auto& p=scan.points[i];
      const Time t=scan.stamp+p.offset;
      if(t<r.frames.front().stamp || t>=r.frames.back().stamp || p.offset<0 || p.offset>=1000000000 ||
         p.ring>=16 || !p.xyz.allFinite() || !std::isfinite(p.intensity)) continue;
      const double d=p.xyz.cast<double>().norm();
      if(d<20. || d>=150.) continue;
      const auto pose=curve.at(t);
      const Sample sample{scan.stamp,i,pose.p+pose.q*(r.rig.imu_lidar*p.xyz.cast<double>())};
      check(sample.world.allFinite(),"invalid holdout projection");
      if(i%3 && d>=31.) {
        held.push_back(sample);
        for(uint64_t v:{uint64_t(scan.stamp),uint64_t(i)})
          for(int k=0;k<8;k++) identities.push_back(char(v>>(8*k)));
        // C0's laser gate is strictly below 30 m. For all new graphs
        // inspect the actual factor membership from every outer round.
        bool used=p.xyz.squaredNorm()<900.;
        for(auto& round:s.iterations) {
          auto it=round.laser_support.find(scan.stamp);
          if(it!=round.laser_support.end() && i<it->second.size() && it->second[i]) used=true;
        }
        overlap+=used;
      } else {
        const auto owner=pointOwner(r.frames,t);
        if(owner!=r.frames.end() && owner->admitted) training[patch(sample.world)].push_back(sample);
      }
    }
  }
  auto out=write(dir/"holdout.csv");
  out<<"scan_header_ns,index,reference_scan_ns,residual_m\n";
  double squared=0;
  std::vector<double> distances;
  for(const auto& query:held) {
    out<<query.stamp<<','<<query.index<<',';
    Time ref=0;
    double d;
    auto it=training.find(patch(query.world));
    if(it!=training.end() && compare(query,it->second,ref,d)) {
      check(ref!=query.stamp,"holdout self match");
      out<<ref<<','<<d;
      distances.push_back(d);
      squared+=d*d;
    } else out<<',';
    out<<'\n';
  }
  out.close();
  std::sort(distances.begin(),distances.end());
  const auto digest=sha256Bytes(identities);
  const auto count=distances.size();
  const double rmse=count?std::sqrt(squared/count):INFINITY;
  YAML::Node stats;
  stats["sha256"]=digest; stats["points"]=held.size(); stats["covered"]=count;
  stats["unsupported"]=held.size()-count; stats["training_overlap"]=overlap;
  stats["min_coverage"]=minCoverage; stats["max_rmse_m"]=maxHoldoutRmse;
  if(count) {stats["rmse_m"]=rmse; stats["p95_m"]=distances[size_t(.95*(count-1))];}
  else {stats["rmse_m"]=YAML::Null; stats["p95_m"]=YAML::Null;}
  const bool identified=r.input.calibration!="hawkins_vlp16_mei" ||
      (held.size()==43494 && digest=="b090c1b183ee5cf235434b7397895dd2661da692f82c37fc3cc4c7645639274c");
  const bool passed=identified && !overlap && count && count>=minCoverage*held.size() && rmse<=maxHoldoutRmse;
  stats["passed"]=passed; stats["identity_valid"]=identified;
  doc["holdout"]=stats; doc["sha256"]["holdout.csv"]=sha256(dir/"holdout.csv");
  return passed;
}

void checkHoldout(const Path& dir,const Path& destination,const Recording& r,const Solution& s,YAML::Node& doc) {
  doc["complete"]=false; doc["schema"]=schema;
  doc["variant"]=r.profile.enabled()?r.profile.variant:"C0";
  doc["input_sha256"]=r.input.hashes; doc["stop_ns"]=r.input.stop;
  if(holdout(dir,r,s,doc)) return;
  doc["error"]="holdout coverage, provenance or residual";
  summary(dir,doc);
  const auto name=dir.filename().string();
  const auto failure=destination.string()+".failure."+name.substr(name.size()-6);
  if(renameat2(AT_FDCWD,dir.c_str(),AT_FDCWD,failure.c_str(),RENAME_NOREPLACE)!=0)
    throw std::runtime_error("failed holdout diagnostics "+std::string(std::strerror(errno)));
  throw std::runtime_error("holdout rejected, see "+failure);
}

void diagnostics(const Path& dir,const Recording& r,const Solution& s,const Coverage& coverage,YAML::Node& doc) {
  auto keys=write(dir/"keyframes.csv"),track=write(dir/"tracks.csv"),frames=write(dir/"coverage.csv");
  auto scans=write(dir/"scan_coverage.csv"),weak=write(dir/"uncertainty.csv"),duplicate=write(dir/"duplicates.csv");
  auto trajectory=write(dir/"optimized_trajectory.tum");
  const Curve curve(s.states,r.imu,r.rig.gravity);
  keys<<"stamp_ns,px,py,pz,qx,qy,qz,qw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,delta_m,delta_rad\n";
  frames<<"stamp_ns,header_ns,solved,admitted,reason,valid_pose"<<columns<<'\n';
  scans<<"scan_header_ns,total"<<columns<<'\n';
  weak<<"stamp_ns,nx,ny,nz,plane_eigenvalue_ratio\n";
  track<<"track_id,image_ns,keyframe_ns,u,v,x,y,z\n";
  duplicate<<"source,stamp_ns,index\n";
  size_t valid=0;
  for(size_t i=0;i<r.frames.size();i++) {
    const auto& f=r.frames[i];
    const bool covered=f.stamp>=s.states.front().stamp && f.stamp<=s.states.back().stamp;
    frames<<f.stamp<<','<<f.header<<','<<f.solved<<','<<f.admitted<<','<<f.reason<<','<<covered;
    numbers(frames,coverage.frames[i]); frames<<'\n';
    if(!covered) continue;
    const auto pose=curve.at(f.stamp);
    trajectory<<f.tum<<" "<<pose.p.transpose()<<" "<<pose.q.coeffs().transpose()<<"\n";
    ++valid;
  }
  doc["valid_poses"]=valid;
  doc["missing_poses"]=r.frames.size()-valid;
  for(const auto& k:s.states) {
    auto raw=std::lower_bound(r.frames.begin(),r.frames.end(),k.stamp,[](const State& a,Time t){return a.stamp<t;});
    check(raw!=r.frames.end() && raw->stamp==k.stamp,"keyframe source");
    keys<<k.stamp; xyz(keys,k.p); xyz(keys,k.q.vec()); keys<<','<<k.q.w();
    xyz(keys,k.v); xyz(keys,k.bg); xyz(keys,k.ba);
    keys<<','<<(raw->p-k.p).norm()<<','<<raw->q.angularDistance(k.q)<<'\n';
  }
  for(const auto& v:s.tracks) for(const auto& m:v.measurements) {
    track<<m.support.index<<','<<m.support.stamp<<','<<s.states.at(m.index).stamp<<','<<m.u<<','<<m.v;
    xyz(track,v.world); track<<'\n';
  }
  size_t used=0,missing=0,restricted=0,invalid=0,checked=0;
  for(size_t j=0;j<r.scans.size();++j) {
    const auto& c=coverage.scans[j];
    scans<<r.scans[j].stamp<<','<<r.scans[j].points.size();
    numbers(scans,c); scans<<'\n';
    used+=c.kept; missing+=c.early+c.late; restricted+=c.restricted; invalid+=c.invalid; checked+=c.rechecked;
  }
  check(used+missing+restricted+invalid==r.points,"point accounting");
  doc["input_points"]=r.points; doc["used_points"]=used; doc["unsupported_points"]=missing;
  doc["restricted_points"]=restricted; doc["invalid_points"]=invalid; doc["rechecked_points"]=checked;
  const auto& last=s.iterations.back();
  for(const auto& v:last.weak) {
    weak<<v.stamp; xyz(weak,v.axis); weak<<','<<v.ratio<<'\n';
  }
  for(const auto* list:{&r.duplicates,&last.duplicates})
    for(const auto& v:*list) duplicate<<int(v.kind)<<','<<v.stamp<<','<<v.index<<'\n';
  std::ofstream joint;
  if(r.profile.enabled()) {
    joint=write(dir/"observability.csv");
    joint<<"round,begin_ns,end_ns,mode,measured,with_prior,trace_inertial,trace_plane,trace_visual,trace_prior,"
           "proposed,accepted,limited,normalized_eigenvector\n";
    doc["initial_bias_sha256"]=s.iterations.front().initial_bias_sha256;
    doc["profile_sha256"]=r.profile.digest;
    doc["frozen_associations"]=r.profile.frozen();
    doc["continuous_noise_source"]="uncalibrated offline baseline, SI per sqrt Hz";
    doc["sensitivity_multiplier_range"]=std::vector<double>{.5,2.};
    doc["gyro_accel_gyro_walk_accel_walk"]=std::vector<double>{.00095,.06,
        r.profile.variant=="C2"?0.:.00004,r.profile.variant=="C2"?0.:.003};
    doc["initial_gyro_sigma"]=.00012;
    doc["init_start_ns"]=r.origin.first; doc["init_end_ns"]=r.origin.last;
    doc["init_samples"]=r.origin.count; doc["init_period_ns"]=r.origin.period;
    doc["init_acc"]=values(r.origin.acc); doc["init_gyro"]=values(r.origin.gyro);
    doc["acceleration_scale"]=r.origin.scale;
    doc["clock"]="sensor_ns"; doc["image_correction_ns"]=r.frames.front().stamp-r.frames.front().header;
    doc["joint_scales"]=std::vector<double>(physicalStep,physicalStep+5);
    doc["null_threshold"]=nullThreshold; doc["weak_threshold"]=weakThreshold; doc["weak_limit"]=weakLimit;
    doc["joint_width"]=8; doc["joint_stride"]=4;
    doc["no_long_association"]=last.cross_accepted==0;
    doc["loops"]=last.loops;
  }
  size_t round=0;
  for(const auto& x:s.iterations) {
    ++round;
    YAML::Node row;
    row["termination"]=x.termination;
    row["stationary_gyro_samples"]=x.stationary;
    if(r.profile.enabled()) {
      row["stationary_tilt_dof"]=x.stationary_tilt_sigma>0.?2:0;
      row["stationary_tilt_sigma_m_s2"]=x.stationary_tilt_sigma;
    }
    row["inertial_intervals"]=x.inertial; row["plane_observations"]=x.plane;
    row["visual_observations"]=x.vision; row["conflicts"]=x.conflicts;
    row["trusted_keyframes"]=x.trusted.size();
    row["weak_axes"]=x.weak.size(); row["loop_edges"]=x.loops;
    row["initial_cost_imu_plane_vision"]=values(x.initial);
    row["final_cost_imu_plane_vision"]=values(x.cost);
    if(r.profile.enabled()) {
      row["plane_normal_observations"]=x.normal;
      if(r.profile.guarded()) {
        row["geometry_rejected_steps"]=x.geometry_rejected;
        row["normal_groups"]=x.normal_groups;
        row["normal_correlated_observations"]=x.normal_correlated;
        row["normal_max_group_size"]=x.normal_max_group;
        row["normal_effective_observations"]=x.normal_effective;
      }
      row["association_sha256"]=x.association_sha256;
      row["plane_sha256"]=x.plane_sha256; row["vision_sha256"]=x.vision_sha256;
      row["cross_window_accepted"]=x.cross_accepted; row["cross_window_rejected"]=x.cross_rejected;
      row["max_span_s"]=x.max_span_s; row["joint_windows"]=x.windows.size();
      row["accepted_step"]=x.step;
      for(auto& w:x.windows) for(int j=0;j<w.measured.size();j++) {
        joint<<round<<','<<s.states.at(w.first).stamp<<','<<s.states.at(w.last).stamp<<','<<j
             <<','<<w.measured[j]<<','<<w.with_prior[j];
        for(int k=0;k<4;k++) joint<<','<<w.trace[k];
        if(j<w.modes.cols()) {
          joint<<','<<w.proposed[j]<<','<<w.accepted[j]<<','<<(std::abs(w.proposed[j]-w.accepted[j])>1.e-8)
               <<','<<w.modes.col(j).transpose();
        } else joint<<",,,0,";
        joint<<'\n';
      }
    }
    doc["iterations"].push_back(row);
  }
  if(joint.is_open()) joint.close();
  for(auto* stream:{&keys,&track,&frames,&scans,&weak,&duplicate,&trajectory}) stream->close();
}
} // namespace

Coverage reconstruct(const Recording& r,const Solution& s,const PointSink& accept) {
  check(!s.iterations.empty() && s.iterations.back().converged,"no converged solution");
  const Curve curve(s.states,r.imu,r.rig.gravity);
  const auto start=s.states.front().stamp, end=s.states.back().stamp;
  const Bounds bounds{start,end,r.input.stop};
  Coverage counts;
  counts.frames.resize(r.frames.size());
  counts.scans.resize(r.scans.size());
  const bool review=std::any_of(r.frames.begin(),r.frames.end(),[](const State& x){return !x.admitted;});
  // Index independent approved observations before examining any restricted
  // point. Recovered samples never become evidence for additional recoveries.
  const auto& trusted=s.iterations.back().trusted;
  const auto posterior=[&](Time stamp) {
    auto right=std::lower_bound(s.states.begin(),s.states.end(),stamp,
        [](const State& a,Time t){return a.stamp<t;});
    return right!=s.states.end() && trusted.count(right->stamp) &&
           (right==s.states.begin() || trusted.count(std::prev(right)->stamp));
  };
  Grid independent;
  for(int pass=0;pass<=int(review);pass++) {
    for(size_t j=0;j<r.scans.size();j++) {
      const auto& scan=r.scans[j]; auto& c=counts.scans[j];
      for(size_t i=0;i<scan.points.size();i++) {
        const auto& p=scan.points[i];
        const Time t=scan.stamp+p.offset;
        if(!bounds.usable(t)) {
          if(pass==0) ++(t<start ? c.early : c.late);
          continue;
        }
        const auto it=pointOwner(r.frames,t);
        if(it==r.frames.end()) {
          if(pass==0) ++c.late;
          continue;
        }
        if(it->admitted!=(pass==0)) continue;
        auto& frame=counts.frames[it-r.frames.begin()];
        const double d=p.xyz.squaredNorm();
        if(!(d>r.rig.blind*r.rig.blind && d<r.rig.max_range*r.rig.max_range) || !std::isfinite(p.intensity)) {
          ++c.invalid; ++frame.invalid; continue;
        }
        const auto pose=curve.at(t);
        const Vec3 world=pose.p+pose.q*(r.rig.imu_lidar*p.xyz.cast<double>());
        check(world.allFinite(),"invalid projection");
        if(pass==1) {
          const auto match=independent.find(Cell(world));
          if(!it->solved || !posterior(t) || match==independent.end() || match->second.n<5 ||
             match->second.last-match->second.first<250000000 ||
             (match->second.sum/match->second.n-world).norm()>.06) {
            ++frame.restricted; ++c.restricted; continue;
          }
          ++frame.rechecked; ++c.rechecked;
        } else if(review) independent[Cell(world)].add(world,p.intensity,it->stamp);
        accept({Source::Laser,scan.stamp,static_cast<int64_t>(i)},t,world,p.intensity);
        ++frame.kept; ++c.kept;
      }
    }
  }
  return counts;
}

void verify(const Path& dir) {
  auto doc=YAML::LoadFile(dir/"offline_summary.yaml");
  check(doc["complete"].as<bool>(),"uncommitted assets");
  if(doc["schema"] || doc["version"].as<std::string>().rfind("offline_v2_",0)==0 ||
     fs::exists(dir/"offline_summary.sha256") || fs::exists(dir/"holdout.csv")) {
    std::ifstream seal(dir/"offline_summary.sha256");
    std::string digest;
    check(bool(seal>>digest) && (seal>>std::ws).eof() && digest==sha256(dir/"offline_summary.yaml"),
          "summary digest");
    check(doc["schema"].as<std::string>()==schema && doc["holdout"]["passed"].as<bool>() &&
          doc["holdout"]["training_overlap"].as<size_t>()==0 && doc["missing_poses"].as<size_t>()==0,
          "invalid holdout evidence");
    for(const auto& name:extraAssets)
      check(sha256(dir/name)==doc["sha256"][name].as<std::string>(),"bad digest "+name);
  }
  for(const auto& name:assets)
    check(sha256(dir/name)==doc["sha256"][name].as<std::string>(),"bad digest "+name);
  check(doc["sha256"]["raw_trajectory.tum"].as<std::string>()==doc["input_sha256"]["trajectory"].as<std::string>(),
        "initial poses changed");
  sa_localization::Config cfg;
  cfg.map_path=dir/"optimized_map.pcd"; cfg.metadata_path=dir/"optimized_map.pcd.yaml";
  cfg.calibration_id=doc["calibration_id"].as<std::string>();
  auto prior=sa_localization::PriorMapManager::load(cfg);
  const auto& m=prior->metadata();
  const auto g=doc["gravity"].as<std::vector<double>>();
  check(m.version==doc["version"].as<std::string>() && g.size()==3 &&
        m.gravity.isApprox(Eigen::Map<const Vec3>(g.data()),1.e-8),"metadata mismatch");
  std::ifstream stream(dir/"optimized_trajectory.tum");
  size_t n=0;
  std::string row;
  while(std::getline(stream,row)) {
    std::istringstream in(row);
    double time;
    Vec3 p;
    Quat q;
    check(bool(in>>time>>p.x()>>p.y()>>p.z()>>q.x()>>q.y()>>q.z()>>q.w()) &&
          std::isfinite(time) && p.allFinite() && std::abs(q.norm()-1)<1.e-6,"invalid TUM");
    ++n;
  }
  check(n==doc["valid_poses"].as<size_t>() && n>=2,"truncated poses");
}

std::vector<State> readKeyframes(const Path& dir) {
  std::ifstream file(dir/"keyframes.csv");
  std::string line;
  std::getline(file,line);
  std::vector<State> keys;
  while(std::getline(file,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    State s;
    double dp,da;
    check(bool(row>>s.stamp>>s.p.x()>>s.p.y()>>s.p.z()>>s.q.x()>>s.q.y()>>s.q.z()>>s.q.w()
                  >>s.v.x()>>s.v.y()>>s.v.z()>>s.bg.x()>>s.bg.y()>>s.bg.z()
                  >>s.ba.x()>>s.ba.y()>>s.ba.z()>>dp>>da) &&
          (row>>std::ws).eof() && (keys.empty() || s.stamp>keys.back().stamp) &&
          std::abs(s.q.norm()-1)<1.e-6 && s.p.allFinite() && s.v.allFinite() &&
          s.bg.allFinite() && s.ba.allFinite(),"keyframe row");
    keys.push_back(s);
  }
  check(file.eof() && keys.size()>=2,"missing keyframes");
  return keys;
}

void checkLegacyHoldout(const Recording& r,const Path& map,const Path& destination) {
  check(!r.profile.enabled() && !fs::exists(destination),"legacy check requires a new directory");
  verify(map);
  const auto original=YAML::LoadFile(map/"offline_summary.yaml");
  check(!original["schema"] && original["input_sha256"].as<decltype(r.input.hashes)>()==r.input.hashes &&
        original["stop_ns"].as<Time>()==r.input.stop &&
        original["calibration_id"].as<std::string>()==r.input.calibration,"legacy inputs");
  Solution s;
  s.states=readKeyframes(map);
  auto name=destination.string()+".building.XXXXXX";
  check(mkdtemp(name.data())!=nullptr,"cannot stage "+destination.string());
  const Path dir(name);
  try {
    YAML::Node doc;
    doc["source_summary_sha256"]=sha256(map/"offline_summary.yaml");
    checkHoldout(dir,destination,r,s,doc);
    doc["complete"]=true;
    summary(dir,doc);
    check(renameat2(AT_FDCWD,dir.c_str(),AT_FDCWD,destination.c_str(),RENAME_NOREPLACE)==0,"legacy commit");
  } catch(...) {
    std::error_code ignored;
    fs::remove_all(dir,ignored);
    throw;
  }
}

void publish(const Recording& r,const Solution& s,const Path& destination,
             const std::function<void(const Path&)>& beforeCommit) {
  check(!fs::exists(destination),"version already exists");
  auto name=destination.string()+".building.XXXXXX";
  check(mkdtemp(name.data())!=nullptr,"cannot stage "+destination.string());
  Path dir(name);
  try {
    YAML::Node doc;
    if(r.profile.enabled()) {
      check(r.origin.count && !s.iterations.empty() && s.states.size()>=2,"missing calibrated solution");
      for(const auto& report:s.iterations)
        check(report.converged && report.inertial==s.states.size()-1 &&
              (report.plane>=4 || report.vision>=6) && report.cost.allFinite() &&
              (!r.profile.guarded() || !report.windows.empty()),"disconnected or invalid solution");
      checkHoldout(dir,destination,r,s,doc);
    }
    Grid voxels;
    auto coverage=reconstruct(r,s,[&](const Source&,Time t,const Vec3& world,float intensity){
      voxels[Cell(world)].add(world,intensity,t);
    });
    check(!voxels.empty(),"no valid points");
    pcl::PointCloud<pcl::PointXYZI> cloud;
    cloud.reserve(voxels.size());
    for(const auto& item:voxels) {
      const auto& x=item.second;
      pcl::PointXYZI p;
      p.getVector3fMap()=(x.sum/x.n).cast<float>();
      p.intensity=x.intensity/x.n;
      cloud.push_back(p);
    }
    check(pcl::io::savePCDFileBinary((dir/"optimized_map.pcd").string(),cloud)==0,"PCD write");
    fs::copy_file(r.input.paths.at("trajectory"),dir/"raw_trajectory.tum");
    sa_localization::MapMetadata meta;
    meta.version=(r.profile.enabled()?"offline_v2_":"offline_")+sha256(dir/"optimized_map.pcd").substr(0,20);
    meta.calibration_id=r.input.calibration;
    meta.frame_id="map";
    meta.gravity=r.rig.gravity;
    meta.save(dir/"optimized_map.pcd.yaml");
    doc["complete"]=true; doc["version"]=meta.version; doc["calibration_id"]=meta.calibration_id;
    doc["frame_id"]=meta.frame_id; doc["gravity"]=values(meta.gravity);
    doc["input_sha256"]=r.input.hashes; doc["stop_ns"]=r.input.stop;
    doc["voxel_m"]=voxel; doc["points"]=cloud.size(); doc["keyframes"]=s.states.size();
    doc["begin_ns"]=s.states.front().stamp; doc["end_ns"]=s.states.back().stamp;
    doc["max_imu_gap_ns"]=maxImuGap;
    diagnostics(dir,r,s,coverage,doc);
    for(const auto& name:assets) doc["sha256"][name]=sha256(dir/name);
    if(r.profile.enabled()) for(const auto& name:extraAssets) doc["sha256"][name]=sha256(dir/name);
    summary(dir,doc);
    if(beforeCommit) beforeCommit(dir);
    verify(dir);
    for(const auto& [key,path]:r.input.paths)
      check(sha256(path)==r.input.hashes.at(key),"input changed during solve: "+key);
    if(renameat2(AT_FDCWD,dir.c_str(),AT_FDCWD,destination.c_str(),RENAME_NOREPLACE)!=0)
      throw std::runtime_error("atomic commit: "+std::string(strerror(errno)));
  } catch(...) {
    std::error_code ignored;
    fs::remove_all(dir,ignored);
    throw;
  }
}
} // namespace sa_offline
