// Sensor-only replay of the production BTC search on an ordered submap roster.
#include "loop_geometry.h"
#include <btc.h>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>

namespace {
using namespace sa_loop;

void requireFields(const YAML::Node& row, const std::set<std::string>& expected) {
  std::set<std::string> keys;
  for (const auto& entry : row) keys.insert(entry.first.as<std::string>());
  if (!row.IsMap() || keys != expected || row.size() != expected.size())
    throw std::invalid_argument("unexpected sensor plan fields");
}

Cloud::Ptr readCloud(const std::string& path) {
  Cloud::Ptr points(new Cloud);
  if (pcl::io::loadPCDFile(path, *points) < 0) throw std::runtime_error("unreadable submap " + path);
  return points;
}

void replay(const YAML::Node& plan, const std::filesystem::path& out, bool nearest, bool exhaustive) {
  std::set<std::string> allowed={"config","nodes","similarity","min_btc_score","exclusion_seconds",
                       "radius","min_overlap","max_rmse","min_eigen_ratio","min_triangles"};
  int weak_budget=0;
  bool refit=false;
  if(plan["weak_budget"] || plan["refit_consensus"]) {
    allowed.insert("weak_budget");allowed.insert("refit_consensus");
    weak_budget=plan["weak_budget"].as<int>();
    refit=plan["refit_consensus"].as<bool>();
    if(nearest || weak_budget<1 || weak_budget>2) throw std::invalid_argument("invalid BTC-only experiment");
  }
  const bool independent=plan["independent_nearest"] && plan["independent_nearest"].as<bool>();
  if(plan["independent_nearest"]) allowed.insert("independent_nearest");
  if(independent && !nearest) throw std::invalid_argument("independent measurement requires nearest source");
  requireFields(plan,allowed);
  if (!plan["nodes"].IsSequence() || plan["nodes"].size() == 0)
    throw std::invalid_argument("missing sensor roster");
  for (const auto& node : plan["nodes"]) {
    std::set<std::string> fields={"id","stamp","cloud"};
    if(nearest) fields.insert("raw_xyz");
    if(independent) fields.insert("raw_quat");
    if(node["cloud_complete"].IsDefined()) fields.insert("cloud_complete");
    requireFields(node,fields);
  }
  if (!std::filesystem::create_directory(out)) throw std::runtime_error("output already exists");
  ConfigSetting settings;
  auto config = plan["config"].as<std::string>();
  load_config_setting(config, settings);
  settings.skip_near_num_ = 0;
  settings.similarity_threshold_ = plan["similarity"].as<double>();
  settings.icp_threshold_ = plan["min_btc_score"].as<double>();
  BtcDescManager btc(settings);
  btc.min_time_separation_ = plan["exclusion_seconds"].as<double>();
  VerificationConfig gates;
  gates.radius = plan["radius"].as<double>();
  gates.min_overlap = plan["min_overlap"].as<double>();
  gates.max_rmse = plan["max_rmse"].as<double>();
  gates.min_eigen_ratio = plan["min_eigen_ratio"].as<double>();
  const auto min_triangles = plan["min_triangles"].as<size_t>();
  std::ofstream rows(out/"queries.csv"), candidates(out/"candidates.csv"), information(out/"measurements.txt");
  information << std::setprecision(17);
  std::ofstream ranked_rows(out/"ranked.csv");
  ranked_rows<<"id,source,rank,target,score,triangles,geometry,reason,tx,ty,tz,qx,qy,qz,qw\n"<<std::setprecision(17);
  std::ofstream timing(out/"timing.csv"),oracle;
  timing<<"query,extraction_ms,rank_ms,precomputed_geometry_ms\n";
  std::ofstream work_rows(out/"registration_work.csv");
  work_rows<<"query,source,rank,target,icp_calls,geometry,reason\n";
  std::ofstream trials;
  if(weak_budget) {
    trials.open(out/"candidate_trials.csv");
    trials<<"source,target,rank,weak,distinct_corners,seed_method,seed_x,seed_y,seed_z,seed_qx,seed_qy,seed_qz,seed_qw,decision,icp_passes\n"<<std::setprecision(17);
  }
  std::vector<std::vector<BTC>> history;
  if(exhaustive) {
    oracle.open(out/"oracle.csv");
    oracle<<"query,target,exhaustive,indexed\n";
  }
  using Clock=std::chrono::steady_clock;
  using Milliseconds=std::chrono::duration<double,std::milli>;
  std::vector<Eigen::Vector3d> positions;
  std::vector<Pose> raw;
  std::vector<bool> complete;
  rows << "id,descriptors,max_votes,target,score,triangles,stage,geometry,reason,tx,ty,tz,qx,qy,qz,qw\n" << std::setprecision(17);
  candidates << "id,rank,target,votes,triangles,score\n" << std::setprecision(17);
  std::vector<std::string> paths;
  for (const auto& node : plan["nodes"]) {
    int id = paths.size();
    double stamp = node["stamp"].as<double>();
    if (node["id"].as<int>() != id || (!paths.empty() && stamp <= btc.frame_times_.back()))
      throw std::runtime_error("invalid submap roster");
    paths.push_back(node["cloud"].as<std::string>());
    auto cloud = readCloud(paths.back());
    const auto integrity=node["cloud_complete"];
    const bool known=integrity.IsDefined() && !integrity.IsNull();
    complete.push_back(known && integrity.as<bool>());
    btc.frame_times_.push_back(stamp);
    std::vector<BTC> descriptors;
    const auto start=Clock::now();
    btc.GenerateBtcDescs(complete.back()?cloud:Cloud::Ptr(new Cloud), id, descriptors);
    const auto extracted=Clock::now();
    BtcSearchTrace trace;
    int proposed = -1;
    if (nearest) {
      const auto xyz = node["raw_xyz"].as<std::vector<double>>();
      if (xyz.size() != 3) throw std::runtime_error("invalid raw anchor");
      const Eigen::Vector3d position(xyz[0],xyz[1],xyz[2]);
      if (!position.allFinite()) throw std::runtime_error("nonfinite raw anchor");
      if(independent) {
        const auto quat=node["raw_quat"].as<std::vector<double>>();
        if(quat.size()!=4) throw std::invalid_argument("bad raw orientation");
        Eigen::Quaterniond q(quat[3],quat[0],quat[1],quat[2]);
        if(!std::isfinite(q.norm()) || std::abs(q.norm()-1)>1e-5) throw std::invalid_argument("bad raw pose");
        Pose pose=Pose::Identity();pose.linear()=q.normalized().toRotationMatrix();pose.translation()=position;
        raw.push_back(pose);
      }
      double distance = std::numeric_limits<double>::infinity();
      for (int i = 0; i < id; ++i) {
        if(!complete.back() || !complete[i]) continue;
        if (stamp-btc.frame_times_[i] < btc.min_time_separation_) continue;
        const double d = (position-positions[i]).squaredNorm();
        if (d < distance) { distance = d; proposed = i; }
      }
      positions.push_back(position);
    }
    std::vector<BtcCandidate> ranked;
    if(independent && proposed>=0) {
      BtcCandidate candidate;candidate.target=proposed;
      const Pose seed=raw[proposed].inverse()*raw[id];
      candidate.transform={seed.translation(),seed.linear()};
      ranked.push_back(candidate);
    } else if(!independent && (!nearest || proposed>=0)) {
      ranked=btc.RankedCandidates(descriptors,min_triangles,&trace,nearest?proposed:-1,weak_budget,refit);
    }
    const auto ranked_at=Clock::now();
    bool consensus=false;
    size_t coarse_rank=0;
    for (const auto& item:trace.candidates) {
      consensus |= item.triangles>=min_triangles;
      candidates<<id<<','<<++coarse_rank<<','<<item.target<<','<<item.votes<<','<<item.triangles<<','<<item.score<<'\n';
    }
    const char* source_name=nearest?"nearest":"btc";
    size_t rank=0;
    auto poseFields=[](std::ostream& out,const Pose& t) {
      const Eigen::Quaterniond q(t.linear());
      for(double x:{t.translation().x(),t.translation().y(),t.translation().z(),q.x(),q.y(),q.z(),q.w()})
        out<<','<<x;
      out<<'\n';
    };
    if (ranked.empty()) {
      const char* stage=nearest?(proposed<0?"no_eligible_history":"pair_geometry"):
          descriptors.empty()?"empty_descriptors":trace.candidates.empty()?"coarse_votes":
          consensus?"geometry_score":"triangle_consensus";
      const char* reason=complete.back()?"no_candidate":known?"realtime_overflow":"unknown_cloud_integrity";
      rows<<id<<','<<descriptors.size()<<','<<trace.max_votes<<",-1,0,0,"<<stage<<",0,"<<reason;
      poseFields(rows,Pose::Identity());
    }
    for (auto& c:ranked) {
      ++rank;
      const auto& sp=btc.plane_cloud_vec_.at(id);
      const auto& tp=btc.plane_cloud_vec_.at(c.target);
      const auto seed=c.transform;
      Pose t=Pose::Identity();
      Verification v;int attempts=0;
      if(independent) {
        Pose initial=raw[c.target].inverse()*raw[id];
        v=measureCloudEdge(*cloud,*readCloud(paths.at(c.target)),complete[id],complete[c.target],initial,gates,t,attempts);
      } else {
        const bool ok=btc.RefineCandidate(id,c);attempts=c.icp_passes;
        t.linear()=c.transform.second;t.translation()=c.transform.first;
        if(ok) v=verifyRegistration(*cloud,*readCloud(paths.at(c.target)),*sp,*tp,t,gates);
        else v.reason="icp_failed";
      }
      work_rows<<id<<','<<source_name<<','<<rank<<','<<c.target<<','<<attempts<<','<<v.accepted<<','<<v.reason<<'\n';
      if(trials.is_open()) {
        const Eigen::Quaterniond q(seed.second);
        trials<<id<<','<<c.target<<','<<rank<<','<<c.weak<<','<<c.distinct_corners<<','<<c.seed_method
              <<','<<seed.first.x()<<','<<seed.first.y()<<','<<seed.first.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<v.reason<<','<<c.icp_passes<<'\n';
      }
      if(rank==1) {
        rows<<id<<','<<descriptors.size()<<','<<trace.max_votes<<','<<c.target<<','<<c.score<<','<<c.triangles.size()
            <<",candidate,"<<v.accepted<<','<<v.reason;
        poseFields(rows,t);
      }
      ranked_rows<<id<<','<<source_name<<','<<rank<<','<<c.target<<','<<c.score<<','<<c.triangles.size()
                 <<','<<v.accepted<<','<<v.reason;
      poseFields(ranked_rows,t);
      if(v.accepted) {
        information<<id<<' '<<c.target;
        for(int i=0;i<6;++i) for(int j=0;j<6;++j) information<<' '<<v.information(i,j);
        information<<'\n';
      }
    }
    for(const auto& item:trace.candidates) {
      if(std::any_of(ranked.begin(),ranked.end(),[&](const auto& c){return c.target==item.target;})) continue;
      if(trials.is_open() && !item.rejection.empty()) {
        trials<<id<<','<<item.target<<",0,1,"<<item.distinct_corners<<",none,,,,,,,,"<<item.rejection<<",0\n";
      }
      ranked_rows<<id<<','<<source_name<<",0,"<<item.target<<','<<item.score<<','<<item.triangles
                 <<",0,"<<(!item.rejection.empty()?item.rejection:item.triangles<min_triangles?"triangles":"geometry_score");
      poseFields(ranked_rows,Pose::Identity());
    }
    timing<<id<<','<<Milliseconds(extracted-start).count()<<','<<Milliseconds(ranked_at-extracted).count()
          <<','<<Milliseconds(Clock::now()-ranked_at).count()<<'\n';
    if(exhaustive) {
      for(size_t j=0;j<history.size();++j) {
        if(stamp-btc.frame_times_[j]<btc.min_time_separation_) continue;
        size_t expected=0;
        for(const auto& q:descriptors) {
          const double radius=q.triangle_.norm()*settings.rough_dis_threshold_;
          for(const auto& h:history[j]) {
            if((q.triangle_-h.triangle_).norm()>=radius) continue;
            const double similarity=(binary_similarity(q.binary_A_,h.binary_A_)+
                binary_similarity(q.binary_B_,h.binary_B_)+binary_similarity(q.binary_C_,h.binary_C_))/3.;
            if(similarity>settings.similarity_threshold_) ++expected;
          }
        }
        BtcSearchTrace indexed;
        btc.RankedCandidates(descriptors,min_triangles,&indexed,j);
        oracle<<id<<','<<j<<','<<expected<<','<<indexed.max_votes<<'\n';
        if(expected!=indexed.max_votes) throw std::runtime_error("coarse retrieval differs from exhaustive pairing");
      }
      history.push_back(descriptors);
    }
    btc.AddBtcDescs(descriptors);
  }
  rows.close(); candidates.close(); information.close(); ranked_rows.close();
  if (!rows || !candidates || !information || !ranked_rows || !timing || (exhaustive && !oracle)) throw std::runtime_error("incomplete BTC trace");
}
}

int main(int argc, char** argv) {
  try {
    bool nearest = argc == 4 && std::string(argv[3]) == "nearest";
    bool exhaustive=argc==4 && std::string(argv[3])=="exhaustive";
    if (argc != 3 && !nearest && !exhaustive) throw std::invalid_argument("usage: ncd_btc_replay sensor-plan.json new-directory [nearest|exhaustive]");
    replay(YAML::LoadFile(argv[1]), argv[2], nearest, exhaustive);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
