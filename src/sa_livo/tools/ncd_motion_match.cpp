// Offline map search on SA-LIVO submaps, expressed in each anchor's IMU frame.
#include "ncd_search_trace.h"
#include "ncd_polar.h"
#include <thread>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <optional>
#include <sys/resource.h>
#include <fstream>
#include <iostream>
#include <set>

namespace loc = sa_localization;
using Clock = std::chrono::steady_clock;

namespace {
Eigen::Isometry3d decodePose(const YAML::Node& node) {
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  for(int r=0;r<4;++r) for(int c=0;c<4;++c) pose.matrix()(r,c)=node[r][c].as<double>();
  if(!loc::validTransform(pose)) throw std::invalid_argument("invalid relative pose");
  return pose;
}

YAML::Node encodePose(const Eigen::Isometry3d& pose) {
  YAML::Node result;
  for(int r=0;r<4;++r) for(int c=0;c<4;++c) result[r][c]=pose.matrix()(r,c);
  return result;
}

void allowedKeys(const YAML::Node& row,const std::set<std::string>& allowed) {
  if (!row.IsMap()) throw std::invalid_argument("expected sensor input mapping");
  for (const auto& entry:row)
    if (!allowed.count(entry.first.as<std::string>())) throw std::invalid_argument("unexpected field in sensor input");
}
Eigen::Vector3d gravityVector(const YAML::Node& row) {
  const auto values=row.as<std::vector<double>>();
  if(values.size()!=3) throw std::invalid_argument("invalid gravity");
  Eigen::Vector3d g(values[0],values[1],values[2]);
  if(!g.allFinite() || g.norm()<1e-6) throw std::invalid_argument("invalid gravity");
  return g;
}
void preparePolar(const YAML::Node& plan,const std::string& output) {
  allowedKeys(plan,{"nodes"});
  std::ofstream stream(output,std::ios::binary);
  for(const auto& node:plan["nodes"]) {
    allowedKeys(node,{"id","pose","cloud","gravity"});
    loc::Cloud cloud;
    if(pcl::io::loadPCDFile(node["cloud"].as<std::string>(),cloud)<0) throw std::runtime_error("bad polar map cloud");
    const auto desc=ncd_polar::describe(cloud,gravityVector(node["gravity"]));
    const auto pose=decodePose(node["pose"]);
    const int id=node["id"].as<int>();
    stream.write(reinterpret_cast<const char*>(&id),sizeof(id));
    stream.write(reinterpret_cast<const char*>(pose.matrix().data()),16*sizeof(double));
    stream.write(reinterpret_cast<const char*>(desc.level.data()),9*sizeof(double));
    stream.write(reinterpret_cast<const char*>(desc.data.data()),desc.data.size()*sizeof(float));
  }
  stream.close(); if(!stream) throw std::runtime_error("failed to seal polar descriptor library");
}
std::vector<ncd_polar::Entry> loadBank(const std::string& path) {
  std::ifstream stream(path,std::ios::binary);
  if(!stream) throw std::runtime_error("missing polar descriptor library");
  std::vector<ncd_polar::Entry> out;
  while(stream.peek()!=std::char_traits<char>::eof()) {
    ncd_polar::Entry e;
    stream.read(reinterpret_cast<char*>(&e.id),sizeof(e.id));
    stream.read(reinterpret_cast<char*>(e.anchor.matrix().data()),16*sizeof(double));
    stream.read(reinterpret_cast<char*>(e.desc.level.data()),9*sizeof(double));
    stream.read(reinterpret_cast<char*>(e.desc.data.data()),e.desc.data.size()*sizeof(float));
    if(!stream || e.id!=int(out.size()) || !loc::validTransform(e.anchor) || !e.desc.level.allFinite() ||
       !std::all_of(e.desc.data.begin(),e.desc.data.end(),[](float x){return std::isfinite(x);}))
      throw std::invalid_argument("invalid polar descriptor library");
    out.push_back(std::move(e));
  }
  if(out.empty()) throw std::runtime_error("empty polar descriptor library");
  return out;
}

loc::Cloud loadCloud(const std::string& path,const loc::Config& config) {
  loc::Cloud cloud;
  if(pcl::io::loadPCDFile(path,cloud)<0) throw std::runtime_error("unreadable query cloud: "+path);
  return loc::filteredCloud(cloud,config.fine_resolution,config.query_radius);
}

YAML::Node metrics(const loc::MatchResult& result) {
  YAML::Node values;
  values["success"]=result.success;
  values["reason"]=result.reason;
  values["overlap"]=result.overlap;
  values["inliers"]=result.inliers;
  if(std::isfinite(result.rmse)) values["rmse_m"]=result.rmse;
  if(result.success) values["pose"]=encodePose(result.T_map_lidar);
  return values;
}

loc::Config loadConfig(const YAML::Node& plan) {
  loc::Config c;
  const auto p=plan["parameters"];
  c.map_path=plan["map"].as<std::string>();
  c.metadata_path=c.map_path+".yaml";
  c.calibration_id=plan["calibration_id"].as<std::string>();
  // Every Config field consumed by PriorMapManager or KissRelocalizer is read
  // from the original effective launch settings, including the timeout.
#define READ(field) c.field=p[#field].as<decltype(c.field)>()
  READ(frame_id); READ(map_sigma); READ(kiss_resolution); READ(fine_resolution);
  READ(query_radius); READ(tile_size); READ(tile_stride); READ(min_inliers);
  READ(min_query_points); READ(threads); READ(correspondence_distance);
  READ(overlap_min); READ(rmse_max); READ(gravity_max_deg); READ(observability_ratio);
  READ(verify_translation); READ(verify_rotation_deg); READ(ambiguity_overlap);
  READ(ambiguity_rmse); READ(match_timeout);
  c.whole_map_max_voxels=p["whole_map_max_voxels"].as<int>(c.whole_map_max_voxels);
  c.gravity_search=p["gravity_search"].as<bool>(false);
  c.btc_index_path=p["btc_index_path"].as<std::string>("");
  c.btc_top_k=p["btc_top_k"].as<int>(c.btc_top_k);
#undef READ
  c.validate();
  return c;
}

using Prepared=std::shared_ptr<const loc::PreparedRefinement>;
using PreparedChecks=std::map<std::string,Prepared>;
using PairErrors=std::array<double,2>;
bool verify(const loc::MatchResult& candidate, const YAML::Node& verification,
            loc::KissRelocalizer& matcher, const loc::Config& config,
            const loc::PriorMapManager& map, YAML::Node checks, PreparedChecks* reuse=nullptr,
            loc::RefinementStats* stats=nullptr, PairErrors* errors=nullptr) {
    bool passed=true;
    std::optional<Eigen::Isometry3d> previous_anchor;
    for(const auto& v:verification) {
      const auto relative=decodePose(v["relative"]);
      const auto guess=candidate.T_map_lidar*relative;
      const auto path=v["cloud"].as<std::string>();
      Prepared scan;
      if(reuse) {
        auto& slot=(*reuse)[path];
        if(!slot) slot=matcher.prepare(loadCloud(path,config),map,true,stats);
        scan=slot;
      } else scan=matcher.prepare(loadCloud(path,config),map,false,stats);
      const auto fit=matcher.refine(*scan,guess,true,stats);
      auto check=metrics(fit);
      check["id"]=v["id"];
      bool consistent=fit.success;
      if(fit.success) {
        const auto delta=guess.inverse()*fit.T_map_lidar;
        const double dx=delta.translation().norm();
        const double da=Eigen::AngleAxisd(delta.linear()).angle()*180./loc::kPi;
        check["translation_m"]=dx; check["rotation_deg"]=da;
        consistent=dx<=config.verify_translation && da<=config.verify_rotation_deg;
        if(map.btcPlaceCount()) {
          Eigen::Isometry3d anchor;
          if(const char* reason=loc::verificationCorrection(config,guess,relative,fit.T_map_lidar,
                 previous_anchor ? &*previous_anchor : nullptr,anchor)) {
            consistent=false;
            check["rejection"]=reason;
          } else {
            previous_anchor=anchor;
          }
        }
        if(errors) {
          // Compare the same set of source points at every place. A missing
          // correspondence contributes the truncation radius, not zero error.
          const double radius=config.correspondence_distance;
          const double error=std::sqrt(fit.overlap*fit.rmse*fit.rmse+(1.-fit.overlap)*radius*radius);
          if(consistent) errors->at(checks.size())=error;
          check["clipped_rmse_m"]=error;
        }
      }
      check["consistent"]=consistent;
      passed=passed && consistent;
      checks.push_back(check);
    }
    return passed;
}

void resolveBtcAmbiguity(const std::vector<loc::MatchResult>& candidates,
                         const YAML::Node& verification, loc::KissRelocalizer& matcher,
                         const loc::Config& config, const loc::PriorMapManager& map,
                         YAML::Node out) {
  PreparedChecks prepared;
  std::vector<PairErrors> errors(candidates.size());
  std::vector<size_t> survivors;
  for(size_t i=0;i<candidates.size();++i) {
    errors[i].fill(std::numeric_limits<double>::infinity());
    auto hypothesis=metrics(candidates[i]);
    const bool passed=verify(candidates[i],verification,matcher,config,map,
                             hypothesis["verification"],&prepared,nullptr,&errors[i]);
    hypothesis["survives"]=passed;
    out["hypotheses"].push_back(hypothesis);
    if(passed) survivors.push_back(i);
  }
  if(survivors.empty()) {
    out["reason"]="independent verification failed";
    return;
  }
  // Both independent views must favor the same place by the configured
  // ambiguity margin. Never resolve a tie using BTC order or the query fit.
  const auto winner=*std::min_element(survivors.begin(),survivors.end(),
    [&](size_t a,size_t b){return errors[a][0]<errors[b][0];});
  // A place rejected in one view may still contradict the winner in the other.
  for(size_t i=0;i<candidates.size();++i) {
    if(i==winner) continue;
    for(size_t view=0;view<errors[i].size();++view) {
      if(errors[i][view]-errors[winner][view]<config.ambiguity_rmse) {
        out["reason"]="ambiguous independent verification";
        return;
      }
    }
  }
  out["selected_hypothesis"]=winner;
  out["candidate"]=metrics(candidates[winner]);
  out["verification"]=YAML::Clone(out["hypotheses"][winner]["verification"]);
  out["geometry_pass"]=true;
  out["reason"]="two independent submaps resolved ambiguity";
}

YAML::Node studyQuery(const YAML::Node& row,const loc::Config& config,
                      const loc::PriorMapManager& map,const std::string& strategy,
                      const std::vector<ncd_polar::Entry>& bank,bool reuse_refinement,bool residual_cache,bool prune) {
  const auto received=Clock::now();
  const bool polar=strategy=="polar";
  const bool archived_long=strategy=="recheck_long";
  if(polar || archived_long) {
    std::set<std::string> keys={"offset_s","ids","stamps_ns","far_id","gravity","cloud","verification","reason"};
    if(archived_long) keys.insert("archived_pose");
    allowedKeys(row,keys);
    for(const auto& check:row["verification"])
      allowedKeys(check,{"id","cloud","relative","wait_seconds","travel_m","turn_deg"});
  }
  YAML::Node out;
  out["offset_s"]=row["offset_s"];
  out["decision"]="insufficient";
  if(row["reason"]) {out["reason"]=row["reason"];return out;}
  loc::KissRelocalizer matcher(config);
  loc::SearchTrace trace;
  loc::RefinementStats refinement;
  trace.reuse_refinement=reuse_refinement;
  trace.residual_cache=residual_cache;trace.prune_impossible=prune;
  trace.query_local_residual=residual_cache && !config.prewarm_descriptor_cache;
  trace.refinement_stats=&refinement;
  trace.record_correspondences=polar;
  trace.round_robin=strategy=="round_robin" || polar;
  auto checks=row["verification"];
  std::set<std::string> paths{row["cloud"].as<std::string>()};
  for(const auto& v:checks)
    if(!paths.insert(v["cloud"].as<std::string>()).second) throw std::invalid_argument("reused check");
  const auto start=polar || archived_long ? received : Clock::now();
  auto elapsed=[&](){return std::chrono::duration<double>(Clock::now()-start).count();};
  if(strategy!="original" && strategy!="round_robin" && strategy!="recheck" && !polar && !archived_long)
    throw std::invalid_argument("invalid search strategy");
  if(strategy!="recheck" && !archived_long && row["archived_pose"])
    throw std::invalid_argument("unexpected prior pose in a blind search");
  std::vector<loc::MatchResult> retrieved;
  bool truncated=false;
  if(strategy=="recheck" || archived_long) {
    loc::MatchResult old;
    old.success=true;old.reason="archived sensor candidate";old.T_map_lidar=decodePose(row["archived_pose"]);
    trace.candidates.push_back(old);
  } else {
    const auto gravity=row["gravity"].as<std::vector<double>>();
    if(gravity.size()!=3) throw std::invalid_argument("missing gravity");
    const std::atomic<bool> cancel{false};
    loc::Cloud cloud=loadCloud(row["cloud"].as<std::string>(),config);
    Eigen::Vector3d g(gravity[0],gravity[1],gravity[2]);
    if(polar) {
      trace.seconds=elapsed;
      loc::Cloud raw;
      if(pcl::io::loadPCDFile(row["cloud"].as<std::string>(),raw)<0) throw std::runtime_error("bad query cloud");
      auto ranking=ncd_polar::rank(bank,ncd_polar::describe(raw,g),5,8.);
      truncated=ranking.truncated;trace.capacity_truncated=truncated;
      out["retrieval_seconds"]=elapsed();
      Prepared seed_scan;
      for(const auto& place:ranking.places) {
        YAML::Node record;record["id"]=place.id;record["score"]=place.score;
        record["seed"]=encodePose(place.seed);
        if(elapsed()<config.match_timeout && (!reuse_refinement || !seed_scan))
          seed_scan=matcher.prepare(cloud,map,reuse_refinement,&refinement);
        if(elapsed()<config.match_timeout) {
          auto fit=matcher.refine(*seed_scan,place.seed,true,&refinement);
          if(fit.success && (fit.T_map_lidar.linear()*g.normalized()).dot(map.metadata().gravity.normalized()) <
                              std::cos(config.gravity_max_deg*loc::kPi/180.)) {
            fit.success=false;fit.reason="gravity mismatch";
          }
          record["fit"]=metrics(fit);
          if(fit.success) retrieved.push_back(fit);
        }
        trace.ranked_places.push_back(place.seed.translation());
        out["ranking"].push_back(record);
      }
    }
    auto found=matcher.matchTraced(cloud,map,g,cancel,nullptr,&trace);
    if(polar) {
      unsigned merged_count=0;
      for(const auto& cand:retrieved) {
        bool merged=false;
        for(auto& other:trace.candidates) {
          const auto diff=other.T_map_lidar.inverse()*cand.T_map_lidar;
          if(diff.translation().norm()<=config.verify_translation &&
             Eigen::AngleAxisd(diff.linear()).angle()<=config.verify_rotation_deg*loc::kPi/180.) {
            if(cand.rmse<other.rmse) other=cand;
            ++merged_count;merged=true;break;
          }
        }
        if(!merged) trace.candidates.push_back(cand);
      }
      out["retrieved_duplicates"]=merged_count;
      out["capacity_truncated"]=truncated;
    }
    out["search_reason"]=found.reason;
  }
  const double search_seconds=elapsed();
  if(polar && search_seconds>config.match_timeout) trace.complete=false;
  out["search_seconds"]=search_seconds;
  if(polar) out["correspondences"]=trace.correspondences;
  out["complete"]=trace.complete;
  out["budget_seconds"]=config.match_timeout;
  {
    out["target_feature_hits"]=trace.target_hits;out["target_feature_builds"]=trace.target_builds;
  }
  for(size_t j=0;j<trace.work.size();++j) {
    const auto& work=trace.work[j];
    YAML::Node w;
    w["job"]=j;w["tile"]=work.tile;w["depth"]=work.depth;w["cached"]=work.cached;
    {
      w["parent"]=work.parent;w["target_points"]=work.points;w["target_digest"]=work.point_digest;
      w["feature_work"]=work.feature_work;
    }
    w["levels"]=work.levels;w["residual"]=work.residual;
    for(int i=0;i<3;++i) {w["low"].push_back(work.low[i]);w["high"].push_back(work.high[i]);}
    out["work"].push_back(w);
  }
  for(const auto& s:trace.stages) {
    YAML::Node v;
    v["job"]=s.job;v["level"]=s.level;v["stage"]=s.name;v["seconds"]=s.elapsed;
    out["stages"].push_back(v);
  }
  const size_t required=(polar||archived_long)?4:3;
  double wait=0.;
  for(const auto& v:checks) if(v["wait_seconds"]) wait=std::max(wait,v["wait_seconds"].as<double>());
  if(polar||archived_long) {
    out["overrun_seconds"]=std::max(0.,search_seconds-config.match_timeout);
    out["observation_available_seconds"]=wait;
    if(!trace.candidates.empty() && wait>elapsed())
      std::this_thread::sleep_until(start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(wait)));
  }
  const double before_checks=elapsed();
  PreparedChecks prepared_checks;
  int survivors=0;
  for(const auto& candidate:trace.candidates) {
    auto result=metrics(candidate);
    bool passed=verify(candidate,checks,matcher,config,map,result["verification"],reuse_refinement?&prepared_checks:nullptr,&refinement);
    result["survives"]=passed && checks.size()==required;
    if(result["survives"].as<bool>()) {out["selected_pose"]=encodePose(candidate.T_map_lidar);++survivors;}
    out["hypotheses"].push_back(result);
  }
  std::string decision;
  if(polar) decision=ncd_polar::decision(trace.complete,truncated,checks.size(),survivors);
  else if(checks.size()!=required || truncated) decision="insufficient";
  else if(strategy=="recheck" || archived_long) decision=survivors?"old_candidate_survives":"old_candidate_rejected";
  else if(!trace.complete) decision="incomplete";
  else if(survivors==0) decision="rejected";
  else if(survivors>1) decision="ambiguous";
  else decision="unique";
  if(decision!="unique") out.remove("selected_pose");
  out["decision"]=decision;
  out["refinement_reuse"]=reuse_refinement;
  out["target_builds"]=refinement.target_builds;out["target_prepare_seconds"]=refinement.target_seconds;
  out["source_builds"]=refinement.source_builds;out["source_prepare_seconds"]=refinement.source_seconds;
  out["gicp_seconds"]=refinement.fit_seconds;
  out["verification_seconds"]=elapsed()-before_checks;
  out["total_compute_seconds"]=out["search_seconds"].as<double>()+out["verification_seconds"].as<double>();
  out["end_to_end_seconds"]=elapsed();
  return out;
}

YAML::Node query(const YAML::Node& row,const loc::Config& config,const loc::PriorMapManager& map) {
  YAML::Node out;
  out["offset_s"]=row["offset_s"];
  out["geometry_pass"]=false;
  if(row["reason"]) {out["reason"]=row["reason"]; return out;}
  try {
    const auto verification=row["verification"];
    const auto source=row["cloud"].as<std::string>();
    if(verification.size()!=2) throw std::invalid_argument("two verification clouds required");
    std::set<std::string> paths{source};
    std::set<int> ids;
    for(const auto& v:verification)
      if(!paths.insert(v["cloud"].as<std::string>()).second || (v["id"] && !ids.insert(v["id"].as<int>()).second))
        throw std::invalid_argument("reused verification cloud");
    const auto g=row["gravity"].as<std::vector<double>>();
    if(g.size()!=3) throw std::invalid_argument("invalid gravity");
    loc::KissRelocalizer matcher(config);
    const std::atomic<bool> cancel{false};
    const auto cloud=loadCloud(source,config);
    auto start=Clock::now();
    loc::SearchTrace trace;
    auto candidate=matcher.matchTraced(cloud,map,Eigen::Vector3d(g[0],g[1],g[2]),cancel,nullptr,
                                       map.btcPlaceCount() ? &trace : nullptr);
    out["search_seconds"]=std::chrono::duration<double>(Clock::now()-start).count();
    for(const auto& job:trace.work) {
      YAML::Node place;
      place["id"]=job.tile;
      place["score"]=job.btc_score;
      place["result"]=job.residual;
      out["btc_candidates"].push_back(place);
    }
    out["candidate"]=metrics(candidate);
    if(!candidate.success && candidate.search_complete && trace.complete && trace.candidates.size()>1) {
      out["search_reason"]=candidate.reason;
      resolveBtcAmbiguity(trace.candidates,verification,matcher,config,map,out);
      return out;
    }
    if(!candidate.success) {out["reason"]=candidate.reason; return out;}
    bool passed=verify(candidate, verification, matcher, config, map, out["verification"]);
    out["geometry_pass"]=passed;
    out["reason"]=passed?"two independent submaps verified":"independent verification failed";
  } catch(const std::exception& error) {out["reason"]=error.what();}
  return out;
}
}

int main(int argc,char** argv) {
  try {
    if(argc==4 && std::string(argv[1])=="--index") {
      preparePolar(YAML::LoadFile(argv[2]),argv[3]);return 0;
    }
    const bool profile_map=argc==4 && std::string(argv[1])=="--profile-map";
    if(argc!=3 && !profile_map) throw std::invalid_argument("usage: ncd_motion_match [--profile-map] plan.json results.yaml");
    const auto plan=YAML::LoadFile(argv[profile_map?2:1]);
    if(profile_map && plan["strategy"].as<std::string>("")!="polar")
      throw std::invalid_argument("map preparation profiling requires a frozen polar search plan");
    auto config=loadConfig(plan);
    std::vector<ncd_polar::Entry> bank;
    const auto preparation=Clock::now();
    double bank_seconds=0.;
    if(plan["strategy"] && (plan["strategy"].as<std::string>()=="polar" || plan["strategy"].as<std::string>()=="recheck_long")) {
      allowedKeys(plan,{"strategy","parameters","queries","map","calibration_id","bank","cache","reuse_refinement","residual_cache","prune_impossible"});
      auto cache=plan["cache"].as<std::string>();
      if(cache!="off" && cache!="cold" && cache!="warm") throw std::invalid_argument("invalid cache mode");
      config.descriptor_cache=cache!="off";config.prewarm_descriptor_cache=cache=="warm";
      if(plan["strategy"].as<std::string>()=="polar") {
        const auto start=Clock::now();
        bank=loadBank(plan["bank"].as<std::string>());
        bank_seconds=std::chrono::duration<double>(Clock::now()-start).count();
      }
    }
    auto map=loc::PriorMapManager::load(config);
    const double preparation_seconds=std::chrono::duration<double>(Clock::now()-preparation).count();
    YAML::Node results(YAML::NodeType::Sequence);
    const auto& timing=map->rootPreparation();
    YAML::Node profile;
    profile["cache"]=plan["cache"].as<std::string>("off");
    profile["map_preparation_seconds"]=preparation_seconds;
    profile["bank_load_seconds"]=bank_seconds;
    profile["root_extraction_seconds"]=timing.extraction_seconds;
    profile["root_prewarm_seconds"]=timing.prewarm_seconds;
    profile["root_levels"]=timing.levels;
    profile["root_indexes_built"]=timing.indexes_built;
    if(profile_map) results=profile;
    else for(const auto& row:plan["queries"]) {
      if(plan["strategy"]) {
        auto result=studyQuery(row,config,*map,plan["strategy"].as<std::string>(),bank,plan["reuse_refinement"].as<bool>(true),
                               plan["residual_cache"].as<bool>(false),plan["prune_impossible"].as<bool>(false));
        result["map_preparation_seconds"]=preparation_seconds;
        result["map_preparation"]=profile;
        rusage usage{};
        if(getrusage(RUSAGE_SELF,&usage)==0) result["process_peak_rss_kib"]=usage.ru_maxrss;
        results.push_back(result);
      }
      else results.push_back(query(row,config,*map));
    }
    YAML::Emitter emitter;
    emitter.SetDoublePrecision(17);
    emitter<<results;
    std::ofstream output(argv[profile_map?3:2]);
    output<<emitter.c_str()<<'\n';
    output.close();
    if(!output) throw std::runtime_error("could not write match results");
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<'\n'; return 2;}
}
