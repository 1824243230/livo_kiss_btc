// SPDX-License-Identifier: GPL-2.0-only
#include "ncd_search_trace.h"
#include <pcl/common/common.h>
#include "gicp_target_search.h"
#include "residual_feature_cache.h"
#include <kiss_matcher/KISSMatcher.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <tbb/global_control.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <numeric>
#include <map>
#include <sstream>

namespace sa_localization {
namespace {
Points points(const Cloud& cloud) {
  Points result;
  result.reserve(cloud.size());
  for (const auto& p : cloud) result.push_back(p.getVector3fMap());
  return result;
}
bool betterMatch(const MatchResult& a,const MatchResult& b) {
  return a.overlap > b.overlap || (a.overlap == b.overlap && a.rmse < b.rmse);
}
bool observable(const Eigen::Matrix<double,6,6>& h, double scale, double threshold) {
  Eigen::Matrix<double,6,6> d = Eigen::Matrix<double,6,6>::Identity();
  d.topLeftCorner<3,3>() /= std::max(1.0, scale);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eig(d * h * d);
  return eig.info() == Eigen::Success && eig.eigenvalues().allFinite() &&
    eig.eigenvalues()[5] > 1e-9 && eig.eigenvalues()[0] / eig.eigenvalues()[5] >= threshold;
}
// A target containing separated clusters may have aliased descriptors even before
// the first footprint can be recovered. Search both sides of an actual empty
// spatial interval. This optional fallback never prunes a planned scale.
std::pair<Cloud::Ptr, Cloud::Ptr> splitSeparatedTarget(const Cloud& target, const Config& config) {
  const size_t minimum=static_cast<size_t>(config.min_query_points);
  if(target.size()<2*minimum) return {};
  double largest=std::max(config.correspondence_distance,2*config.kiss_resolution);
  int axis=-1;
  float cut=0;
  std::vector<float> sorted(target.size());
  for(int dim=0;dim<2;++dim) {
    std::transform(target.begin(),target.end(),sorted.begin(),[dim](const auto& p){return p.data[dim];});
    std::sort(sorted.begin(),sorted.end());
    for(size_t i=minimum;i<=sorted.size()-minimum;++i) {
      const double gap=sorted[i]-sorted[i-1];
      if(gap>largest) {largest=gap;axis=dim;cut=(sorted[i]+sorted[i-1])*.5f;}
    }
  }
  if(axis<0) return {};
  Cloud::Ptr first(new Cloud), second(new Cloud);
  for(const auto& p:target) (p.data[axis]<cut?first:second)->push_back(p);
  return {first,second};
}
} // namespace
namespace detail {
struct RefinementTarget {
  const double resolution;
  const int threads;
  Cloud::ConstPtr cloud;
  small_gicp::PointCloud::Ptr points;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
  pcl::KdTreeFLANN<pcl::PointXYZ> validation;
  RefinementTarget(const Config& cfg,Cloud::ConstPtr map)
      :resolution(cfg.fine_resolution),threads(cfg.threads),cloud(std::move(map)) {
    if(cloud->empty()) return;
    auto data=small_gicp::preprocess_points(sa_localization::points(*cloud),resolution,10,threads);
    points=data.first;tree=data.second;validation.setInputCloud(cloud);
  }
};
}
struct PreparedRefinement {
  Cloud source;
  small_gicp::PointCloud::Ptr source_points;
  std::shared_ptr<const detail::RefinementTarget> target;
  PreparedRefinement(const Config& cfg,const Cloud& input,std::shared_ptr<const detail::RefinementTarget> t)
    :source(filteredCloud(input,cfg.fine_resolution)),target(std::move(t)) {
    if(!source.empty())
      source_points=small_gicp::preprocess_points(points(source),cfg.fine_resolution,10,cfg.threads).first;
  }
};
namespace {
using Clock=std::chrono::steady_clock;
double secondsSince(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now()-start).count();
}
MatchResult refinePrepared(const Config& config_,const PreparedRefinement& context,
                           const Eigen::Isometry3d& guess,bool check_observability) {
  MatchResult out;
  out.reason = "insufficient point support";
  if (!validTransform(guess)) { out.reason = "invalid initial transform"; return out; }
  const Cloud& source=context.source;
  const Cloud& target=*context.target->cloud;
  if (source.size() < size_t(config_.min_query_points) || target.size() < size_t(config_.min_query_points)) return out;
  const double max_distance = std::max(1.0, config_.correspondence_distance * 2);
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> registration;
  registration.reduction.num_threads = config_.threads;
  registration.optimizer.max_iterations = 40;
  registration.rejector.max_dist_sq = max_distance * max_distance;
  const detail::GicpTargetSearch search(*context.target->tree, registration.rejector.max_dist_sq);
  const auto fit = registration.align(*context.target->points, *context.source_points, search, guess);
  out.T_map_lidar = fit.T_target_source;
  if (!fit.converged || !validTransform(out.T_map_lidar)) { out.reason = "GICP did not converge"; return out; }
  const auto& tree=context.target->validation;
  double squared_error = 0, scale2 = 0;
  Eigen::Matrix<double,6,6> plane_information = Eigen::Matrix<double,6,6>::Zero();
  std::vector<int> indices(12);
  std::vector<float> distances(12);
  for (const auto& point : source) {
    const Eigen::Vector3d p_source = point.getVector3fMap().cast<double>();
    const Eigen::Vector3d rotated = out.T_map_lidar.linear() * p_source;
    const Eigen::Vector3d p = rotated + out.T_map_lidar.translation();
    pcl::PointXYZ query(p.x(), p.y(), p.z());
    const int n = tree.nearestKSearch(query, 12, indices, distances);
    if (n == 0 || distances[0] > config_.correspondence_distance * config_.correspondence_distance) continue;
    ++out.inliers;
    squared_error += distances[0];
    scale2 += p_source.squaredNorm();
    if (check_observability && n >= 6) {
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (int j=0;j<n;++j) mean += target[indices[j]].getVector3fMap().cast<double>();
      mean /= n;
      Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
      for (int j=0;j<n;++j) {
        const Eigen::Vector3d d = target[indices[j]].getVector3fMap().cast<double>() - mean;
        covariance += d * d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
      if (eig.info() != Eigen::Success || eig.eigenvalues().sum() < 1e-9 ||
          eig.eigenvalues()[0] > 0.1 * eig.eigenvalues().sum()) continue;
      const Eigen::Vector3d normal = eig.eigenvectors().col(0);
      Eigen::Matrix<double,6,1> jacobian;
      jacobian << rotated.cross(normal), normal;
      plane_information += jacobian * jacobian.transpose();
    }
  }
  out.overlap = double(out.inliers) / source.size();
  out.rmse = out.inliers ? std::sqrt(squared_error / out.inliers) : std::numeric_limits<double>::infinity();
  if (out.inliers < config_.min_inliers || out.overlap < config_.overlap_min || out.rmse > config_.rmse_max) {
    out.reason = "independent geometric validation failed";
    return out;
  }
  const double scale = std::sqrt(scale2 / std::max(out.inliers, 1));
  if (check_observability && (!observable(fit.H, scale, config_.observability_ratio) ||
      !observable(plane_information, scale, config_.observability_ratio))) {
    out.reason = "geometrically unobservable pose";
    return out;
  }
  out.success = true;
  out.reason = "verified";
  return out;
}
}

MatchResult KissRelocalizer::refine(const Cloud& input,const Cloud& target,
                                   const Eigen::Isometry3d& guess,bool check_observability) const {
  if(!validTransform(guess)) {MatchResult out;out.reason="invalid initial transform";return out;}
  if(input.empty() || target.empty()) {MatchResult r;r.reason="insufficient point support";return r;}
  PreparedRefinement context(config_,input,std::make_shared<detail::RefinementTarget>(config_,target.makeShared()));
  return refinePrepared(config_,context,guess,check_observability);
}

std::shared_ptr<const PreparedRefinement> KissRelocalizer::prepare(const Cloud& input,const PriorMapManager& map,
    bool reuse_target,RefinementStats* stats) const {
  const auto start=Clock::now();
  std::shared_ptr<const detail::RefinementTarget> target;
  bool built=false;
  if(reuse_target) {
    std::lock_guard<std::mutex> lock(map.refinement_mutex_);
    auto& slot=map.refinement_target_;
    if(!slot || slot->resolution!=config_.fine_resolution || slot->threads!=config_.threads) {
      slot=std::make_shared<detail::RefinementTarget>(config_,map.cloud_);built=true;
    }
    target=slot;
  } else {target=std::make_shared<detail::RefinementTarget>(config_,map.cloud_);built=true;}
  const auto source_start=Clock::now();
  auto prepared=std::make_shared<PreparedRefinement>(config_,input,std::move(target));
  if(stats) {
    stats->target_builds+=built; ++stats->source_builds;
    stats->target_seconds+=std::chrono::duration<double>(source_start-start).count();
    stats->source_seconds+=secondsSince(source_start);
  }
  return prepared;
}

MatchResult KissRelocalizer::refine(const PreparedRefinement& context,const Eigen::Isometry3d& guess,
    bool check_observability,RefinementStats* stats) const {
  if(context.target->resolution!=config_.fine_resolution || context.target->threads!=config_.threads)
    throw std::invalid_argument("incompatible refinement context");
  const auto start=Clock::now();
  auto fit=refinePrepared(config_,context,guess,check_observability);
  if(stats) stats->fit_seconds+=secondsSince(start);
  return fit;
}

bool KissRelocalizer::stationaryTransform(const Cloud& source, const Cloud& anchor,
                                         Eigen::Isometry3d& transform) const {
  auto fit = refine(source, anchor, Eigen::Isometry3d::Identity());
  transform = fit.T_map_lidar;
  return fit.success && transform.translation().norm() <= config_.stationary_translation &&
    rotationDistance(Eigen::Matrix3d::Identity(), transform.linear()) <= config_.stationary_rotation_deg * kPi / 180.;
}

MatchResult KissRelocalizer::match(const Cloud& source, const PriorMapManager& map,
                                  const Eigen::Vector3d& gravity_lidar, const std::atomic<bool>& cancel,
                                  const Eigen::Vector3d* hint) const {
  return matchTraced(source,map,gravity_lidar,cancel,hint,nullptr);
}

MatchResult KissRelocalizer::matchTraced(const Cloud& source, const PriorMapManager& map,
    const Eigen::Vector3d& gravity_lidar, const std::atomic<bool>& cancel,
    const Eigen::Vector3d* hint, SearchTrace* trace) const {
  SearchPlan plan;
  if(trace) plan=static_cast<const SearchPlan&>(*trace);
  return matchPlanned(source,map,gravity_lidar,cancel,hint,plan,trace);
}

MatchResult KissRelocalizer::matchPlanned(const Cloud& source,const PriorMapManager& map,
    const Eigen::Vector3d& gravity_lidar,const std::atomic<bool>& cancel,const Eigen::Vector3d* hint,
    const SearchPlan& plan,SearchTrace* trace) const {
  if(trace) {
    trace->target_hits=trace->target_builds=0;
    trace->complete=false;trace->candidates.clear();trace->work.clear();
    trace->stages.clear();trace->correspondences.clear();
  }
  MatchResult failure;
  failure.reason = "no acceptable global candidate";
  const auto start = std::chrono::steady_clock::now();
  auto elapsed = [&]() { return plan.seconds ? plan.seconds() :
      std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(); };
  auto expired = [&]() { return cancel.load() || elapsed() >= config_.match_timeout; };
  auto stage=[&](int job,int level,const std::string& name) {
    if(trace) trace->stages.push_back({job,level,name,elapsed()});
  };
  stage(-1,-1,"source_features");
  tbb::global_control thread_limit(tbb::global_control::max_allowed_parallelism, config_.threads);
  std::vector<std::pair<double,detail::FeatureSet>> source_pyramid;
  for(double factor:detail::feature_scales) {
    if(expired()) {failure.reason="global search cancelled or timed out";return failure;}
    const double resolution=config_.kiss_resolution*factor;
    source_pyramid.emplace_back(resolution,detail::extractFeatures(source,resolution,config_.min_query_points,config_.descriptor_cache));
  }
  const size_t source_count=source_pyramid.front().second.input_points;
  if (source_count < size_t(config_.min_query_points)) { failure.reason = "insufficient query points"; return failure; }
  // Prepare on first use so a query without a viable seed does no GICP work.
  std::shared_ptr<const PreparedRefinement> refinement;
  std::vector<size_t> order(map.tiles().size());
  std::iota(order.begin(), order.end(), 0);
  if(!plan.ranked_places.empty()) {
    std::vector<Eigen::Vector3d> centers;
    for(const auto& tile:map.tiles()) {
      Eigen::Vector3d sum=Eigen::Vector3d::Zero();
      for(const auto& point:*tile) sum+=point.getVector3fMap().cast<double>();
      centers.push_back(sum/tile->size());
    }
    // Give each separated place its closest remaining tile in rank order.
    auto first=order.begin();
    for(const auto& place:plan.ranked_places) {
      if(first==order.end()) break;
      auto closest=std::min_element(first,order.end(),[&](size_t a,size_t b){
        return (centers[a]-place).squaredNorm()<(centers[b]-place).squaredNorm();
      });
      std::rotate(first,closest,closest+1);
      ++first;
    }
  } else if (hint) std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    auto center = [&](size_t i) {
      Eigen::Vector3d c = Eigen::Vector3d::Zero();
      for (const auto& p : *map.tiles()[i]) c += p.getVector3fMap().cast<double>();
      return Eigen::Vector3d(c / map.tiles()[i]->size());
    };
    return (center(a)-*hint).squaredNorm() < (center(b)-*hint).squaredNorm();
  });
  std::vector<MatchResult> candidates;
  std::map<std::pair<int,size_t>,std::unique_ptr<kiss_matcher::ROBINMatching::DescriptorIndex>> cold_map_indexes;
  size_t correspondence_candidates=0, solved_candidates=0, gravity_candidates=0;
  size_t best_correspondences=0, best_solver_inliers=0, best_inliers=0;
  double best_overlap=0;
  std::string last_refinement_failure;
  std::shared_ptr<detail::ResidualFeatureCache> residual_cache;
  if(plan.residual_cache && plan.query_local_residual)
    residual_cache=std::make_shared<detail::ResidualFeatureCache>();
  else if(plan.residual_cache) {
    std::lock_guard<std::mutex> lock(map.refinement_mutex_);
    if(!map.residual_features_) map.residual_features_=std::make_shared<detail::ResidualFeatureCache>();
    residual_cache=map.residual_features_;
  }
  struct Search {
    Cloud::ConstPtr target;
    int depth, cached_index, tile;
    uint64_t digest;
    size_t levels_done=0;
    MatchResult best;
    bool local_fallback=false;
  };
  std::vector<Search> searches;
  using Work=std::pair<size_t,size_t>;
  std::deque<Work> queue;
  const size_t levels=source_pyramid.size();
  auto add=[&](Cloud::ConstPtr cloud,int depth,int cached,int tile,int parent=-1,bool local_fallback=false) {
    const uint64_t digest=(trace || plan.residual_cache) ? detail::ResidualFeatureCache::digest(*cloud) : 0;
    searches.push_back({cloud,depth,cached,tile,digest,0,{},local_fallback});
    if(trace) {
      pcl::PointXYZ low,high;
      pcl::getMinMax3D(*cloud,low,high);
      trace->work.push_back({tile,depth,cached>=0 && bool(map.feature_index_) &&
          map.feature_index_->resolution==config_.kiss_resolution,
          std::vector<std::string>(levels,"unvisited"), low.getVector3fMap().cast<double>(),
          high.getVector3fMap().cast<double>(),"pending"});
      auto& entry=trace->work.back();
      entry.parent=parent;entry.points=cloud->size();entry.point_digest=digest;
      entry.feature_work.resize(levels);
    }
  };
  for(size_t index:order) add(map.tiles()[index],0,int(index),int(index));
  const bool round_robin=plan.round_robin;
  for(size_t j=0;j<searches.size();++j)
    for(size_t l=0;l<(round_robin?1:levels);++l) queue.emplace_back(j,l);
  auto timed_out=[&]() {
    failure.reason="global search cancelled or timed out";
    if(trace) trace->candidates=candidates;
    return failure;
  };
  std::string incomplete=plan.capacity_truncated?"candidate capacity truncated":"";
  while(!queue.empty()) {
    const auto [job,level]=queue.front(); queue.pop_front();
    if(expired()) return timed_out();
    auto& search=searches[job];
    const auto tile=search.target;
    const int depth=search.depth;
    auto evaluate=[&]() -> std::string {
    if(plan.prune_impossible && provenInsufficientTarget(tile->size(),config_.min_query_points)) {
      if(trace) trace->work[job].feature_work[level]="proof:raw_count="+std::to_string(tile->size())+
              "<minimum="+std::to_string(config_.min_query_points)+";reachable_seeds=0";
      return "insufficient points";
    }
    stage(job,level,"target_features");
    const double resolution=source_pyramid[level].first;
    const auto& source_features=source_pyramid[level].second;
    detail::FeatureSet uncached;
    std::shared_ptr<const detail::FeatureSet> shared;
    const detail::FeatureSet* target_features;
    if(search.local_fallback) {
      uncached=detail::localTargetFeatures(map.feature_index_->local_targets.front(),resolution,
                                           config_.min_query_points,config_.descriptor_cache);
      target_features=&uncached;
    } else if(searches[job].cached_index>=0 && map.feature_index_ && map.feature_index_->resolution==config_.kiss_resolution)
      target_features=&map.feature_index_->tiles[searches[job].cached_index][level];
    else if(residual_cache && depth>0) {
      uint64_t physical=0;bool hit=false;
      shared=residual_cache->get(tile,search.digest,level,resolution,config_,expired,physical,hit);
      if(!shared) return "timeout";
      target_features=shared.get();
      if(trace) {
        if(hit) ++trace->target_hits; else ++trace->target_builds;
        trace->work[job].feature_work[level]=(hit?"reuse:":"build:")+std::to_string(physical);
      }
    } else {
      if(trace && depth>0) {
        ++trace->target_builds;
        trace->work[job].feature_work[level]="independent:"+std::to_string(trace->target_builds);
      }
      uncached=detail::extractFeatures(*tile,resolution,config_.min_query_points,config_.descriptor_cache);target_features=&uncached;
    }
    if(source_features.input_points<size_t(config_.min_query_points) || target_features->input_points<size_t(config_.min_query_points)) return "insufficient points";
    kiss_matcher::KISSMatcherConfig matcher_config{float(resolution)};
    // Both the query and map tile have already been voxelized at this scale.
    matcher_config.use_voxel_sampling_=false;
    kiss_matcher::ROBINMatching matching(matcher_config.robin_noise_bound_,matcher_config.num_max_corr_,matcher_config.tuple_scale_);
    if(expired()) return "timeout";
    stage(job,level,"correspondences");
    const kiss_matcher::ROBINMatching::DescriptorIndex* target_index=nullptr;
    if (config_.descriptor_cache && !target_features->descriptors.empty()) {
      if (!config_.prewarm_descriptor_cache && searches[job].cached_index>=0 && target_features!=&uncached) {
        // Every cold query starts with a fresh map-tree cache while retaining the same map features.
        auto& slot=cold_map_indexes[{searches[job].cached_index,level}];
        if(!slot) slot=std::make_unique<kiss_matcher::ROBINMatching::DescriptorIndex>(target_features->descriptors);
        target_index=slot.get();
      } else target_index=target_features->index();
    }
    if(expired()) return "timeout";
    const auto& matched=matching.establishWithIndexes(source_features.keypoints,target_features->keypoints,
        source_features.descriptors,target_features->descriptors,matcher_config.robin_mode_,matcher_config.tuple_scale_,matcher_config.use_ratio_test_,config_.descriptor_cache ? source_features.index() : nullptr,target_index);
    if(trace && trace->record_correspondences) {
      // Bind correspondence indices and descriptor distances to this exact feature pair.
      uint64_t sum=1469598103934665603ULL;
      auto fold=[&](uint64_t word){sum^=word;sum*=1099511628211ULL;};
      auto digest=[&](const auto& pairs) {
        fold(pairs.size());
        for(const auto& ids:pairs) {
          fold(ids.first);fold(ids.second);
          const double d=(source_features.descriptors.at(ids.first)-target_features->descriptors.at(ids.second)).squaredNorm();
          fold(static_cast<uint64_t>(std::llround(d*1000000.)));
        }
      };
      digest(matching.getCrossCheckedCorrespondences());digest(matched);
      trace->correspondences.push_back(std::to_string(job)+":"+std::to_string(level)+":"+std::to_string(sum));
    }
    best_correspondences=std::max(best_correspondences,matched.size());
    if (matched.size() < 3) return "insufficient correspondences";
    ++correspondence_candidates;
    Eigen::Matrix<double,3,Eigen::Dynamic> s(3,matched.size()),t(3,matched.size());
    for(size_t i=0;i<matched.size();++i) {
      s.col(i)=source_features.keypoints[matched[i].first].cast<double>();
      t.col(i)=target_features->keypoints[matched[i].second].cast<double>();
    }
    if(expired()) return "timeout";
    stage(job,level,"coarse_solve");
    kiss_matcher::KISSMatcher matcher(matcher_config);
    const auto solution = matcher.solve(s,t);
    best_solver_inliers=std::max(best_solver_inliers,matcher.getNumFinalInliers());
    if (!solution.valid || matcher.getNumFinalInliers() < 3) return "invalid coarse solution";
    ++solved_candidates;
    Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
    guess.linear() = solution.rotation;
    guess.translation() = solution.translation;
    if (!validTransform(guess) || !gravity_lidar.allFinite() || gravity_lidar.norm() < 1e-6) return "invalid pose or gravity";
    std::vector<Eigen::Vector3d> support;
    for(Eigen::Index i=0;i<s.cols();++i)
      if((guess*s.col(i)-t.col(i)).norm()<=config_.correspondence_distance) support.push_back(s.col(i));
    if(support.size()<3) return "insufficient coarse support";
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(const auto& p:support) mean+=p;
    mean/=support.size();Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
    for(const auto& p:support) {const Eigen::Vector3d d=p-mean;covariance+=d*d.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(covariance);
    if(spectrum.info()!=Eigen::Success || spectrum.eigenvalues()[1]<=1e-8*std::max(1.,spectrum.eigenvalues()[2])) return "degenerate coarse support";
    // The feature pose is only an initialization. Apply the unchanged gravity
    // gate to the refined pose, so a recoverable coarse tilt is not rejected.
    if(expired()) return "timeout";
    if(!plan.reuse_refinement || !refinement) {
      stage(job,level,"prepare_refinement");
      refinement=prepare(source,map,plan.reuse_refinement,plan.refinement_stats);
    }
    if(expired()) return "timeout";
    stage(job,level,"gicp");
    auto candidate = refine(*refinement,guess,true,plan.refinement_stats);
    best_inliers=std::max(best_inliers,size_t(candidate.inliers));
    best_overlap=std::max(best_overlap,candidate.overlap);
    if (!candidate.success) { last_refinement_failure=candidate.reason; return candidate.reason; }
    stage(job,level,"gravity");
    const double final_alignment = std::max(-1.0, std::min(1.0,
      (candidate.T_map_lidar.linear()*gravity_lidar.normalized()).dot(map.metadata().gravity.normalized())));
    if (std::acos(final_alignment) > config_.gravity_max_deg * kPi / 180.) return "gravity mismatch";
    ++gravity_candidates;
    stage(job,level,"deduplicate");
    const size_t previous_count=candidates.size();
    const size_t index=retainGlobalCandidate(candidates,candidate,config_);
    if(trace) stage(job,level,(index<previous_count ? "duplicate:" : "new candidate:")+std::to_string(index));
    auto& best=search.best;
    if(!best.success || betterMatch(candidate,best)) best=candidate;
    return "accepted";
    };
    const auto reason=evaluate();
    if(trace) stage(job,level,"result:"+reason);
    if(trace) trace->work[job].levels[level]="completed";
    stage(job,level,"end");
    if(expired()) {
      if(trace) trace->work[job].levels[level]="timeout";
      return timed_out();
    }
    ++search.levels_done;
    if(round_robin && level==0 && depth==0 && !search.local_fallback) {
      // Schedule supported blocks first, after the first pass over all tiles.
      if(queue.empty() || queue.front().second!=0) {
        for(bool supported:{true,false})
          for(size_t j=0;j<order.size();++j) if(searches[j].best.success==supported)
            for(size_t l=1;l<levels;++l) queue.emplace_back(j,l);
      }
    }
    if(search.levels_done<levels) continue;
    if(!search.best.success) {
      if(depth==0 && !search.local_fallback && map.feature_index_->local_targets.size()==1) {
        // The original grid has no seed. Retry in the map's intrinsic origin
        // before declaring even a single distant, fully observed place absent.
        if(trace) trace->work[job].residual="local-coordinate search enqueued";
        const size_t child=searches.size();
        add(tile,0,-1,search.tile,int(job),true);
        for(size_t l=0;l<levels;++l) queue.emplace_back(child,l);
        continue;
      }
      if(trace) trace->work[job].residual="no footprint";
      if(round_robin) {
        const int parent_tile=search.tile;
        const auto parts=splitSeparatedTarget(*tile,config_);
        if(parts.first) {
          if(depth>=plan.max_residual_depth) {
            if(trace) trace->work[job].residual="depth limit";
            incomplete="residual depth limit";
          } else {
            if(trace) trace->work[job].residual="separated components enqueued";
            for(const auto& part:{parts.first,parts.second}) {
              const size_t child=searches.size();
              add(part,depth+1,-1,parent_tile,int(job));
              for(size_t l=0;l<levels;++l) queue.emplace_back(child,l);
            }
          }
        }
      }
      continue;
    }
    const auto candidate=search.best;
    stage(job,level,"mask_footprint");
    // A small map can contain two identical rooms inside a single tile. Search
    // again after masking the accepted footprint, rather than treating one
    // solver output as proof that the global pose is unique.
    Cloud::Ptr aligned(new Cloud);
    pcl::transformPointCloud(source,*aligned,candidate.T_map_lidar.matrix().cast<float>());
    pcl::KdTreeFLANN<pcl::PointXYZ> footprint;
    footprint.setInputCloud(aligned);
    Cloud::Ptr remaining(new Cloud);
    std::vector<int> nearest(1);std::vector<float> squared_distance(1);
    const double mask_distance=std::max(config_.correspondence_distance,config_.kiss_resolution*2);
    for(const auto& point:*tile)
      if(footprint.nearestKSearch(point,1,nearest,squared_distance)==0 || squared_distance[0]>mask_distance*mask_distance)
        remaining->push_back(point);
    const auto coverage=residualCoverage(remaining->size(),tile->size()-remaining->size(),
                                         config_.min_query_points,std::max(size_t(config_.min_inliers),plan.min_masked_points));
    if(coverage==ResidualCoverage::Search) {
      if(depth>=plan.max_residual_depth) {
        if(trace) {trace->work[job].residual="depth limit";trace->candidates=candidates;}
        failure.reason="too many global hypotheses to establish uniqueness";return failure;
      }
      if(trace) trace->work[job].residual="enqueued";
      const auto child=searches.size();
      add(remaining,depth+1,-1,search.tile,int(job));
      for(size_t l=0;l<levels;++l) queue.emplace_back(child,l);
    } else {
      const bool unresolved=coverage==ResidualCoverage::Unresolved;
      if(trace) trace->work[job].residual=unresolved?"footprint not established":"insufficient remaining points";
      if(unresolved) incomplete="footprint not established";
    }
  }
  if (expired()) return timed_out();
  if(trace) { trace->complete=incomplete.empty(); trace->candidates=candidates; stage(-1,-1,"finish"); }
  if (!incomplete.empty()) {failure.reason="incomplete global search: "+incomplete;return failure;}
  if (candidates.empty()) {
    std::ostringstream reason;
    reason<<failure.reason<<": tiles="<<searches.size()<<", query="<<source_count
      <<", best_correspondences="<<best_correspondences<<", correspondence_candidates="<<correspondence_candidates
      <<", solved="<<solved_candidates<<", gravity_pass="<<gravity_candidates
      <<", best_solver_inliers="<<best_solver_inliers
      <<", best_inliers="<<best_inliers<<", best_overlap="<<best_overlap;
    if(!last_refinement_failure.empty()) reason<<", refinement="<<last_refinement_failure;
    failure.reason=reason.str();return failure;
  }
  return selectGlobalCandidate(std::move(candidates),config_);
}

size_t retainGlobalCandidate(std::vector<MatchResult>& candidates,const MatchResult& candidate,const Config& config) {
  for (size_t i=0;i<candidates.size();++i) {
    auto& existing=candidates[i];
    if ((existing.T_map_lidar.translation()-candidate.T_map_lidar.translation()).norm() <= config.verify_translation &&
        rotationDistance(existing.T_map_lidar.linear(),candidate.T_map_lidar.linear()) <= config.verify_rotation_deg*kPi/180.) {
      if (betterMatch(candidate,existing)) existing=candidate;
      return i;
    }
  }
  candidates.push_back(candidate);
  return candidates.size()-1;
}

MatchResult selectGlobalCandidate(std::vector<MatchResult> candidates,const Config& config_) {
  MatchResult failure;
  if(candidates.empty()) {failure.reason="no acceptable global candidate";return failure;}
  std::sort(candidates.begin(),candidates.end(),betterMatch);
  for (size_t i=1;i<candidates.size();++i)
    if (std::abs(candidates[0].overlap-candidates[i].overlap) < config_.ambiguity_overlap &&
        std::abs(candidates[0].rmse-candidates[i].rmse) < config_.ambiguity_rmse) {
      failure.reason = "ambiguous global candidates";
      return failure;
    }
  return candidates.front();
}
} // namespace sa_localization
