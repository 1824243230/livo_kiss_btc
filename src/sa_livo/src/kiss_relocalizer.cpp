// SPDX-License-Identifier: GPL-2.0-only
#include "ncd_search_trace.h"
#include "btc_place_index.h"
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
#include <condition_variable>
#include <thread>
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
MatchResult selectAndTrace(std::vector<MatchResult>,const Config&,SearchTrace*);
using Pairs=std::vector<std::pair<int,int>>;
// Preserve ROBIN's consensus and every disjoint rigid set with six or
// more reciprocal matches. Partition on the original tile:
// neither the first rotation nor its footprint has removed any points.
std::vector<Pairs> compatibleSets(const Pairs& primary,const Pairs& reciprocal,
                                  const Points& source,const Points& target,double tolerance,size_t& rejected) {
  std::vector<Pairs> groups;
  for(auto pair:reciprocal) {
    const auto compatible=[&](const auto& other) {
      const double ds=(source[pair.first]-source[other.first]).norm();
      const double dt=(target[pair.second]-target[other.second]).norm();
      return std::abs(ds-dt)<=tolerance;
    };
    auto group=std::find_if(groups.begin(),groups.end(),[&](const auto& set){
      return std::all_of(set.begin(),set.end(),compatible);
    });
    if(group==groups.end()) groups.push_back({pair});
    else group->push_back(pair);
  }
  std::stable_sort(groups.begin(),groups.end(),[](const auto& a,const auto& b){return a.size()>b.size();});
  std::vector<Pairs> result{primary};
  for(const auto& set:groups) {
    if(set.size()<6) {++rejected;continue;}
    if(set!=primary) result.push_back(set);
  }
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
  std::unique_ptr<TargetLayout> layout;
  RefinementTarget(const Config& cfg,Cloud::ConstPtr map,bool fixed=false)
      :resolution(cfg.fine_resolution),threads(cfg.threads),cloud(std::move(map)) {
    if(cloud->empty()) return;
    auto data=small_gicp::preprocess_points(sa_localization::points(*cloud),resolution,10,threads);
    points=data.first;tree=data.second;validation.setInputCloud(cloud);
    if(fixed)layout=std::make_unique<TargetLayout>(tree->kdtree);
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
  const detail::GicpTargetSearch search(*context.target->tree, registration.rejector.max_dist_sq,context.target->layout.get());
  const auto fit = registration.align(*context.target->points, *context.source_points, search, guess);
  out.T_map_lidar = fit.T_target_source;
  if (!fit.converged || !validTransform(out.T_map_lidar)) { out.reason = "GICP did not converge"; return out; }
  const auto& tree=context.target->validation;
  double squared_error = 0, scale2 = 0;
  Eigen::Matrix<double,6,6> plane_information = Eigen::Matrix<double,6,6>::Zero();
  struct Sample {
    double distance=-1.;
    Eigen::Vector3d rotated;
    Eigen::Vector3d normal=Eigen::Vector3d::Zero();
  };
  auto inspect=[&](size_t i,std::vector<int>& indices,std::vector<float>& distances) {
    Sample sample;
    sample.rotated=out.T_map_lidar.linear()*source[i].getVector3fMap().cast<double>();
    const Eigen::Vector3d p=sample.rotated+out.T_map_lidar.translation();
    const int n=tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),12,indices,distances);
    if(n==0 || distances[0]>config_.correspondence_distance*config_.correspondence_distance)return sample;
    sample.distance=distances[0];
    if(!check_observability || n<6)return sample;
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(int j=0;j<n;++j)mean+=target[indices[j]].getVector3fMap().cast<double>();
    mean/=n;
    Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
    for(int j=0;j<n;++j) {
      const Eigen::Vector3d d=target[indices[j]].getVector3fMap().cast<double>()-mean;
      covariance+=d*d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if(eig.info()!=Eigen::Success || eig.eigenvalues().sum()<1e-9 ||
       eig.eigenvalues()[0]>.1*eig.eigenvalues().sum())return sample;
    sample.normal=eig.eigenvectors().col(0);
    return sample;
  };
  auto accumulate=[&](size_t i,const Sample& sample) {
    if(sample.distance<0.)return;
    ++out.inliers;
    squared_error+=sample.distance;
    scale2+=source[i].getVector3fMap().cast<double>().squaredNorm();
    if(sample.normal.isZero(0.))return;
    Eigen::Matrix<double,6,1> jacobian;
    jacobian<<sample.rotated.cross(sample.normal),sample.normal;
    plane_information+=jacobian*jacobian.transpose();
  };
  if(context.target->layout && config_.threads>1) {
    // The fixed target is immutable. Parallelise independent 12-neighbour
    // plane fits but sum in input order for the original gates and covariance.
    std::vector<Sample> samples(source.size());
#pragma omp parallel num_threads(config_.threads)
    {
      std::vector<int> indices(12);
      std::vector<float> distances(12);
#pragma omp for schedule(static)
      for(size_t i=0;i<source.size();++i)samples[i]=inspect(i,indices,distances);
    }
    for(size_t i=0;i<samples.size();++i)accumulate(i,samples[i]);
  } else {
    std::vector<int> indices(12);
    std::vector<float> distances(12);
    for(size_t i=0;i<source.size();++i)accumulate(i,inspect(i,indices,distances));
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
  if (check_observability && config_.multi_hypothesis_en) {
    // Use the independently measured plane Jacobians (map axes at the LiDAR
    // centre). Solver damping must not add information along weak directions.
    const auto factor=plane_information.ldlt();
    if(factor.info()!=Eigen::Success || !factor.isPositive()) {
      out.reason="invalid geometric information";return out;
    }
    const double sigma=std::max(config_.map_sigma,out.rmse);
    out.covariance=factor.solve(Eigen::Matrix<double,6,6>::Identity())*(sigma*sigma);
    out.covariance=.5*(out.covariance+out.covariance.transpose()).eval();
    if(!out.covariance.allFinite() || out.covariance.diagonal().minCoeff()<=0.) {
      out.reason="invalid geometric covariance";return out;
    }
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
      slot=std::make_shared<detail::RefinementTarget>(config_,map.cloud_,true);built=true;
    }
    target=slot;
  } else {target=std::make_shared<detail::RefinementTarget>(config_,map.cloud_,true);built=true;}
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
    const SearchPlan& requested,SearchTrace* trace) const {
  if(trace) {
    trace->target_hits=trace->target_builds=0;
    trace->complete=false;trace->candidates.clear();trace->work.clear();
    trace->stages.clear();trace->correspondences.clear();trace->proposals.clear();
  }
  std::shared_ptr<const PreparedRefinement> refinement;
  if(config_.gravity_search && !config_.multi_hypothesis_en)
    return matchGravity(source,map,gravity_lidar,cancel,requested,trace,refinement);
  SearchPlan plan=requested;
  MatchResult failure;
  failure.reason = "no acceptable global candidate";
  const auto start = std::chrono::steady_clock::now();
  auto elapsed = [&]() { return plan.seconds ? plan.seconds() :
      std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(); };
  auto expired = [&]() { return cancel.load() || elapsed() >= config_.match_timeout; };
  auto stage=[&](int job,int level,const std::string& name) {
    if(trace) trace->stages.push_back({job,level,name,elapsed()});
  };
  const bool gravity_available=gravity_lidar.allFinite() && gravity_lidar.norm()>=1e-6;
  std::vector<MatchResult> candidates;
  size_t direction_trials=0;
  auto reverseHeading=[&](Eigen::Isometry3d seed) {
    seed.linear()=Eigen::AngleAxisd(kPi,map.metadata().gravity.normalized()).toRotationMatrix()*seed.linear();
    return seed;
  };
  auto timed_out=[&]() {
    failure.reason=cancel.load()?"global search cancelled":"global search timed out";
    if(trace) {trace->complete=false;trace->candidates=candidates;}
    return failure;
  };
  if(config_.multi_hypothesis_en) {
    plan.round_robin=true;
    plan.residual_cache=true;
    plan.query_local_residual=true;
    plan.prune_impossible=true;
    const bool force_only=!gravity_available && config_.direction_check_en &&
        plan.proposal_axis.allFinite() && std::abs(plan.proposal_axis.norm()-1.)<1e-6;
    if(!gravity_available && !force_only) failure.gravity_status="gravity unavailable";
    else if(!config_.gravity_search) failure.gravity_status="gravity proposals disabled";
    else {
      // Gravity may add seeds and reorder tiles. It may never replace the full
      // multiscale search, reset the deadline or authorize an early commit.
      SearchTrace auxiliary;
      SearchPlan gravity_plan=plan;
      gravity_plan.seconds=elapsed;
      const auto& axis=force_only ? plan.proposal_axis : gravity_lidar;
      auto proposal=matchGravity(source,map,axis,cancel,gravity_plan,&auxiliary,refinement);
      failure.gravity_status=force_only ? "gravity unavailable, specific force seeds: "+proposal.reason
                                       : proposal.reason;
      if(config_.direction_check_en)direction_trials=auxiliary.proposals.size();
      if(trace) {
        for(const auto& s:auxiliary.stages)
          trace->stages.push_back({-1,s.job,(force_only?"specific_force:":"gravity:")+s.name,s.elapsed});
        trace->proposals=std::move(auxiliary.proposals);
      }
      if(!auxiliary.complete) {failure.reason=proposal.reason;return failure;}
      candidates=std::move(auxiliary.candidates);
      for(const auto& fit:candidates) plan.ranked_places.push_back(fit.T_map_lidar.translation());
      if(config_.direction_check_en) {
        const size_t count=candidates.size();
        for(size_t i=0;i<count;++i) {
          if(expired()) return timed_out();
          if(direction_trials++>=plan.max_direction_trials) {plan.capacity_truncated=true;break;}
          const auto seed=reverseHeading(candidates[i].T_map_lidar);
          stage(-1,int(i),"opposite_heading");
          auto fit=refine(*refinement,seed,true,plan.refinement_stats);
          if(fit.success && (fit.T_map_lidar.linear()*axis.normalized()).dot(map.metadata().gravity.normalized())<
             std::cos(config_.gravity_max_deg*kPi/180.)) {fit.success=false;fit.reason="gravity mismatch";}
          if(trace) trace->proposals.push_back({-1,int(i),0,true,seed,fit});
          if(fit.success)candidates.push_back(std::move(fit));
        }
      }
    }
    stage(-1,-1,failure.gravity_status);
  }
  tbb::global_control thread_limit(tbb::global_control::max_allowed_parallelism, config_.threads);
  std::vector<BtcPlace> places;
  if(map.btc_index_) {
    if(expired()) return timed_out();
    stage(-1,-1,"btc_retrieval");
    places=map.btc_index_->query(source,config_.btc_top_k);
    if(expired()) return timed_out();
    if(places.empty()) {
      failure.reason="BTC found no matching submap";
      failure.search_complete=true;
      if(trace) trace->complete=true;
      return failure;
    }
  }
  stage(-1,-1,"source_features");
  std::vector<std::pair<double,detail::FeatureSet>> source_pyramid;
  for(double factor:detail::feature_scales) {
    if(expired()) return timed_out();
    const double resolution=config_.kiss_resolution*factor;
    source_pyramid.emplace_back(resolution,detail::extractFeatures(source,resolution,config_.min_query_points,config_.descriptor_cache));
  }
  const size_t source_count=source_pyramid.front().second.input_points;
  if (source_count < size_t(config_.min_query_points)) { failure.reason = "insufficient query points"; return failure; }
  std::vector<size_t> order(map.tiles().size());
  std::iota(order.begin(), order.end(), 0);
  if(config_.multi_hypothesis_en && map.feature_index_ && order.size()>1) {
    // Overlapping tile bounds can select identical data in a narrow scene.
    // A hash only proposes reuse. Compare the ordered XYZ and every cached
    // scale before sharing a root and all its residual searches.
    std::map<uint64_t,std::vector<size_t>> buckets;
    auto sameVectors=[](const auto& a,const auto& b) {
      if(a.size()!=b.size()) return false;
      for(size_t i=0;i<a.size();++i)
        if(a[i].size()!=b[i].size() ||
           std::memcmp(a[i].data(),b[i].data(),a[i].size()*sizeof(float))) return false;
      return true;
    };
    auto identical=[&](size_t i,size_t j) {
      if(!detail::ResidualFeatureCache::equal(*map.tiles()[i],*map.tiles()[j])) return false;
      const auto& pyramid=map.feature_index_->tiles;
      for(size_t l=0;l<pyramid.at(i).size();++l) {
        const auto& a=pyramid[i][l];
        const auto& b=pyramid.at(j)[l];
        if(a.input_points!=b.input_points || !sameVectors(a.keypoints,b.keypoints) ||
           !sameVectors(a.descriptors,b.descriptors)) return false;
      }
      return true;
    };
    std::vector<size_t> unique;
    for(size_t i:order) {
      if(expired()) return timed_out();
      auto& seen=buckets[detail::ResidualFeatureCache::digest(*map.tiles()[i])];
      if(std::any_of(seen.begin(),seen.end(),[&](size_t j){return identical(i,j);})) continue;
      unique.push_back(i);
      seen.push_back(i);
    }
    order.swap(unique);
  }
  const auto& centers=map.tile_centers_;
  if(!plan.ranked_places.empty()) {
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
    return (centers[a]-*hint).squaredNorm() < (centers[b]-*hint).squaredNorm();
  });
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
    std::vector<MatchResult> footprints;
    std::shared_ptr<const PreparedRefinement> submap_refinement;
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
  for(const auto& place:places) {
    add(place.cloud,0,-1,place.id);
    if(trace) trace->work.back().btc_score=place.score;
  }
  for(size_t index:order) add(map.tiles()[index],0,int(index),int(index));
  const size_t root_count=searches.size();
  const bool round_robin=plan.round_robin;
  for(size_t j=0;j<searches.size();++j)
    for(size_t l=0;l<(round_robin?1:levels);++l) queue.emplace_back(j,l);
  // A single producer can prepare the next scheduled feature pairs while
  // the search thread solves and validates earlier ones. It cannot append
  // work, inspect a growing searches vector, or write the search trace.
  // Synthetic clocks can inspect that trace, so keep those runs serial.
  const bool pipeline=config_.multi_hypothesis_en && config_.direction_check_en &&
                      config_.threads>1 && !plan.seconds;
  struct PreparedPairs {
    std::shared_ptr<const detail::FeatureSet> target;
    std::vector<Pairs> sets;
    std::string digest;
    uint64_t physical=0;
    size_t rejected=0;
    bool hit=false;
  };
  auto preparePairs=[&](size_t job,size_t level,Cloud::ConstPtr tile,int depth,int cached,
                        uint64_t hash,bool fallback) {
    PreparedPairs out;
    if(expired() || (plan.prune_impossible && provenInsufficientTarget(tile->size(),config_.min_query_points)))return out;
    const double resolution=source_pyramid[level].first;
    const auto& source_features=source_pyramid[level].second;
    if(fallback) {
      out.target=std::make_shared<detail::FeatureSet>(detail::localTargetFeatures(
          map.feature_index_->local_targets.front(),resolution,config_.min_query_points,config_.descriptor_cache));
    } else if(cached>=0 && map.feature_index_ && map.feature_index_->resolution==config_.kiss_resolution) {
      out.target={map.feature_index_,&map.feature_index_->tiles[cached][level]};
    } else if(residual_cache && depth>0) {
      out.target=residual_cache->get(tile,hash,level,resolution,config_,expired,out.physical,out.hit);
    } else {
      out.target=std::make_shared<detail::FeatureSet>(
          detail::extractFeatures(*tile,resolution,config_.min_query_points,config_.descriptor_cache));
      cached=-1;
    }
    const auto* target_features=out.target.get();
    if(!target_features || source_features.input_points<size_t(config_.min_query_points) ||
       target_features->input_points<size_t(config_.min_query_points) || expired())return out;
    kiss_matcher::KISSMatcherConfig matcher_config{float(resolution)};
    matcher_config.use_voxel_sampling_=false;
    kiss_matcher::ROBINMatching matching(matcher_config.robin_noise_bound_,matcher_config.num_max_corr_,matcher_config.tuple_scale_);
    if(!pipeline)stage(job,level,"correspondences");
    const kiss_matcher::ROBINMatching::DescriptorIndex* target_index=nullptr;
    if(config_.descriptor_cache && !target_features->descriptors.empty()) {
      if(!config_.multi_hypothesis_en && !config_.prewarm_descriptor_cache && cached>=0 && !fallback) {
        auto& slot=cold_map_indexes[{cached,level}];
        if(!slot) slot=std::make_unique<kiss_matcher::ROBINMatching::DescriptorIndex>(target_features->descriptors);
        target_index=slot.get();
      } else target_index=target_features->index();
    }
    if(expired())return out;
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
      out.digest=std::to_string(job)+":"+std::to_string(level)+":"+std::to_string(sum);
    }
    out.sets=config_.direction_check_en ?
        compatibleSets(matched,matching.getCrossCheckedCorrespondences(),source_features.keypoints,
                       target_features->keypoints,std::min(2.*resolution,config_.correspondence_distance),out.rejected) :
        std::vector<Pairs>{matched};
    return out;
  };
  // Only queue.push_back is allowed below. Snapshot the immutable inputs of
  // each existing FIFO entry and consume the results in exactly that order.
  // Destruction stops queued work and joins the only producer on every exit.
  struct Producer {
    using Task=std::packaged_task<PreparedPairs()>;
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<Task> tasks;
    bool stop=false;
    std::thread worker;
    explicit Producer(bool enabled) {
      if(enabled)worker=std::thread([this] {
        std::unique_lock<std::mutex> lock(mutex);
        for(;;) {
          ready.wait(lock,[this] {return stop || !tasks.empty();});
          if(stop)return;
          auto task=std::move(tasks.front());
          tasks.pop_front();
          lock.unlock();
          task();
          lock.lock();
        }
      });
    }
    std::future<PreparedPairs> submit(Task task) {
      auto result=task.get_future();
      {
        std::lock_guard<std::mutex> lock(mutex);
        tasks.push_back(std::move(task));
      }
      ready.notify_one();
      return result;
    }
    ~Producer() {
      if(!worker.joinable())return;
      {
        std::lock_guard<std::mutex> lock(mutex);
        stop=true;
      }
      ready.notify_one();
      worker.join();
    }
  } producer(pipeline);
  std::deque<std::future<PreparedPairs>> pending;
  auto prefetch=[&]() {
    constexpr size_t capacity=8;
    while(pipeline && pending.size()<capacity && pending.size()<queue.size()) {
      const auto key=queue[pending.size()];
      const auto& s=searches[key.first];
      pending.push_back(producer.submit(Producer::Task(std::bind(preparePairs,key.first,key.second,
          s.target,s.depth,s.cached_index,s.digest,s.local_fallback))));
    }
  };
  std::string incomplete=plan.capacity_truncated?"candidate capacity truncated":"";
  while(!queue.empty()) {
    if(expired()) return timed_out();
    prefetch();
    const auto [job,level]=queue.front(); queue.pop_front();
    auto& search=searches[job];
    const auto tile=search.target;
    const int depth=search.depth;
    auto evaluate=[&]() -> std::string {
    stage(job,level,"target_features");
    PreparedPairs prepared;
    if(!pending.empty()) {
      prepared=pending.front().get();
      pending.pop_front();
    } else {
      prepared=preparePairs(job,level,tile,depth,search.cached_index,search.digest,search.local_fallback);
    }
    if(plan.prune_impossible && provenInsufficientTarget(tile->size(),config_.min_query_points)) {
      if(trace) trace->work[job].feature_work[level]="proof:raw_count="+std::to_string(tile->size())+
              "<minimum="+std::to_string(config_.min_query_points)+";reachable_seeds=0";
      return "insufficient points";
    }
    if(!prepared.target || expired())return "timeout";
    if(trace && depth>0 && !search.local_fallback) {
      if(prepared.hit)++trace->target_hits;else ++trace->target_builds;
      trace->work[job].feature_work[level]=residual_cache ?
          (prepared.hit?"reuse:":"build:")+std::to_string(prepared.physical) :
          "independent:"+std::to_string(trace->target_builds);
    }
    if(prepared.sets.empty())return "insufficient points";
    if(pipeline)stage(job,level,"correspondences");
    if(trace && !prepared.digest.empty())trace->correspondences.push_back(std::move(prepared.digest));
    const auto& source_features=source_pyramid[level].second;
    const auto* target_features=prepared.target.get();
    const auto& hypotheses=prepared.sets;
    const auto rejected=prepared.rejected;
    kiss_matcher::KISSMatcherConfig matcher_config{float(source_pyramid[level].first)};
    matcher_config.use_voxel_sampling_=false;
    if(trace && config_.direction_check_en) {
      stage(job,level,"planned_sets:"+std::to_string(hypotheses.size()));
      if(rejected)stage(job,level,"fewer_than_six:"+std::to_string(rejected));
    }
    auto solve=[&](const Pairs& pairs)->std::string {
      best_correspondences=std::max(best_correspondences,pairs.size());
      if (pairs.size() < 3) return "insufficient correspondences";
      ++correspondence_candidates;
      Eigen::Matrix<double,3,Eigen::Dynamic> s(3,pairs.size()),t(3,pairs.size());
      for(size_t i=0;i<pairs.size();++i) {
        s.col(i)=source_features.keypoints[pairs[i].first].cast<double>();
        t.col(i)=target_features->keypoints[pairs[i].second].cast<double>();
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
      if (!validTransform(guess) || (!gravity_available && !config_.multi_hypothesis_en)) return "invalid pose or gravity";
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
      // KISS solved T_submap_lidar. GICP and independent verification both
      // use map coordinates, including the optimized rotation of this anchor.
      if(map.btc_index_) guess=places.at(job).T_map_submap*guess;
      auto evaluateHeading=[&](const Eigen::Isometry3d& seed,bool reverse)->std::string {
        if(config_.direction_check_en && direction_trials++>=plan.max_direction_trials) {
          incomplete="direction trial capacity truncated";
          return incomplete;
        }
        // The feature pose is only an initialization. Apply the unchanged gravity
        // gate to the refined pose, so a recoverable coarse tilt is not rejected.
        if(expired()) return "timeout";
        auto& context=map.btc_index_ ? search.submap_refinement : refinement;
        if(!plan.reuse_refinement || !context) {
          stage(job,level,"prepare_refinement");
          if(map.btc_index_) {
            // Score overlap against the retrieved observation. Points from
            // unrelated parts of the fused map must not support this place.
            Cloud::Ptr world(new Cloud);
            pcl::transformPointCloud(*tile,*world,places.at(job).T_map_submap.matrix().cast<float>());
            auto target=std::make_shared<detail::RefinementTarget>(config_,world,true);
            context=std::make_shared<PreparedRefinement>(config_,source,target);
          } else {
            context=prepare(source,map,plan.reuse_refinement,plan.refinement_stats);
          }
        }
        if(expired()) return "timeout";
        stage(job,level,"gicp");
        auto candidate = refine(*context,seed,true,plan.refinement_stats);
        if(trace)
          trace->proposals.push_back({int(job),int(level),support.size(),reverse,seed,candidate});
        best_inliers=std::max(best_inliers,size_t(candidate.inliers));
        best_overlap=std::max(best_overlap,candidate.overlap);
        if (!candidate.success) { last_refinement_failure=candidate.reason; return candidate.reason; }
        stage(job,level,"gravity");
        if(gravity_available) {
          const double final_alignment = std::max(-1.0, std::min(1.0,
            (candidate.T_map_lidar.linear()*gravity_lidar.normalized()).dot(map.metadata().gravity.normalized())));
          if (std::acos(final_alignment) > config_.gravity_max_deg * kPi / 180.) {
            if(trace) {
              auto& fit=trace->proposals.back().fit;
              fit.success=false;fit.reason="gravity mismatch";
            }
            return "gravity mismatch";
          }
        }
        ++gravity_candidates;
        stage(job,level,"deduplicate");
        const size_t previous_count=candidates.size();
        size_t index=previous_count;
        if(config_.multi_hypothesis_en) candidates.push_back(candidate);
        else index=retainGlobalCandidate(candidates,candidate,config_);
        if(trace) stage(job,level,(index<previous_count ? "duplicate:" : "new candidate:")+std::to_string(index));
        if(config_.direction_check_en)retainGlobalCandidate(search.footprints,candidate,config_);
        auto& best=search.best;
        if(!best.success || betterMatch(candidate,best)) best=candidate;
        return "accepted";
      };
      const auto direct=evaluateHeading(guess,false);
      if(!config_.direction_check_en || !gravity_available || expired())return direct;
      stage(job,level,"direct:"+direct);
      stage(job,level,"opposite_heading");
      const auto opposite=evaluateHeading(reverseHeading(guess),true);
      stage(job,level,"opposite:"+opposite);
      return opposite=="accepted"?opposite:direct;
    };
    std::string outcome;
    for(const auto& pairs:hypotheses) {
      if(expired())return "timeout";
      auto reason=solve(pairs);
      if(config_.direction_check_en)stage(job,level,"correspondence_set:"+std::to_string(pairs.size())+":"+reason);
      if(outcome!="accepted")outcome=reason;
    }
    return outcome;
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
          for(size_t j=0;j<root_count;++j) if(searches[j].best.success==supported)
            for(size_t l=1;l<levels;++l) queue.emplace_back(j,l);
      }
    }
    if(search.levels_done<levels) continue;
    if(map.btc_index_) {
      // All scales for this local submap have been checked.
      search.submap_refinement.reset();
      if(trace) trace->work[job].residual=search.best.success ? "BTC verified" : "BTC rejected";
      continue;
    }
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
    if(config_.direction_check_en) {
      // Full-map GICP can align a reverse proposal perfectly outside this
      // residual. Mask all accepted footprints only after all directions.
      for(const auto& fit:search.footprints) {
        Cloud transformed;
        pcl::transformPointCloud(source,transformed,fit.T_map_lidar.matrix().cast<float>());
        *aligned+=transformed;
      }
    } else pcl::transformPointCloud(source,*aligned,candidate.T_map_lidar.matrix().cast<float>());
    pcl::KdTreeFLANN<pcl::PointXYZ> footprint;
    footprint.setInputCloud(aligned);
    Cloud::Ptr remaining(new Cloud);
    std::vector<int> nearest(1);std::vector<float> squared_distance(1);
    const double mask_distance=std::max(config_.correspondence_distance,config_.kiss_resolution*2);
    for(const auto& point:*tile)
      if(footprint.nearestKSearch(point,1,nearest,squared_distance)==0 || squared_distance[0]>mask_distance*mask_distance)
        remaining->push_back(point);
    if(trace && config_.direction_check_en)stage(job,level,"masked:"+std::to_string(tile->size()-remaining->size()));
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
  failure.search_complete=true;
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
  auto result=selectAndTrace(std::move(candidates),config_,trace);
  result.gravity_status=failure.gravity_status;
  if(expired()) {failure.search_complete=false;return timed_out();}
  if(trace && config_.multi_hypothesis_en)
    trace->candidates=result.success?std::vector<MatchResult>{result}:result.candidates;
  return result;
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

MatchResult selectGlobalCandidate(std::vector<MatchResult> candidates,const Config& config) {
  return selectAndTrace(std::move(candidates),config,nullptr);
}

namespace {
MatchResult selectAndTrace(std::vector<MatchResult> candidates,const Config& config_,SearchTrace* trace) {
  MatchResult failure;
  failure.search_complete=true;
  if(candidates.empty()) {failure.reason="no acceptable global candidate";return failure;}
  if(config_.multi_hypothesis_en) {
    // Cluster in a canonical order. Overlap/rmse can choose a representative
    // of the same pose, but cannot disprove a different verified place.
    std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b) {
      if(betterMatch(a,b)) return true;
      if(betterMatch(b,a)) return false;
      const auto* x=a.T_map_lidar.data();
      return std::lexicographical_compare(x,x+16,b.T_map_lidar.data(),b.T_map_lidar.data()+16);
    });
    std::vector<MatchResult> places;
    for(auto& c:candidates) {
      c.search_complete=true;
      const auto count=places.size();
      const auto slot=retainGlobalCandidate(places,c,config_);
      if(trace) {
        const double elapsed=trace->stages.empty()?0.:trace->stages.back().elapsed;
        trace->stages.push_back({-1,-1,(slot<count?"merged:":"retained:")+std::to_string(slot),elapsed});
      }
    }
    if(places.size()==1) return places.front();
    failure.reason="ambiguous global candidates";
    failure.candidates=std::move(places);
    return failure;
  }
  std::sort(candidates.begin(),candidates.end(),betterMatch);
  for (size_t i=1;i<candidates.size();++i)
    if (std::abs(candidates[0].overlap-candidates[i].overlap) < config_.ambiguity_overlap &&
        std::abs(candidates[0].rmse-candidates[i].rmse) < config_.ambiguity_rmse) {
      failure.reason = "ambiguous global candidates";
      return failure;
    }
  candidates.front().search_complete=true;
  return candidates.front();
}
} // namespace
} // namespace sa_localization
