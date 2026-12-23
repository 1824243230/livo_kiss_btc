#pragma once
#include "localization.h"
#include <array>

namespace sa_localization {
struct SearchStage {
  int job, level;
  std::string name;
  double elapsed;
};
struct SearchWork {
  int tile, depth;
  bool cached;
  std::vector<std::string> levels;
  Eigen::Vector3d low, high;
  std::string residual;
  int parent=-1;
  size_t points=0;
  uint64_t point_digest=0;
  std::vector<std::string> feature_work;
  double btc_score=0.;
};
enum class ResidualCoverage { Search, Exhausted, Unresolved };
inline ResidualCoverage residualCoverage(size_t remaining,size_t removed,size_t min_points,size_t min_inliers) {
  if(remaining<min_points) return ResidualCoverage::Exhausted;
  return removed>=min_inliers?ResidualCoverage::Search:ResidualCoverage::Unresolved;
}
MatchResult selectGlobalCandidate(std::vector<MatchResult> candidates,const Config& config);
size_t retainGlobalCandidate(std::vector<MatchResult>& candidates,const MatchResult& candidate,const Config& config);
// Voxelization cannot increase the raw target point count at any pose. Below
// this bound the mandatory KISS input gate has no seed for full-map GICP.
inline bool provenInsufficientTarget(size_t raw,size_t required) { return raw<required; }
struct SearchProposal {
  int job,level;
  size_t pairs;
  bool opposite;
  Eigen::Isometry3d seed;
  MatchResult fit;
};
struct SearchPlan {
  bool residual_cache=false, prune_impossible=false, query_local_residual=false;
  bool round_robin=false,capacity_truncated=false,reuse_refinement=true;
  int max_residual_depth=7;
  size_t max_direction_trials=4096;
  size_t min_masked_points=0;
  RefinementStats* refinement_stats=nullptr;
  // Optional negative mean specific force, expressed in query axes. It can
  // nominate places, never veto an independent 3D match or initialize tilt.
  Eigen::Vector3d proposal_axis=Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> ranked_places;
  std::function<double()> seconds;
};
struct SearchTrace : SearchPlan {
  bool record_correspondences=false;
  std::vector<std::string> correspondences;
  bool complete=false;
  size_t target_hits=0,target_builds=0;
  std::vector<SearchWork> work;
  std::vector<SearchStage> stages;
  std::vector<SearchProposal> proposals;
  std::vector<MatchResult> candidates;
};
}
