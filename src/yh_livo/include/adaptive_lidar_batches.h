// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <set>
#include <vector>

namespace yh_livo {
struct LidarBatchConfig {
  double min_ms=1., max_ms=15.;
  double max_translation_m=.02, max_rotation_rad=.01;
  std::size_t min_supports=6;
};

struct LidarBatchSample {
  // Acquisition offset within this event. All geometry is already deskewed
  // and expressed in one world frame. A zero normal denotes an unmatched point.
  double time_ms=0.;
  Eigen::Vector3d position=Eigen::Vector3d::Zero();
  Eigen::Vector3d normal=Eigen::Vector3d::Zero();
};

struct LidarBatch {
  std::size_t count=0, supports=0;
  double span_ms=0.;
  int rank=0; // Independent pose constraints, capped at three for batching.
  bool strong=false;
};

struct LidarBatchResult {
  bool valid=false;
  double target_ms=0.;
  std::vector<LidarBatch> batches;
  std::vector<std::size_t> batch_index; // Indexed by the original point ID.
};

inline bool isValidLidarBatchConfig(const LidarBatchConfig& cfg) {
  return std::isfinite(cfg.min_ms) && cfg.min_ms>0. &&
         std::isfinite(cfg.max_ms) && cfg.max_ms>=cfg.min_ms &&
         std::isfinite(cfg.max_translation_m) && cfg.max_translation_m>0. &&
         std::isfinite(cfg.max_rotation_rad) && cfg.max_rotation_rad>0. &&
         cfg.min_supports>0;
}

// Group just this event. Neither the point order nor the estimator state
// changes. A weak window can grow past the motion target up to max_ms.
inline LidarBatchResult buildLidarBatches(const std::vector<LidarBatchSample>& samples,
    double speed_mps, double angular_speed_radps, const LidarBatchConfig& cfg={}) {
  if (!isValidLidarBatchConfig(cfg) || !std::isfinite(speed_mps) || speed_mps<0. ||
      !std::isfinite(angular_speed_radps) || angular_speed_radps<0.) return {};
  for (const auto& p:samples) {
    if (!std::isfinite(p.time_ms) || p.time_ms<0. || !p.position.allFinite() ||
        p.position.cwiseAbs().maxCoeff()>1e8 || !p.normal.allFinite() ||
        !std::isfinite(p.normal.squaredNorm())) return {};
  }

  LidarBatchResult result;
  result.valid=true;
  double target=cfg.max_ms;
  if (speed_mps>0.) target=std::min(target,1000.*cfg.max_translation_m/speed_mps);
  if (angular_speed_radps>0.) target=std::min(target,1000.*cfg.max_rotation_rad/angular_speed_radps);
  result.target_ms=std::max(cfg.min_ms,target);
  std::vector<std::size_t> order(samples.size());
  std::iota(order.begin(),order.end(),std::size_t{0});
  auto earlier=[&](std::size_t a,std::size_t b) {
    return samples[a].time_ms<samples[b].time_ms;
  };
  if (!std::is_sorted(order.begin(),order.end(),earlier))
    std::stable_sort(order.begin(),order.end(),earlier);

  auto collect=[&](std::size_t start,bool merge_tail) {
    LidarBatch batch;
    std::set<std::array<int,4>> patches;
    using Row=Eigen::Matrix<double,6,1>;
    std::array<Row,3> basis;
    Eigen::Vector3d origin=Eigen::Vector3d::Zero();
    for (std::size_t i=start; i<order.size(); ++i) {
      const auto& p=samples[order[i]];
      const double span=p.time_ms-samples[order[start]].time_ms;
      // Never split points with the same acquisition timestamp.
      if (span>=cfg.max_ms || (!merge_tail && batch.strong && span>=result.target_ms &&
                               span>batch.span_ms)) break;
      ++batch.count;
      batch.span_ms=span;
      if (p.normal.squaredNorm()<1e-12) continue;

      // Use the same half-metre patch and dominant normal axis as PlaneSupport6.
      Eigen::Index axis;
      p.normal.cwiseAbs().maxCoeff(&axis);
      const auto cell=(p.position*2.).array().floor().cast<int>();
      if (!patches.insert({cell.x(),cell.y(),cell.z(),int(axis)}).second) continue;
      ++batch.supports;
      if (batch.supports==1) origin=p.position;
      if (batch.rank<3) {
        // Test a local point-to-plane Jacobian with a two metre lever arm.
        // A plane with non-collinear supports suffices for a window. SAIF
        // still evaluates all six directions on the entire event.
        const Eigen::Vector3d n=p.normal.normalized();
        Row row;
        row << ((p.position-origin)/2.).cross(n),n;
        const double energy=row.squaredNorm();
        for (int j=0;j<batch.rank;++j) row-=basis[j].dot(row)*basis[j];
        if (row.squaredNorm()>1e-4*energy) basis[batch.rank++]=row.normalized();
      }
      batch.strong=batch.supports>=cfg.min_supports && batch.rank==3;
    }
    return batch;
  };

  result.batch_index.resize(order.size());
  for (std::size_t start=0;start<order.size();) {
    auto batch=collect(start,false);
    // Recompute patch identities over the union so a tail cannot duplicate
    // an earlier observation. Keep distant tails as independent weak groups.
    if (start+batch.count==order.size() && !batch.strong &&
        batch.span_ms<result.target_ms && !result.batches.empty()) {
      const auto previous=start-result.batches.back().count;
      if (samples[order.back()].time_ms-samples[order[previous]].time_ms<cfg.max_ms) {
        result.batches.pop_back();
        start=previous;
        batch=collect(start,true);
      }
    }
    const auto end=start+batch.count;
    for (auto i=start;i<end;++i) result.batch_index[order[i]]=result.batches.size();
    result.batches.push_back(batch);
    start=end;
  }
  return result;
}
} // namespace yh_livo
