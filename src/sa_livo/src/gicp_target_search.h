// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <cmath>
#include <limits>

namespace sa_localization::detail {

class GicpTargetSearch {
public:
  GicpTargetSearch(const small_gicp::KdTree<small_gicp::PointCloud>& tree, double max_distance_sq)
      // The search uses a strict distance comparison, while GICP accepts
      // correspondences at the distance limit.
      : tree_(tree.kdtree), distance_limit_(std::nextafter(max_distance_sq, std::numeric_limits<double>::infinity())) {}

  size_t nearest(const Eigen::Vector4d& query, size_t* index, double* distance_sq) const {
    if (tree_.nodes.empty() || !query.allFinite()) return 0;
    constexpr size_t missing = std::numeric_limits<size_t>::max();
    *index = missing;
    *distance_sq = distance_limit_;
    search(tree_.root, query, *index, *distance_sq);
    return *index != missing;
  }

private:
  void search(small_gicp::NodeIndexType node_index, const Eigen::Vector4d& query,
              size_t& index, double& distance_sq) const {
    const auto& node = tree_.nodes[node_index];
    if (node.left == small_gicp::INVALID_NODE) {
      for (auto i = node.node_type.lr.first; i < node.node_type.lr.last; ++i) {
        const size_t candidate = tree_.indices[i];
        const double candidate_distance = (small_gicp::traits::point(tree_.points, candidate) - query).squaredNorm();
        if (candidate_distance < distance_sq) {
          index = candidate;
          distance_sq = candidate_distance;
        }
      }
      return;
    }
    const double offset = node.node_type.sub.proj(query) - node.node_type.sub.thresh;
    const bool left_first = offset < 0.;
    // Preserve small_gicp's traversal and tie order. A split plane bounds the
    // minimum possible distance to every point in the far branch.
    search(left_first ? node.left : node.right, query, index, distance_sq);
    if (offset * offset < distance_sq)
      search(left_first ? node.right : node.left, query, index, distance_sq);
  }

  const small_gicp::UnsafeKdTree<small_gicp::PointCloud>& tree_;
  double distance_limit_;
};

} // namespace sa_localization::detail

namespace small_gicp::traits {
template <> struct Traits<sa_localization::detail::GicpTargetSearch> {
  static size_t nearest_neighbor_search(const sa_localization::detail::GicpTargetSearch& tree,
                                        const Eigen::Vector4d& query, size_t* index, double* distance_sq) {
    return tree.nearest(query, index, distance_sq);
  }
};
} // namespace small_gicp::traits
