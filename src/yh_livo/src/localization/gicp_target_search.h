// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sa_localization::detail {

// Read-only acceleration for the fixed target. Retain the original tree's
// split and leaf order, including tie breaking, and bound empty branches
// by the points actually in the subtree rather than just one split plane.
struct TargetLayout {
  using Tree=small_gicp::UnsafeKdTree<small_gicp::PointCloud>;
  using Vec=Eigen::Vector4d;
  struct Bounds {Vec lo,hi;};
  explicit TargetLayout(const Tree& tree):owner(&tree),boxes(tree.nodes.size()),ordered(tree.indices.size()) {
    if(!boxes.empty())build(tree,tree.root);
  }
private:
  friend class GicpTargetSearch;
  const Tree* owner;
  std::vector<Bounds> boxes;
  std::vector<Vec> ordered;
  const Bounds& build(const Tree& tree,size_t index) {
    const auto& node=tree.nodes[index];
    auto& box=boxes[index];
    if(node.left==small_gicp::INVALID_NODE) {
      box.lo.setConstant(std::numeric_limits<double>::infinity());box.hi=-box.lo;
      for(auto i=node.node_type.lr.first;i<node.node_type.lr.last;++i) {
        ordered[i]=small_gicp::traits::point(tree.points,tree.indices[i]);
        box.lo=box.lo.cwiseMin(ordered[i]);
        box.hi=box.hi.cwiseMax(ordered[i]);
      }
    } else {
      const auto& a=build(tree,node.left);
      const auto& b=build(tree,node.right);
      box.lo=a.lo.cwiseMin(b.lo);box.hi=a.hi.cwiseMax(b.hi);
    }
    return box;
  }
};

class GicpTargetSearch {
public:
  GicpTargetSearch(const small_gicp::KdTree<small_gicp::PointCloud>& tree, double max_distance_sq, const TargetLayout* layout=nullptr)
      // The search uses a strict distance comparison, while GICP accepts
      // correspondences at the distance limit.
      : layout_(layout),tree_(tree.kdtree), distance_limit_(std::nextafter(max_distance_sq, std::numeric_limits<double>::infinity())) {
    if(layout_ && layout_->owner!=&tree_)throw std::invalid_argument("GICP layout belongs to another tree");
  }

  size_t nearest(const Eigen::Vector4d& query, size_t* index, double* distance_sq) const {
    if (tree_.nodes.empty() || !query.allFinite()) return 0;
    constexpr size_t missing = std::numeric_limits<size_t>::max();
    *index = missing;
    *distance_sq = distance_limit_;
    if(layout_)search<true>(tree_.root,query,*index,*distance_sq);
    else search<false>(tree_.root,query,*index,*distance_sq);
    return *index != missing;
  }

private:
  template<bool Packed>
  void search(small_gicp::NodeIndexType node_index, const Eigen::Vector4d& query,
              size_t& index, double& distance_sq) const {
    const auto& node = tree_.nodes[node_index];
    if (node.left == small_gicp::INVALID_NODE) {
      for (auto i = node.node_type.lr.first; i < node.node_type.lr.last; ++i) {
        const size_t candidate = tree_.indices[i];
        const Eigen::Vector4d& pt=Packed?layout_->ordered[i]:small_gicp::traits::point(tree_.points,candidate);
        const double candidate_distance=(pt-query).squaredNorm();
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
    search<Packed>(left_first ? node.left : node.right, query, index, distance_sq);
    if(offset*offset>=distance_sq)return;
    const auto far=left_first?node.right:node.left;
    if constexpr(Packed) {
      const auto& box=layout_->boxes[far];
      if((box.lo-query).cwiseMax(query-box.hi).cwiseMax(0.).squaredNorm()>=distance_sq)return;
    }
    search<Packed>(far,query,index,distance_sq);
  }

  const TargetLayout* layout_;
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
