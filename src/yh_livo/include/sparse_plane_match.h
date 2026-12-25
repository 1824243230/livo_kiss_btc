#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <unordered_map>
#include <vector>

namespace yh_livo {

// One patch of the map: the current root voxel and up to seven neighbors.
class SparsePlaneTarget {
public:
  void addVoxel(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector3d& center);
  std::size_t size() const { return size_; }

private:
  friend class SparsePlaneSource;
  std::array<Eigen::Vector3d, 8 * 4> points_;
  std::size_t size_ = 0;
};

struct SparsePlaneMatch {
  Eigen::Vector3d normal, center;
  Eigen::Matrix<double,6,6> plane_var; // [normal, center], in world coordinates
  double d, residual, lambda_min;
};

// Build once from a single linearization's world points before parallel queries.
class SparsePlaneSource {
public:
  void reserve(std::size_t count) { cells_.reserve(count); }
  void add(const Eigen::Vector3d& point);
  bool match(const Eigen::Vector3d& query, const SparsePlaneTarget& target,
             SparsePlaneMatch& out) const;

private:
  using Cell = std::array<int,3>;
  struct Hash {
    std::size_t operator()(const Cell& key) const;
  };
  std::unordered_map<Cell, std::vector<Eigen::Vector3d>, Hash> cells_;
};

} // namespace yh_livo
