#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace yh_livo {
namespace voxel_detail {
struct Key {
  int64_t x, y, z;
  bool operator==(const Key& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};
struct Hash {
  size_t operator()(const Key& key) const {
    size_t value = 0;
    for (int64_t coordinate : {key.x, key.y, key.z})
      value ^= std::hash<int64_t>{}(coordinate) + 0x9e3779b97f4a7c15ULL +
               (value << 6) + (value >> 2);
    return value;
  }
};
struct Centroid {
  double x = 0, y = 0, z = 0, intensity = 0;
  size_t count = 0;
};
struct ColoredCentroid : Centroid {
  uint64_t r = 0, g = 0, b = 0, a = 0;
};
} // namespace voxel_detail

// Store occupied cells only: a large bounding box must not disable downsampling.
// First-seen cell order makes output independent of unordered_map iteration order.
template <typename PointT>
class SparseVoxelAccumulator {
  static constexpr bool colored = std::is_same_v<PointT, pcl::PointXYZRGB>;
  static_assert(std::is_same_v<PointT, pcl::PointXYZ> || std::is_same_v<PointT, pcl::PointXYZI> || colored,
                "This filter supports XYZ, XYZI, and XYZRGB");
  double leaf;
  std::unordered_map<voxel_detail::Key, size_t, voxel_detail::Hash> cells;
  std::vector<std::conditional_t<colored, voxel_detail::ColoredCentroid, voxel_detail::Centroid>> sums;

  voxel_detail::Key keyFor(const PointT& point) const {
    if (!point.getVector3fMap().allFinite()) throw std::invalid_argument("Nonfinite map point");
    const double x = std::floor(double(point.x) / leaf);
    const double y = std::floor(double(point.y) / leaf);
    const double z = std::floor(double(point.z) / leaf);
    const double bound = std::ldexp(1.0, 63);
    if (x < -bound || x >= bound || y < -bound || y >= bound || z < -bound || z >= bound)
      throw std::invalid_argument("Point exceeds 64-bit voxel coordinate range");
    return {int64_t(x), int64_t(y), int64_t(z)};
  }

  void accumulate(const voxel_detail::Key& key, const PointT& point) {
    auto found = cells.emplace(key, sums.size());
    if (found.second) sums.emplace_back();
    auto& sum = sums[found.first->second];
    sum.x += point.x; sum.y += point.y; sum.z += point.z; ++sum.count;
    if constexpr (std::is_same_v<PointT, pcl::PointXYZI>) sum.intensity += point.intensity;
    if constexpr (colored) {
      sum.r += point.r; sum.g += point.g; sum.b += point.b; sum.a += point.a;
    }
  }

 public:
  explicit SparseVoxelAccumulator(double size) : leaf(size) {
    if (!std::isfinite(leaf) || leaf <= 0) throw std::invalid_argument("Invalid voxel size");
  }

  void insert(const PointT& point) {
    if (point.getVector3fMap().allFinite()) accumulate(keyFor(point), point);
  }

  // Reject malformed scans as a unit, including finite coordinates that
  // would overflow the integer cell index.
  void insertScan(const pcl::PointCloud<PointT>& scan) {
    std::vector<voxel_detail::Key> keys;
    keys.reserve(scan.size());
    for (const auto& point : scan) keys.push_back(keyFor(point));
    for (size_t i = 0; i < scan.size(); ++i) accumulate(keys[i], scan[i]);
  }

  pcl::PointCloud<PointT> cloud() const {
    pcl::PointCloud<PointT> output;
    output.reserve(sums.size());
    for (const auto& sum : sums) {
      PointT point;
      point.x = sum.x / sum.count; point.y = sum.y / sum.count; point.z = sum.z / sum.count;
      if constexpr (std::is_same_v<PointT, pcl::PointXYZI>) point.intensity = sum.intensity / sum.count;
      if constexpr (colored) {
        point.r = sum.r / sum.count; point.g = sum.g / sum.count;
        point.b = sum.b / sum.count; point.a = sum.a / sum.count;
      }
      output.push_back(point);
    }
    output.is_dense = true;
    return output;
  }
};

template <typename PointT>
pcl::PointCloud<PointT> sparseVoxelFilter(const pcl::PointCloud<PointT>& input, double leaf) {
  SparseVoxelAccumulator<PointT> cells(leaf);
  for (const auto& point : input) cells.insert(point);
  auto output = cells.cloud();
  output.header = input.header;
  output.sensor_origin_ = input.sensor_origin_;
  output.sensor_orientation_ = input.sensor_orientation_;
  return output;
}
} // namespace yh_livo
