// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "common_lib.h"
#include "sparse_voxel_filter.h"
#include <fstream>

namespace yh_livo {

// One physical estimate, represented in two frames. The local chart is
// continuous for scan matching, IMU propagation and the visual window.
// Each committed chart transform is immutable for its own map insertion.
class CorridorMapping {
 public:
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;
  explicit CorridorMapping(double leaf, const std::string& directory = {}, bool audit = false);
  void commit(int64_t ns, const StatesGroup& local, const Eigen::Isometry3d& corrected,
              bool left_rotation_error);
  Cloud insert(int64_t ns, const PointCloudXYZI& lidar, const Eigen::Isometry3d& imu_from_lidar,
               bool admitted);
  int64_t stampNs() const { return stamp_; }
  const StatesGroup& state() const { return state_; }
  const Eigen::Isometry3d& mapFromLocal() const { return map_from_local_; }
  Cloud cloud() const { return voxels_.cloud(); }
  void save();

 private:
  StatesGroup state_;
  Eigen::Isometry3d map_from_local_ = Eigen::Isometry3d::Identity();
  int64_t stamp_ = -1;
  bool pending_ = false, closed_ = false;
  SparseVoxelAccumulator<pcl::PointXYZI> voxels_;
  std::string directory_;
  std::ofstream frames_;
  Cloud raw_;
};
}  // namespace yh_livo
