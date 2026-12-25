// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_mapping.h"
#include "IMU_Processing.h"
#include <filesystem>
#include <pcl/io/pcd_io.h>

namespace yh_livo {
namespace {
bool validRigidTransform(const Eigen::Isometry3d& pose) {
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-6) &&
         pose.linear().determinant() > 0. &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0.,0.,0.,1.),1e-9);
}
}  // namespace

CorridorMapping::CorridorMapping(double leaf, const std::string& directory, bool audit)
    : voxels_(leaf), directory_(directory) {
  if (directory.empty()) {
    if (audit) throw std::invalid_argument("Missing map audit directory");
    return;
  }
  std::filesystem::create_directories(directory);
  for (const auto* name : {"corridor_map.pcd", "corridor_raw.pcd", "corridor_frames.bin"})
    if (std::filesystem::exists(directory + "/" + name))
      throw std::runtime_error("Corridor map exists. Choose a new output directory");
  if (audit) {
    frames_.exceptions(std::ios::failbit | std::ios::badbit);
    frames_.open(directory + "/corridor_frames.bin", std::ios::binary);
  }
}

void CorridorMapping::commit(int64_t ns, const StatesGroup& local,
                             const Eigen::Isometry3d& corrected, bool left_rotation_error) {
  if (closed_ || pending_ || ns <= stamp_) throw std::logic_error("Invalid map commit sequence");
  if (!validRigidTransform(corrected) || !ImuProcess::validState(local))
    throw std::invalid_argument("Invalid corridor estimate");
  const M3D C = corrected.linear() * local.rot_end.transpose();
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = C;
  transform.translation() = corrected.translation() - C*local.pos_end;
  StatesGroup next = local;
  next.rot_end = corrected.linear();
  next.pos_end = corrected.translation();
  next.vel_end = C*local.vel_end;
  next.gravity = C*local.gravity;
  // Conditional covariance given this frame transform. The inertial estimate
  // shares the EKF's observations, so it supplies no independent information.
  Eigen::Matrix<double,DIM_STATE,DIM_STATE> J = Eigen::Matrix<double,DIM_STATE,DIM_STATE>::Identity();
  if (left_rotation_error) J.block<3,3>(StateIndex::Rotation,StateIndex::Rotation) = C;
  for (int i : {StateIndex::Position,StateIndex::Velocity,StateIndex::Gravity})
    J.block<3,3>(i,i) = C;
  next.cov.noalias() = J * local.cov * J.transpose();
  if (!validRigidTransform(transform) || !ImuProcess::validState(next))
    throw std::invalid_argument("Invalid transformed corridor state");
  map_from_local_ = transform;
  state_ = next;
  stamp_ = ns;
  pending_ = true;
}

CorridorMapping::Cloud CorridorMapping::insert(int64_t ns, const PointCloudXYZI& lidar,
                                               const Eigen::Isometry3d& imu_from_lidar,
                                               bool admitted) {
  if (closed_ || !pending_ || stamp_ != ns) throw std::logic_error("Map scan has no matching posterior");
  if (admitted && (!validRigidTransform(imu_from_lidar) ||
                   lidar.size() > std::numeric_limits<uint32_t>::max()))
    throw std::invalid_argument("Invalid LiDAR extrinsics or scan size");

  // Do not append a header, a raw point or a voxel until the entire slice
  // has passed validation. A bad slice can be retried with the same stamp.
  Cloud scan;
  const uint32_t count = admitted ? static_cast<uint32_t>(lidar.size()) : 0;
  scan.reserve(count);
  const bool audit = frames_.is_open();
  std::vector<float> xyz;
  if (audit) xyz.reserve(size_t(count)*3);
  for (uint32_t i=0; i<count; ++i) {
    const V3D imu = imu_from_lidar * lidar[i].getVector3fMap().cast<double>();
    pcl::PointXYZI point;
    point.getVector3fMap() = (state_.rot_end * imu + state_.pos_end).cast<float>();
    point.intensity = lidar[i].intensity;
    if (!std::isfinite(point.intensity) || !imu.cast<float>().allFinite())
      throw std::invalid_argument("Invalid LiDAR sample");
    scan.push_back(point);
    if (audit) {
      const V3F local = imu.cast<float>();
      xyz.insert(xyz.end(),local.data(),local.data()+3);
    }
  }
  voxels_.insertScan(scan);
  if (audit) {
    // An I/O failure after accumulation is terminal. A retry would double
    // the voxel weights and no complete audit could be produced.
    try {
      frames_.write(reinterpret_cast<const char*>(&ns), sizeof(ns));
      frames_.write(reinterpret_cast<const char*>(&count), sizeof(count));
      if (count) frames_.write(reinterpret_cast<const char*>(xyz.data()), xyz.size()*sizeof(float));
      raw_.points.insert(raw_.points.end(),scan.begin(),scan.end());
      raw_.width = raw_.points.size();
      raw_.height = 1;
    } catch (...) {
      closed_ = true;
      throw;
    }
  }
  pending_ = false;
  return scan;
}

void CorridorMapping::save() {
  if (closed_ || pending_ || directory_.empty()) throw std::logic_error("Incomplete or closed corridor map");
  closed_ = true;
  const auto map = cloud();
  if (frames_.is_open()) frames_.close();
  if (map.empty()) return;
  if (pcl::io::savePCDFileBinary(directory_+"/corridor_map.pcd", map) ||
      (!raw_.empty() && pcl::io::savePCDFileBinary(directory_+"/corridor_raw.pcd", raw_)))
    throw std::runtime_error("Failed to save corridor map");
}
}  // namespace yh_livo
