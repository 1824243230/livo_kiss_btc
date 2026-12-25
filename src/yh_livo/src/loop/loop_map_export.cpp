#include "loop_map_export.h"
#include "sparse_voxel_filter.h"
#include <pcl/io/pcd_io.h>

namespace sa_loop {
LoopMapExporter::LoopMapExporter(std::filesystem::path path, double voxel, Publish publish)
    : path_(std::move(path)), voxel_(voxel), publish_(std::move(publish)),
      worker_(&LoopMapExporter::run, this) {}

LoopMapExporter::~LoopMapExporter() { stopAndJoin(); }

void LoopMapExporter::submit(MapSnapshot snapshot) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  if (closing_) throw std::logic_error("Map exporter is already closed");
  pending_ = std::move(snapshot);
  ready_.notify_one();
}

void LoopMapExporter::stopAndJoin() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  ready_.notify_one();
  if (worker_.joinable()) worker_.join();
}

void LoopMapExporter::finish() {
  stopAndJoin();
  if (failure_) std::rethrow_exception(failure_);
}

void LoopMapExporter::run() {
  try {
    for (;;) {
      MapSnapshot current;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [&]{ return closing_ || pending_; });
        if (!pending_) return;
        current = std::move(*pending_);
        pending_.reset();
      }
      render(current);
    }
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_ = std::current_exception();
    pending_.reset();
  }
}

void LoopMapExporter::render(const MapSnapshot& snapshot) {
  Cloud world;
  for (const auto& source : snapshot.submaps) {
    if (source.empty_planes && std::filesystem::file_size(source.path) < 256) continue;
    Cloud local;
    if (pcl::io::loadPCDFile(source.path, local) < 0)
      throw std::runtime_error("Cannot read submap " + source.path);
    for (auto p : local) {
      const Eigen::Vector3d v = source.optimized * p.getVector3fMap().cast<double>();
      p.x = v.x(); p.y = v.y(); p.z = v.z();
      world.push_back(p);
    }
  }
  auto map = yh_livo::sparseVoxelFilter(world, voxel_);
  if (!map.empty()) {
    const auto temporary = path_.string() + ".part";
    try {
      if (pcl::io::savePCDFileBinary(temporary, map) < 0)
        throw std::runtime_error("Cannot write optimized map " + temporary);
      std::filesystem::rename(temporary, path_);
    } catch (...) {
      std::error_code ec;
      std::filesystem::remove(temporary, ec);
      throw;
    }
  }
  publish_(snapshot.header, map);
}
}
