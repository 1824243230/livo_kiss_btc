#pragma once
#include "loop_geometry.h"
#include <std_msgs/Header.h>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

namespace sa_loop {
struct MapSnapshot {
  struct Submap {
    std::string path;
    Pose optimized;
    bool empty_planes;
  };
  std_msgs::Header header;
  std::vector<Submap> submaps;
};

// One writer owns the output file. A newer graph supersedes a pending render.
class LoopMapExporter {
public:
  using Publish = std::function<void(const std_msgs::Header&, const Cloud&)>;
  LoopMapExporter(std::filesystem::path path, double voxel, Publish publish);
  ~LoopMapExporter();
  void submit(MapSnapshot snapshot);
  void finish();
private:
  void stopAndJoin();
  void run();
  void render(const MapSnapshot& snapshot);
  std::filesystem::path path_;
  double voxel_;
  Publish publish_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<MapSnapshot> pending_;
  bool closing_ = false;
  std::exception_ptr failure_;
  std::thread worker_;
};
}
