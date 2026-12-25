// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "recovery_geometry.h"
#include "recovery_inputs.h"
#include "recovery_visual.h"
#include "recovery_window.h"
#include <atomic>
#include <fstream>
#include <map>

namespace yh_livo {
struct RecoveryHistory {
  RecoveryWindow window;
  RecoveryGeometry geometry;
  struct Frame {
    RecoveryVisual::Reference ref;
    std::vector<std::vector<RecoveryEcho>> support;
  };
  std::map<uint64_t,Frame> frames;
  cv::Mat stationary;
  void purge();
};

struct CorridorRecovery {
  RecoveryConfig config;
  RecoveryInputs inputs;
  RecoveryHistory history, trial;
  RecoveryEvidence evidence;
  std::vector<RecoveryVoxels::Source> ordered;
  RecoveryVoxels regular;
  WeakSubspace weak;
  RecoveryUpdate update;
  std::vector<RecoveryEcho> echoes;
  std::vector<Eigen::Vector3d> camera_points;
  std::vector<int> rings;
  cv::Mat mask;
  std::vector<RelativeObservation> factors;
  std::ofstream events, sources;
  std::atomic<uint64_t> input_epoch{0};
  uint64_t epoch=0, revision=0, segment=0, imu_ns=0, point_ns=0, event=0;
  int64_t started=0,committed=0;
  RecoveryVisual::Stats rejections;
  int geometric=0, visual=0, attempted=0, invalid=0, ambiguous=0, candidate_budget=0;
  std::string reason;
  bool valid=false;
  void reset();
  void record(uint64_t id,const std::vector<RecoveryEcho>& group,const char* role,
              uint64_t reference=0, const Eigen::Vector2d& pixel=Eigen::Vector2d::Constant(-1.));
};
} // namespace yh_livo
