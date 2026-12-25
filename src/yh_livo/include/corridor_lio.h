// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "corridor_laser.h"
#include <atomic>
#include <fstream>
#include <stdexcept>

namespace yh_livo {
struct CorridorMode {
  std::string mode="off";
  bool zero_visual=false;
  bool on() const {return mode!="off";}
  bool structure() const {return mode=="structure" || mode=="combined" || mode=="shadow";}
  bool intensity() const {return mode=="intensity" || mode=="combined" || mode=="shadow";}
  bool auxiliary() const {return structure() || intensity();}
  void validate(bool supported,bool old) const {
    if((on() && (!supported || old)) ||
       (on() && !auxiliary() && mode!="project" && mode!="control" && mode!="baseline") ||
       (zero_visual && mode!="combined" && mode!="baseline") || (!zero_visual && mode=="baseline"))
      throw std::invalid_argument("Invalid saif/corridor_lio/mode, zero_visual or conflicting input");
  }
};
struct CorridorLio {
  CorridorMode mode;
  RecoveryInputs inputs;
  std::atomic<uint64_t> input_epoch{0};
  uint64_t epoch=0,revision=0,event=0,segment=0,last=0,started=0,committed=0,imu_ns=0;
  std::vector<RecoveryEcho> echoes;
  std::vector<RecoveryVoxels::Source> ordered;
  RecoveryWindow window,trial;
  std::map<uint64_t,LaserFrame> frames;
  LaserFrame frame;
  LaserMatches matches;
  RecoveryUpdate update;
  std::ofstream events,sources;
  bool bootstrap=false,valid=false;
  double visual=0.,rhs=0.,quality=0.,delta=0.;
  void reset() {
    window.clear(); trial.clear(); frames.clear(); last=0; valid=false;
    echoes.clear();++segment;
  }
};
}
