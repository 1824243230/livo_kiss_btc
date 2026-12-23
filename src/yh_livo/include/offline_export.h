// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "offline_mapping.h"
#include <functional>

namespace sa_offline {
struct Count {
  size_t early=0,late=0,invalid=0,restricted=0,kept=0,rechecked=0;
};
struct Coverage {
  std::vector<Count> scans,frames;
};
using PointSink=std::function<void(const Source&,Time,const Vec3&,float)>;
Coverage reconstruct(const Recording& r,const Solution& solution,const PointSink& accept);
void verify(const Path& dir);
std::vector<State> readKeyframes(const Path& dir);
void checkLegacyHoldout(const Recording& r,const Path& map,const Path& destination);
void publish(const Recording& r,const Solution& solution,const Path& destination,
             const std::function<void(const Path&)>& beforeCommit={});
} // namespace sa_offline
