// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "offline_mapping.h"
#include <algorithm>
#include <stdexcept>

namespace sa_offline {
// The online synchronizer takes [previous image, current image). A point
// precisely at the last cut has no committed owner in this recording.
inline auto pointOwner(const std::vector<State>& frames,Time stamp) {
  return std::upper_bound(frames.begin(),frames.end(),stamp,
      [](Time t,const State& frame){return t<frame.stamp;});
}

// Check every original camera event against the committed pose stream.
// Missing internal events (including rejected estimates) leave a gap of
// unknown admission. Never let the following frame absorb that interval.
inline bool consumeImage(const std::vector<State>& frames,size_t next,Time header) {
  if(next==frames.size() || (next==0 && header<frames.front().header)) return false;
  if(frames.at(next).header!=header)
    throw std::runtime_error("uncommitted internal image interval at "+std::to_string(header));
  return true;
}

inline Time imageKeyframe(const std::vector<State>& frames,Time header,Time corrected) {
  auto it=std::lower_bound(frames.begin(),frames.end(),corrected,
      [](const State& frame,Time t){return frame.stamp<t;});
  if(it==frames.end() || it->stamp!=corrected || it->header!=header)
    throw std::runtime_error("image landmark clock mismatch");
  return it->stamp;
}
} // namespace sa_offline
