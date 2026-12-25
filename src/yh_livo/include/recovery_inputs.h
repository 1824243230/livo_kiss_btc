// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <set>
#include <map>
#include <unordered_set>
#include <tuple>
#include <string>
#include <stdexcept>
#include <vector>

namespace yh_livo {
struct RecoveryConfig {
  std::string mode="off", stage;
  int candidates=128, accepted=24, references=5;
  double max_age=2., weak=1., release=1.5;
  bool active() const { return mode=="active"; }
  bool enabled() const { return mode!="off"; }
  bool visual() const { return stage!="selection"; }
  bool increment() const { return stage=="increment" || stage=="joint"; }
  void validate(bool supported) const {
    if((enabled() && (!supported || (mode!="shadow" && !active()) || stage.empty())) ||
       (!stage.empty() && stage!="selection" && stage!="plane" && !increment()) ||
       candidates<1 || candidates>128 || accepted<1 || accepted>std::min(candidates,24) ||
       references<1 || references>5 || !(max_age>0. && max_age<=2.) ||
       !(weak>0. && release>weak && std::isfinite(release)))
      throw std::invalid_argument("Invalid saif/recovery configuration or unsupported input mode");
  }
  template<class State> void apply(State& base,const State& trial) const {
    if(active()) base=trial;
  }
};

// Index is in the unsorted PointCloud2, before filtering and deskew.
struct RecoveryEcho {
  uint64_t scan_ns,index;
  int ring;
  int64_t stamp_ns;
  Eigen::Vector3d point;
  double intensity=0.;
  bool intensity_valid=false;
  double distance=0.;
  Eigen::Vector3d ray=Eigen::Vector3d::Zero();
};
struct RecoveryVoxels {
  using Source=std::pair<uint64_t,size_t>;
  using Cell=std::array<int64_t,3>;
  std::map<Cell,std::vector<Source>> support;
  std::map<uint64_t,std::unordered_set<size_t>> seen;
  bool add(Cell key,Source source) {
    if(!source.first || source.second%3!=0 || !seen[source.first].insert(source.second).second)
      return false;
    support[key].push_back(source);
    return true;
  }
};

class RecoveryInputs {
  std::vector<RecoveryEcho> pending_;
  int64_t consumed_=0;
public:
  // Original indices follow the same stable time permutation as pl_surf.
  bool corridor=false,collect_aux=true;
  using TimedIndex=std::pair<float,size_t>;
  std::map<uint64_t,std::vector<TimedIndex>> regular;
  void sortScan(uint64_t scan) {
    auto& v=regular[scan];
    std::stable_sort(v.begin(),v.end(),[](const auto& a,const auto& b){return a.first<b.first;});
  }
  size_t checkpoint() const { return pending_.size(); }
  void rollback(size_t size) { if(size<=pending_.size()) pending_.resize(size); }
  void clear() { pending_.clear(); regular.clear(); consumed_=0; }
  void append(const RecoveryEcho& e,int stride) {
    if(!collect_aux || (corridor && e.ring>=16) || stride!=3 || e.index%3!=1 || !e.scan_ns || e.stamp_ns<consumed_ ||
       e.stamp_ns<int64_t(e.scan_ns) || e.ring<0 || !e.point.allFinite()) return;
    pending_.push_back(e);
  }
  std::vector<RecoveryEcho> take(double start,double end) {
    std::vector<RecoveryEcho> result;
    if(!std::isfinite(start) || !std::isfinite(end) || start>=end) { clear(); return result; }
    return takeNs(std::llround(start*1.e9),std::llround(end*1.e9));
  }
  std::vector<RecoveryEcho> takeNs(int64_t start,int64_t hi) {
    if(start>=hi) { clear(); return {}; }
    std::vector<RecoveryEcho> result;
    const int64_t lo=std::max(consumed_,start);
    auto keep=pending_.begin();
    for(const auto& e:pending_) {
      if(e.stamp_ns>=hi) *keep++=e;
      else if(e.stamp_ns>=lo) result.push_back(e);
    }
    consumed_=std::max(consumed_,hi);
    pending_.erase(keep,pending_.end());
    std::sort(result.begin(),result.end(),[](const auto& a,const auto& b) {
      return std::tie(a.stamp_ns,a.scan_ns,a.index)<std::tie(b.stamp_ns,b.scan_ns,b.index);
    });
    result.erase(std::unique(result.begin(),result.end(),[](const auto& a,const auto& b){
      return a.scan_ns==b.scan_ns && a.index==b.index;
    }),result.end());
    return result;
  }
};
// A fit accumulates the full Chebyshev shell, not just its centroid.
// Block every regular query and every earlier independent candidate.
class RecoveryCells {
  using Key=std::array<int64_t,3>;
  struct Region { Key center; int radius; };
  std::vector<Region> occupied_;
public:
  void block(Key key,int shell) { occupied_.push_back({key,shell}); }
  bool reserve(Key key,int shell) {
    if(shell<0 || shell>6) return false;
    for(const auto& entry:occupied_) {
      bool overlaps=true;
      const long double radius=shell+entry.radius;
      for(size_t j=0;j<3;++j)
        if(std::abs(static_cast<long double>(key[j])-entry.center[j])>radius) {
          overlaps=false; break;
        }
      if(overlaps) return false;
    }
    block(key,shell);
    return true;
  }
};
class RecoveryEvidence {
  using Key=std::pair<uint64_t,uint64_t>;
  std::set<Key> keys_;
public:
  bool claim(const std::vector<RecoveryEcho>& group) {
    std::set<Key> ids;
    for(const auto& e:group) {
      Key id{e.scan_ns,e.index};
      if(!id.first || id.second%3!=1 || keys_.count(id) || !ids.insert(id).second) return false;
    }
    keys_.insert(ids.begin(),ids.end());
    return !ids.empty();
  }
};
}
