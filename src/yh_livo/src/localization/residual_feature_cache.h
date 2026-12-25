#pragma once
#include "registration_features.h"
#include <cstring>
#include <list>

namespace sa_localization::detail {
// Each cache belongs to one immutable PriorMapManager and one software version.
struct ResidualFeatureCache {
  struct Entry {
    uint64_t id,digest;
    Cloud::ConstPtr points;
    size_t level;
    double resolution;
    int minimum,threads;
    bool descriptors;
    std::shared_ptr<const FeatureSet> features;
  };
  std::mutex mutex;
  std::list<Entry> entries;
  uint64_t next_id=1;
  size_t retained_points=0;
  static uint64_t digest(const Cloud& cloud) {
    uint64_t hash=1469598103934665603ULL;
    for(const auto& point:cloud) for(int axis=0;axis<3;++axis) {
      uint32_t bits;
      std::memcpy(&bits,&point.data[axis],sizeof(bits));
      hash=(hash^bits)*1099511628211ULL;
    }
    return hash;
  }
  static bool equal(const Cloud& a,const Cloud& b) {
    return a.size()==b.size() && std::equal(a.begin(),a.end(),b.begin(),[](const auto& p,const auto& q){
      return !std::memcmp(p.data,q.data,3*sizeof(float));
    });
  }
  std::shared_ptr<const FeatureSet> get(Cloud::ConstPtr cloud,uint64_t hash,size_t level,double resolution,
      const Config& cfg,const std::function<bool()>& expired,uint64_t& id,bool& hit) {
    std::lock_guard<std::mutex> lock(mutex);
    if(expired()) return {};
    for(auto it=entries.begin();it!=entries.end();++it) {
      if(it->digest==hash && it->level==level && it->resolution==resolution &&
         it->minimum==cfg.min_query_points && it->threads==cfg.threads &&
         it->descriptors==cfg.descriptor_cache && equal(*it->points,*cloud)) {
        id=it->id;hit=true;entries.splice(entries.begin(),entries,it);
        return entries.front().features;
      }
    }
    auto features=std::make_shared<FeatureSet>(extractFeatures(*cloud,resolution,cfg.min_query_points,cfg.descriptor_cache));
    if(expired()) return {};
    hit=false;id=next_id++;
    entries.push_front({id,hash,cloud,level,resolution,cfg.min_query_points,cfg.threads,cfg.descriptor_cache,features});
    retained_points+=cloud->size();
    while(entries.size()>192 || retained_points>3000000) {
      retained_points-=entries.back().points->size();entries.pop_back();
    }
    return features;
  }
};
}
