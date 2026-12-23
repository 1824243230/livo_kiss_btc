#pragma once
#include "localization.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <stdexcept>

namespace ncd_polar {
using Cloud=sa_localization::Cloud;
constexpr int rings=20, sectors=60, cells=rings*sectors;
struct Description {
  Eigen::Matrix3d level;
  std::array<float,cells*2> data{};
};

inline Description describe(const Cloud& cloud,const Eigen::Vector3d& gravity) {
  if (!gravity.allFinite() || gravity.norm()<1e-6) throw std::invalid_argument("invalid gravity");
  Description desc;
  desc.level=Eigen::Quaterniond::FromTwoVectors(gravity,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  std::array<float,cells> lo,hi;
  lo.fill(std::numeric_limits<float>::infinity());hi.fill(-std::numeric_limits<float>::infinity());
  for(const auto& point:cloud) {
    Eigen::Vector3d xyz=desc.level*point.getVector3fMap().cast<double>();
    double r=xyz.head<2>().norm();
    if (!xyz.allFinite() || r<1. || r>=40.) continue;
    int ring=std::min(rings-1,int(r/40.*rings));
    double angle=std::atan2(xyz.y(),xyz.x());
    if(angle<0) angle+=2*M_PI;
    int bin=ring*sectors+std::min(sectors-1,int(angle*sectors/(2*M_PI)));
    lo[bin]=std::min(lo[bin],float(xyz.z()));hi[bin]=std::max(hi[bin],float(xyz.z()));
  }
  double sum=0;
  for(int i=0;i<cells;++i) if(lo[i]<=hi[i]) {
    desc.data[i]=.5f; desc.data[i+cells]=std::min(8.f,hi[i]-lo[i])/8.f;
    sum+=.25+desc.data[i+cells]*desc.data[i+cells];
  }
  if(sum>0) for(auto& value:desc.data) value/=std::sqrt(sum);
  return desc;
}

struct Entry {int id;Eigen::Isometry3d anchor;Description desc;};
struct Place {int id;double score;Eigen::Isometry3d seed;};
struct Ranking {std::vector<Place> places;bool truncated=false;};
inline std::string decision(bool complete,bool truncated,size_t observations,int survivors) {
  if(!complete) return "incomplete";
  if(truncated || observations!=4) return "insufficient";
  if(!survivors) return "rejected";
  return survivors==1?"unique":"ambiguous";
}
inline Ranking rank(const std::vector<Entry>& map,const Description& query,size_t limit,double separation) {
  if (!limit || separation<=0) throw std::invalid_argument("invalid ranking policy");
  std::vector<Place> all;
  for(const auto& entry:map) {
    int shift=0;double best=0.;
    for(int yaw=0;yaw<sectors;++yaw) {
      double dot=0.;
      for(int row=0;row<rings*2;++row) {
        auto q=query.data.data()+row*sectors;
        auto m=entry.desc.data.data()+row*sectors;
        for(int i=0;i<sectors-yaw;++i) dot+=q[i]*m[i+yaw];
        for(int i=sectors-yaw;i<sectors;++i) dot+=q[i]*m[i+yaw-sectors];
      }
      if(dot>best) {best=dot;shift=yaw;}
    }
    if(best<=0.) continue;
    auto seed=entry.anchor;
    seed.linear()=entry.anchor.linear()*entry.desc.level.transpose()*
        Eigen::AngleAxisd(2*M_PI*shift/sectors,Eigen::Vector3d::UnitZ()).toRotationMatrix()*query.level;
    all.push_back({entry.id,best,seed});
  }
  std::stable_sort(all.begin(),all.end(),[](const auto& a,const auto& b){return a.score>b.score;});
  Ranking result;
  for(const auto& p:all) {
    if(std::any_of(result.places.begin(),result.places.end(),[&](const auto& other) {
      return (p.seed.translation()-other.seed.translation()).norm()<separation;
    })) continue;
    if(result.places.size()==limit) {result.truncated=p.score>=.9*all.front().score;break;}
    result.places.push_back(p);
  }
  return result;
}
}
