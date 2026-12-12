// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "localization.h"
#include <opencv2/core/mat.hpp>
#include <map>
#include <set>
#include <unordered_map>

namespace sa_localization {
enum class RayVote { Unknown, Support, Conflict };
struct MapEvidence {
  using Vec = Eigen::Vector3d;
  using Id = std::pair<uint64_t,uint64_t>;
  std::vector<VisualLandmark> landmarks;
  // The v2 mask is learned only from admitted outbound cameras. A v1
  // bundle has no mask and keeps its original retrieval path.
  cv::Mat visual_mask;
  bool canonical_views=false;
  bool touchesSurface(const Vec& point) const;
  bool sameSurfaceSide(const Vec& point,const Vec& origin,const Vec& observer) const;
  std::vector<VisualLandmark> retrieve(const cv::Mat& descriptors) const;
  void addView(uint64_t image,uint64_t landmark,const VisualLandmark& view);
  void addRay(const Vec& origin,const Vec& endpoint,uint64_t scan=0,uint64_t index=0);
  RayVote probe(const Vec& origin,const Vec& endpoint,double tolerance,
                double* residual=nullptr) const;
  void save(const Config& config,const std::string& path) const;
  static std::string digest(const std::string& path);
  static std::shared_ptr<const MapEvidence> load(const Config& config);
  const auto& observations() const {return observations_;}
  size_t size() const {return rays_.size();}
private:
  void indexViews();
  std::unordered_map<uint32_t,std::vector<uint32_t>> words_;
  struct Ray {Eigen::Vector3f origin,endpoint;Id source;uint32_t next_near=0;};
  struct Cell {
    // 1-based representative rays. Distinct observations are saturated at two.
    uint32_t hit=0,free=0,near_hit=0;
    bool solid=false,empty=false;
  };
  std::vector<Ray> rays_;
  std::set<Id> sources_,views_;
  std::vector<Id> observations_;
  std::unordered_map<uint64_t,Cell> cells_;
};
} // namespace sa_localization
