#pragma once
#include "localization.h"
#include <kiss_matcher/KISSMatcher.hpp>
#include <array>
#include <mutex>
#include <kiss_matcher/ROBINMatching.hpp>

namespace sa_localization {
namespace detail {
inline constexpr std::array<double,3> feature_scales{{1.,1.5,2.}};
struct FeatureIndexSlot {
  std::once_flag initialized;
  std::unique_ptr<kiss_matcher::ROBINMatching::DescriptorIndex> index;
};
struct FeatureSet {
  size_t input_points=0;
  Points keypoints;
  std::vector<Eigen::VectorXf> descriptors;
  std::shared_ptr<FeatureIndexSlot> slot;

  const kiss_matcher::ROBINMatching::DescriptorIndex* index() const {
    if (!slot || descriptors.empty()) return nullptr;
    std::call_once(slot->initialized,[this] {
      slot->index=std::make_unique<kiss_matcher::ROBINMatching::DescriptorIndex>(descriptors);
    });
    return slot->index.get();
  }
};
struct LocalTarget {
  Cloud::ConstPtr coarse;
  Eigen::Vector3d origin;
};
struct MapFeatureIndex {
  double resolution=0;
  std::vector<std::array<FeatureSet,3>> tiles;
  std::vector<LocalTarget> local_targets;
  RootPreparationTiming preparation;
};
inline Points cloudPoints(const Cloud& cloud) {
  Points result;result.reserve(cloud.size());
  for(const auto& point:cloud)result.push_back(point.getVector3fMap());
  return result;
}
inline FeatureSet extractFeatures(const Cloud& cloud,double resolution,int minimum,bool cache=false) {
  const auto sampled=filteredCloud(cloud,resolution);
  FeatureSet features;features.input_points=sampled.size();
  if(sampled.size()<size_t(minimum))return features;
  const kiss_matcher::KISSMatcherConfig settings{float(resolution)};
  kiss_matcher::FasterPFH extractor(settings.normal_radius_,settings.fpfh_radius_,settings.thr_linearity_);
  extractor.setInputCloud(cloudPoints(sampled));
  extractor.ComputeFeature(features.keypoints,features.descriptors);
  if(cache && !features.descriptors.empty()) features.slot=std::make_shared<FeatureIndexSlot>();
  return features;
}
inline FeatureSet localTargetFeatures(const LocalTarget& target,double resolution,int minimum,bool cache) {
  auto features=extractFeatures(*target.coarse,resolution,minimum,cache);
  for(auto& point:features.keypoints) point=(point.cast<double>()+target.origin).cast<float>();
  return features;
}
}
}
