// SPDX-License-Identifier: GPL-2.0-only
#include "map_evidence.h"
#include "btc_place_index.h"
#include "localization.h"
#include "sparse_voxel_filter.h"
#include "registration_features.h"
#include "localization_index.h"
#include <tbb/global_control.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/common/common.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <cstring>
#include <stdexcept>

namespace sa_localization {
namespace {
// A gap wider than a complete query's diameter separates independent places.
// Work on the original samples: a world-anchored voxel grid changes when the
// same structure is translated by a nonintegral number of voxel cells.
void localTargets(const Cloud& raw,const Config& cfg,std::vector<detail::LocalTarget>& targets) {
  const size_t minimum=static_cast<size_t>(cfg.min_query_points);
  if(raw.size()<minimum) return;
  int axis=-1;
  double gap=2.*cfg.query_radius;
  float cut=0.f;
  for(int dim=0;dim<3 && raw.size()>=2*minimum;++dim) {
    std::vector<float> values;
    values.reserve(raw.size());
    for(const auto& p:raw) values.push_back(p.data[dim]);
    std::sort(values.begin(),values.end());
    for(size_t i=minimum;i<=values.size()-minimum;++i) {
      const double separation=double(values[i])-values[i-1];
      if(separation>gap) {gap=separation;axis=dim;cut=values[i];}
    }
  }
  if(axis>=0) {
    Cloud left,right;
    for(const auto& p:raw) (p.data[axis]<cut?left:right).push_back(p);
    localTargets(left,cfg,targets);
    localTargets(right,cfg,targets);
    return;
  }
  Eigen::Vector3d origin=Eigen::Vector3d::Zero();
  for(const auto& p:raw) origin+=p.getVector3fMap().cast<double>();
  origin/=double(raw.size());
  Cloud local;
  local.reserve(raw.size());
  for(const auto& p:raw) {
    pcl::PointXYZ q;
    q.getVector3fMap()=(p.getVector3fMap().cast<double>()-origin).cast<float>();
    local.push_back(q);
  }
  auto coarse=filteredCloud(filteredCloud(local,cfg.fine_resolution),cfg.kiss_resolution);
  targets.push_back({Cloud::ConstPtr(new Cloud(std::move(coarse))),origin});
}
}
void Config::validate() const {
  if(btc_top_k<1) throw std::invalid_argument("btc_top_k must be positive");
  if(!btc_index_path.empty() && btc_index_path!="auto" && (gravity_search || !map_index_path.empty()))
    throw std::invalid_argument("explicit BTC index conflicts with gravity_search or map_index_path");
  if(((async_verify_en || direction_check_en) && !multi_hypothesis_en) || (cross_view_en && !direction_check_en))
    throw std::invalid_argument("incompatible localization mode");
  if(!std::isfinite(full_scan_max_age) || full_scan_max_age<=0.)
    throw std::invalid_argument("invalid full scan evidence lifetime");
  if (!std::isfinite(tracking_support_seconds) || tracking_support_seconds < 0)
    throw std::invalid_argument("invalid tracking support duration");
  const double positive[] = {map_sigma, kiss_resolution, fine_resolution, query_radius,
    tile_size, tile_stride, correspondence_distance, rmse_max, gravity_max_deg, observability_ratio,
    verify_translation, verify_rotation_deg, ambiguity_overlap, ambiguity_rmse, match_timeout,
    retry_delay, motion_imu_gap, motion_parallax, motion_local_scale, query_image_seconds,
    stationary_seconds, stationary_translation, stationary_rotation_deg, gyro_max,
    gyro_std_max, acc_std_max, sensor_timeout, bad_seconds, no_observation_seconds, low_lidar_seconds,
    good_seconds, recovering_seconds, tracking_min_ratio, good_min_ratio, bad_rms, visual_q_min,
    max_position_variance, max_rotation_variance, reset_rotation_std_deg, reset_position_std,
    reset_velocity_std, reset_exposure_std, reset_gyro_bias_std, reset_acc_bias_std, reset_gravity_std};
  for (double value : positive)
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("localization parameters must be finite and positive");
  if (kiss_resolution < 0.005 || tile_size < tile_stride + 2 * query_radius || tile_size/tile_stride>4 ||
      overlap_min <= 0 || overlap_min > 1 || !std::isfinite(overlap_min) ||
      good_min_ratio > 1 || tracking_min_ratio > good_min_ratio || threads < 1 ||
      min_inliers < 3 || min_query_points < min_inliers || max_attempts < 1 || whole_map_max_voxels < 0 ||
      stationary_frames < 2 || recovering_frames < 1 || max_lidar_buffer < 2 || max_imu_buffer < 2 ||
      tracking_min_matches < 1 || good_min_matches < tracking_min_matches ||
      query_image_capacity<1 || motion_local_scale<1. || frame_id.empty() || calibration_id.empty())
    throw std::invalid_argument("invalid localization configuration (including tile coverage)");
}

MapMetadata MapMetadata::load(const std::string& path) {
  const auto yaml = YAML::LoadFile(path);
  if (yaml["units"].as<std::string>() != "m") throw std::invalid_argument("map units must be m");
  MapMetadata result;
  result.frame_id = yaml["frame_id"].as<std::string>();
  result.version = yaml["version"].as<std::string>();
  result.calibration_id = yaml["calibration_id"].as<std::string>();
  const auto gravity = yaml["gravity"].as<std::vector<double>>();
  if (gravity.size() != 3) throw std::invalid_argument("map gravity requires three components");
  result.gravity = Eigen::Vector3d(gravity[0], gravity[1], gravity[2]);
  if (!result.gravity.allFinite() || std::abs(result.gravity.norm() - 9.81) > 0.5 ||
      result.frame_id.empty() || result.version.empty() || result.calibration_id.empty())
    throw std::invalid_argument("invalid map metadata");
  return result;
}
void MapMetadata::save(const std::string& path) const {
  YAML::Emitter yaml;
  yaml << YAML::BeginMap << YAML::Key << "units" << YAML::Value << "m"
       << YAML::Key << "frame_id" << YAML::Value << frame_id
       << YAML::Key << "version" << YAML::Value << version
       << YAML::Key << "calibration_id" << YAML::Value << calibration_id
       << YAML::Key << "gravity" << YAML::Value << YAML::Flow << YAML::BeginSeq
       << gravity.x() << gravity.y() << gravity.z() << YAML::EndSeq << YAML::EndMap;
  std::ofstream stream(path);
  if (!stream || !(stream << yaml.c_str() << '\n')) throw std::runtime_error("cannot save map metadata: " + path);
}
Cloud filteredCloud(const Cloud& input, double resolution, double radius) {
  Cloud::Ptr finite(new Cloud);
  finite->reserve(input.size());
  for (const auto& point : input) {
    const auto p = point.getVector3fMap();
    if (p.allFinite() && (radius <= 0 || p.squaredNorm() <= radius * radius)) finite->push_back(point);
  }
  if (finite->empty()) return *finite;
  return sa_livo::sparseVoxelFilter(*finite, resolution);
}
PriorMapManager::PriorMapManager(const Config& config, const MapMetadata& metadata, const Cloud& input)
    : metadata_(metadata) {
  config.validate();
  if(metadata.version.empty() || !metadata.gravity.allFinite() || std::abs(metadata.gravity.norm()-9.81)>0.5)
    throw std::invalid_argument("invalid prior map gravity/version");
  if (metadata.frame_id != config.frame_id || metadata.calibration_id != config.calibration_id)
    throw std::invalid_argument("map frame/calibration_id does not match localization configuration");
  index_binding_=detail::index_io::binding(config,metadata,input);
  cloud_.reset(new Cloud(filteredCloud(input, config.fine_resolution)));
  if (cloud_->size() < size_t(config.min_query_points)) throw std::invalid_argument("prior map is empty or too small");
  std::string btc_path=config.btc_index_path;
  if(btc_path=="auto") {
    btc_path=config.map_path+".btc";
    if(config.map_path.empty() || !config.map_index_path.empty() || config.gravity_search ||
       !std::filesystem::exists(btc_path)) btc_path.clear();
  }
  if(!btc_path.empty()) {
    btc_index_=BtcPlaceIndex::load(btc_path,config.map_path);
    // KISS features are computed only for the submaps selected by BTC.
    feature_index_=std::make_shared<detail::MapFeatureIndex>();
    return;
  }
  pcl::PointXYZ low, high;
  pcl::getMinMax3D(*cloud_, low, high);
  const Eigen::Vector3d min = low.getVector3fMap().cast<double>();
  const Eigen::Vector3d max = high.getVector3fMap().cast<double>();
  Cloud::Ptr coarse(new Cloud(filteredCloud(*cloud_, config.kiss_resolution)));
  // A few distant returns can span hundreds of metres while the entire map
  // still fits into one KISS search. Splitting it replicates dense regions in
  // overlapping tiles and can exhaust the query deadline. Retain every point
  // and the existing residual-footprint search for competing places.
  if ((max - min).maxCoeff() <= config.tile_size ||
      coarse->size() <= static_cast<size_t>(config.whole_map_max_voxels)) {
    tiles_.push_back(coarse);
    prepareFeatureIndex(config,config.whole_map_max_voxels>0 ? &input : nullptr);
    return;
  }
  // A grid cell is covered by every centre within query_radius of its boundary.
  // Size >= stride + 2*query_radius guarantees coverage of a query-sized sphere.
  using Key = std::tuple<int, int, int>;
  std::map<Key, Cloud::Ptr> buckets;
  const double half = config.tile_size * 0.5;
  for (const auto& point : *coarse) {
    const Eigen::Vector3d p = point.getVector3fMap().cast<double>();
    Eigen::Array3i first = ((p.array() - half - min.array()) / config.tile_stride).ceil().cast<int>();
    Eigen::Array3i last = ((p.array() + half - min.array()) / config.tile_stride).floor().cast<int>();
    for (int x = first.x(); x <= last.x(); ++x)
      for (int y = first.y(); y <= last.y(); ++y)
        for (int z = first.z(); z <= last.z(); ++z) {
          auto& bucket = buckets[Key(x,y,z)];
          if (!bucket) bucket.reset(new Cloud);
          bucket->push_back(point);
        }
  }
  for (const auto& bucket : buckets) {
    auto tile = filteredCloud(*bucket.second, config.kiss_resolution);
    if (tile.size() >= size_t(config.min_query_points)) tiles_.push_back(Cloud::ConstPtr(new Cloud(std::move(tile))));
  }
  if (tiles_.empty()) throw std::invalid_argument("no usable map tiles");
  prepareFeatureIndex(config);
}
void PriorMapManager::prepareFeatureIndex(const Config& config,const Cloud* whole_input) {
  // Query-independent map preparation belongs to map loading. Bound its
  // threads too; the query's existing timeout still includes all query work.
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,config.threads);
  auto index=std::make_shared<detail::MapFeatureIndex>();index->resolution=config.kiss_resolution;
  // Only the legacy gravity-only mode can skip the 3D index.
  const bool gravity_only=config.gravity_search && !config.multi_hypothesis_en && config.map_index_path.empty();
  if(whole_input && !gravity_only) {
    Cloud finite;
    finite.reserve(whole_input->size());
    for(const auto& p:*whole_input) if(p.getVector3fMap().allFinite()) finite.push_back(p);
    localTargets(finite,config,index->local_targets);
    if(index->local_targets.size()>1) {
      tiles_.clear();
      for(const auto& local:index->local_targets) {
        auto world=local.coarse->makeShared();
        for(auto& point:*world)
          point.getVector3fMap()=(point.getVector3fMap().cast<double>()+local.origin).cast<float>();
        tiles_.push_back(world);
      }
    }
  }
  for(const auto& tile:tiles_) {
    Eigen::Vector3d center=Eigen::Vector3d::Zero();
    for(const auto& point:*tile) center+=point.getVector3fMap().cast<double>();
    tile_centers_.push_back(center/double(tile->size()));
  }
  if(gravity_only) {
    index->resolution=0.;
    feature_index_=std::move(index);
    return;
  }
  index->tiles.resize(tiles_.size());
  const bool cache=config.descriptor_cache || config.multi_hypothesis_en;
  const bool indexed=!config.map_index_path.empty();
  if(indexed) detail::index_io::read(config,index_binding_,*index,tiles_,tile_centers_,landmarks_);
  using Clock=std::chrono::steady_clock;
  auto& timing=index->preparation;
  for(size_t tile=0;tile<tiles_.size();++tile)
    for(size_t level=0;level<detail::feature_scales.size();++level) {
      if(!indexed) {
        const auto start=Clock::now();
        const double resolution=config.kiss_resolution*detail::feature_scales[level];
        index->tiles[tile][level]=index->local_targets.size()>1 ?
            detail::localTargetFeatures(index->local_targets[tile],resolution,3,cache) :
            detail::extractFeatures(*tiles_[tile],resolution,3,cache);
        ++timing.levels;
        timing.extraction_seconds+=std::chrono::duration<double>(Clock::now()-start).count();
      }
      const auto extracted=Clock::now();
      if(config.prewarm_descriptor_cache) {
        if(index->tiles[tile][level].index()) ++timing.indexes_built;
        timing.prewarm_seconds+=std::chrono::duration<double>(Clock::now()-extracted).count();
      }
    }
  feature_index_=std::move(index);
}
size_t PriorMapManager::btcPlaceCount() const {
  return btc_index_ ? btc_index_->size() : 0;
}
void PriorMapManager::writeIndex(const std::string& path,const std::vector<VisualLandmark>& landmarks) const {
  detail::index_io::write(path,index_binding_,*feature_index_,tiles_,tile_centers_,landmarks);
}
const RootPreparationTiming& PriorMapManager::rootPreparation() const {
  return feature_index_->preparation;
}
std::shared_ptr<PriorMapManager> PriorMapManager::load(const Config& config) {
  pcl::PCLPointCloud2 blob;
  if (pcl::io::loadPCDFile(config.map_path, blob) < 0) throw std::runtime_error("cannot load prior map: " + config.map_path);
  for (const std::string name : {"x", "y", "z"}) {
    bool found = false;
    for (const auto& field : blob.fields) found |= field.name == name && field.count == 1 &&
      (field.datatype == pcl::PCLPointField::FLOAT32 || field.datatype == pcl::PCLPointField::FLOAT64);
    if (!found) throw std::invalid_argument("PCD requires floating point x/y/z fields");
  }
  Cloud cloud;
  // Decode XYZ explicitly: PCL's typed conversion does not convert FLOAT64 fields to FLOAT32.
  const pcl::PCLPointField* fields[3]={nullptr,nullptr,nullptr};
  for(const auto& field:blob.fields) {
    if(field.name=="x")fields[0]=&field;
    if(field.name=="y")fields[1]=&field;
    if(field.name=="z")fields[2]=&field;
  }
  if(blob.is_bigendian)throw std::invalid_argument("big endian PCD is not supported");
  cloud.reserve(size_t(blob.width)*blob.height);
  for(size_t row=0;row<blob.height;++row)for(size_t col=0;col<blob.width;++col) {
    pcl::PointXYZ point;
    float* values[3]={&point.x,&point.y,&point.z};
    for(int i=0;i<3;++i) {
      const size_t offset=row*blob.row_step+col*blob.point_step+fields[i]->offset;
      const size_t bytes=fields[i]->datatype==pcl::PCLPointField::FLOAT64 ? 8 : 4;
      if(offset+bytes>blob.data.size())throw std::invalid_argument("truncated PCD data");
      if(bytes==8){double value;std::memcpy(&value,blob.data.data()+offset,8);*values[i]=float(value);}
      else std::memcpy(values[i],blob.data.data()+offset,4);
    }
    cloud.push_back(point);
  }
  auto map=std::make_shared<PriorMapManager>(config, MapMetadata::load(config.metadata_path), cloud);
  if(config.direction_check_en || config.cross_view_en || !config.evidence_path.empty() || !config.evidence_sha256.empty())
    map->evidence_=MapEvidence::load(config);
  return map;
}
double rotationDistance(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle();
}
bool validTransform(const Eigen::Isometry3d& t) {
  return t.matrix().allFinite() && std::abs(t.linear().determinant() - 1.0) < 1e-4 &&
    (t.linear().transpose() * t.linear() - Eigen::Matrix3d::Identity()).norm() < 1e-4;
}
} // namespace sa_localization
