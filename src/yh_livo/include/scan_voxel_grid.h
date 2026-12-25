#pragma once
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/centroid.h>
#include <pcl/common/point_tests.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace yh_livo {
// Preserve PCL's normal scan path, with sparse indexing when its flattened
// 32-bit grid cannot represent a valid, wide-extent LiDAR scan.
class ScanVoxelGrid final : public pcl::VoxelGrid<pcl::PointXYZINormal> {
public:
  // Keep one complete, measured return per voxel instead of its centroid.
  void setClosestToCenter(bool enabled) { closest_to_center_=enabled; }

private:
  bool closest_to_center_=false;
  using Point=pcl::PointXYZINormal;
  using Cloud=pcl::PointCloud<Point>;
  using Key=std::array<std::int64_t,3>;
  struct Order {
    bool operator()(const Key& a,const Key& b) const {
      return std::tie(a[2],a[1],a[0])<std::tie(b[2],b[1],b[0]);
    }
  };
  struct Cell {
    pcl::CentroidPoint<Point> centroid;
    Eigen::Vector4f xyz=Eigen::Vector4f::Zero();
    std::size_t count=0;
  };
  Key key(const Point& point) const {
    Key result;
    for(int axis=0;axis<3;++axis) {
      const float scaled=point.data[axis]*inverse_leaf_size_[axis];
      const long double value=std::floor(static_cast<long double>(scaled));
      if(!std::isfinite(value) || value<std::numeric_limits<std::int64_t>::min() ||
         value>std::numeric_limits<std::int64_t>::max())
        throw std::overflow_error("scan voxel coordinate exceeds 64-bit range");
      result[axis]=static_cast<std::int64_t>(value);
    }
    return result;
  }
  void filterClosest(Cloud& output) const {
    if(!filter_field_name_.empty() || save_leaf_layout_)
      throw std::invalid_argument("closest scan voxel filtering does not support field limits or dense leaf layouts");
    struct Candidate {
      Key voxel;
      int index;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(indices_->size());
    for(int index:*indices_) {
      const auto& point=(*input_)[index];
      if(pcl::isFinite(point)) candidates.push_back({key(point),index});
    }
    // PCL orders cells with x changing fastest. Preserve the input order
    // within each cell so an exact distance tie picks the first return.
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b) {
      return Order{}(a.voxel,b.voxel);
    });
    output.clear();
    output.reserve(candidates.size());
    for(std::size_t begin=0;begin<candidates.size();) {
      const auto& voxel=candidates[begin].voxel;
      std::size_t end=begin+1;
      while(end<candidates.size() && candidates[end].voxel==voxel) ++end;
      if(end-begin>=min_points_per_voxel_) {
        int best=candidates[begin].index;
        if(end>begin+1) {
          Eigen::Vector3d center;
          for(int axis=0;axis<3;++axis)
            center[axis]=(static_cast<double>(voxel[axis])+0.5)*leaf_size_[axis];
          double nearest=std::numeric_limits<double>::infinity();
          for(std::size_t i=begin;i<end;++i) {
            const int index=candidates[i].index;
            const double d2=((*input_)[index].getVector3fMap().cast<double>()-center).squaredNorm();
            if(d2<nearest) { nearest=d2;best=index; }
          }
        }
        output.push_back((*input_)[best]);
      }
      begin=end;
    }
    output.width=static_cast<std::uint32_t>(output.size());output.height=1;output.is_dense=true;
  }
  void applyFilter(Cloud& output) override {
    for(int axis=0;axis<3;++axis)
      if(!std::isfinite(inverse_leaf_size_[axis]) || inverse_leaf_size_[axis]<=0)
        throw std::invalid_argument("scan voxel leaf size must be finite and positive");
    if(closest_to_center_) { filterClosest(output);return; }
    Eigen::Vector3f low=Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f high=-low;
    bool invalid=false;std::size_t valid=0;
    for(int index:*indices_) {
      const auto& point=(*input_)[index];
      if(!pcl::isFinite(point)){invalid=true;continue;}
      low=low.cwiseMin(point.getVector3fMap());high=high.cwiseMax(point.getVector3fMap());++valid;
    }
    if(valid==0){output.clear();output.height=1;output.is_dense=true;return;}
    bool sparse=invalid;long double extent_product=1,index_product=1;
    for(int axis=0;axis<3;++axis) {
      // Float operations match the PCL backend's bounding-box calculation.
      const float extent=(high[axis]-low[axis])*inverse_leaf_size_[axis];
      const long double first=std::floor(static_cast<long double>(low[axis]*inverse_leaf_size_[axis]));
      const long double last=std::floor(static_cast<long double>(high[axis]*inverse_leaf_size_[axis]));
      extent_product*=std::floor(static_cast<long double>(extent))+1;
      index_product*=last-first+1;
      sparse|=!std::isfinite(extent) || first<std::numeric_limits<std::int32_t>::min() ||
        last>std::numeric_limits<std::int32_t>::max();
    }
    sparse|=extent_product>std::numeric_limits<std::int32_t>::max() ||
      index_product>std::numeric_limits<std::int32_t>::max();
    if(!sparse){pcl::VoxelGrid<Point>::applyFilter(output);return;}
    if(!filter_field_name_.empty() || save_leaf_layout_)
      throw std::invalid_argument("sparse scan voxel filtering does not support field limits or dense leaf layouts");
    std::map<Key,Cell,Order> cells;
    for(int index:*indices_) {
      const auto& point=(*input_)[index];if(!pcl::isFinite(point))continue;
      auto& cell=cells[key(point)];cell.centroid.add(point);cell.xyz+=point.getVector4fMap();++cell.count;
    }
    output.clear();output.reserve(cells.size());
    for(const auto& entry:cells) {
      const auto& cell=entry.second;if(cell.count<min_points_per_voxel_)continue;
      Point point;
      if(downsample_all_data_)cell.centroid.get(point);
      else point.getVector4fMap()=cell.xyz/static_cast<float>(cell.count);
      output.push_back(point);
    }
    output.width=static_cast<std::uint32_t>(output.size());output.height=1;output.is_dense=true;
  }
};
}
