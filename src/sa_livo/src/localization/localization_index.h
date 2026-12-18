// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "registration_features.h"
#include <openssl/evp.h>
#include <cstdio>
#include <stdexcept>

// Binary v1: SHA-256 binding, tile coverage (count and centre), three KISS
// levels per tile, optional ORB landmarks, SHA-256 over all preceding bytes.
// Fixed-width native scalars only. A different endian/schema fails the binding.
// Do not serialize PCL/Eigen padding, pointers or mutable descriptor trees.
namespace sa_localization::detail {
namespace index_io {
using Digest=std::array<unsigned char,32>;
inline void check(bool ok,const char* why) {
  if(!ok) throw std::runtime_error(std::string("localization index: ")+why);
}
class Hash {
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx_{EVP_MD_CTX_new(),EVP_MD_CTX_free};
public:
  Hash(){check(ctx_ && EVP_DigestInit_ex(ctx_.get(),EVP_sha256(),nullptr)==1,"SHA-256 init");}
  void add(const void* data,size_t n){check(EVP_DigestUpdate(ctx_.get(),data,n)==1,"SHA-256 update");}
  Digest finish(){
    Digest result;
    unsigned int n=0;
    check(EVP_DigestFinal_ex(ctx_.get(),result.data(),&n)==1 && n==result.size(),"SHA-256 final");
    return result;
  }
};
inline Digest binding(const Config& cfg,const MapMetadata& meta,const Cloud& input) {
  Hash hash;
  const auto field=[&](const std::string& s) {
    uint64_t n=s.size();
    hash.add(&n,sizeof(n));hash.add(s.data(),s.size());
  };
  field("sa_localization/KISS-FPFH33/ORB256/v1");
  field(meta.version);field(meta.frame_id);field(meta.calibration_id);
  hash.add(meta.gravity.data(),3*sizeof(double));
  const double parameters[]={cfg.fine_resolution,cfg.kiss_resolution,cfg.query_radius,cfg.tile_size,
    cfg.tile_stride,double(cfg.min_query_points),double(cfg.whole_map_max_voxels)};
  hash.add(parameters,sizeof(parameters));
  hash.add(feature_scales.data(),feature_scales.size()*sizeof(double));
  // Bind all XYZ samples before voxelisation, including samples that share a cell.
  for(const auto& p:input) hash.add(p.data,3*sizeof(float));
  return hash.finish();
}
constexpr int bins=33;
inline bool valid(const VisualLandmark& landmark) {
  return landmark.position.allFinite() && landmark.camera_position.allFinite() &&
         (landmark.camera_position-landmark.position).squaredNorm()>1e-12;
}
using File=std::unique_ptr<std::FILE,decltype(&std::fclose)>;
inline void write(const std::string& path,const Digest& identity,const MapFeatureIndex& index,
                  const std::vector<Cloud::ConstPtr>& tiles,const std::vector<Eigen::Vector3d>& centers,
                  const std::vector<VisualLandmark>& landmarks) {
  check(!tiles.empty() && index.tiles.size()==tiles.size(),"3D features unavailable");
  File file(std::fopen(path.c_str(),"wbx"),std::fclose);
  check(bool(file),"cannot create a new file");
  Hash hash;
  const auto emit=[&](const void* data,size_t n) {
    check(std::fwrite(data,1,n,file.get())==n,"write failed");
    hash.add(data,n);
  };
  const auto count=[&](uint64_t n){emit(&n,sizeof(n));};
  emit(identity.data(),identity.size());
  count(tiles.size());
  for(size_t t=0;t<tiles.size();++t) {
    count(tiles[t]->size());
    emit(centers[t].data(),3*sizeof(double));
    for(const auto& level:index.tiles[t]) {
      check(level.keypoints.size()==level.descriptors.size(),"inconsistent feature count");
      count(level.input_points);count(level.keypoints.size());
      for(size_t i=0;i<level.keypoints.size();++i) {
        const auto& desc=level.descriptors[i];
        check(level.keypoints[i].allFinite() && desc.size()==bins && desc.allFinite(),"invalid FPFH");
        emit(level.keypoints[i].data(),3*sizeof(float));emit(desc.data(),bins*sizeof(float));
      }
    }
  }
  count(landmarks.size());
  for(const auto& p:landmarks) {
    check(valid(p),"invalid visual landmark");
    emit(p.position.data(),3*sizeof(double));emit(p.camera_position.data(),3*sizeof(double));
    emit(p.descriptor.data(),p.descriptor.size());
  }
  const auto digest=hash.finish();
  check(std::fwrite(digest.data(),1,digest.size(),file.get())==digest.size(),"digest write failed");
  check(std::fclose(file.release())==0,"file close failed");
}
inline void read(const Config& cfg,const Digest& identity,MapFeatureIndex& index,
                 const std::vector<Cloud::ConstPtr>& tiles,std::vector<Eigen::Vector3d>& centers,
                 std::vector<VisualLandmark>& landmarks) {
  File file(std::fopen(cfg.map_index_path.c_str(),"rb"),std::fclose);
  check(bool(file),"cannot open requested file");
  Hash hash;
  const auto readBytes=[&](void* data,size_t n) {
    check(std::fread(data,1,n,file.get())==n,"truncated file");
    hash.add(data,n);
  };
  const auto count=[&](){uint64_t n;readBytes(&n,sizeof(n));return n;};
  Digest stored;
  readBytes(stored.data(),stored.size());
  check(stored==identity,"map, calibration, version or resolution mismatch");
  check(count()==tiles.size(),"tile count mismatch");
  for(size_t t=0;t<tiles.size();++t) {
    check(count()==tiles[t]->size(),"tile support mismatch");
    Eigen::Vector3d center;
    readBytes(center.data(),3*sizeof(double));
    check(center==centers[t],"tile coverage mismatch");
    centers[t]=center;
    for(auto& level:index.tiles[t]) {
      const auto sampled=count(),n=count();
      check(sampled<=tiles[t]->size() && n<=sampled,"invalid feature count");
      level.input_points=sampled;
      level.keypoints.resize(n);
      level.descriptors.resize(n);
      for(size_t i=0;i<n;++i) {
        auto& desc=level.descriptors[i];
        desc.resize(bins);
        readBytes(level.keypoints[i].data(),3*sizeof(float));readBytes(desc.data(),bins*sizeof(float));
        check(level.keypoints[i].allFinite() && desc.allFinite(),"non-finite feature");
      }
      if((cfg.descriptor_cache || cfg.multi_hypothesis_en) && n)
        level.slot=std::make_shared<FeatureIndexSlot>();
    }
  }
  const auto n=count();
  for(uint64_t i=0;i<n;++i) {
    VisualLandmark p;
    readBytes(p.position.data(),3*sizeof(double));readBytes(p.camera_position.data(),3*sizeof(double));
    readBytes(p.descriptor.data(),p.descriptor.size());
    check(valid(p),"invalid visual landmark");
    landmarks.push_back(p);
  }
  check(std::fread(stored.data(),1,stored.size(),file.get())==stored.size() && stored==hash.finish(),
        "SHA-256 mismatch");
  check(std::fgetc(file.get())==EOF && std::feof(file.get()),"unexpected trailing data");
}
} // namespace index_io
} // namespace sa_localization::detail
