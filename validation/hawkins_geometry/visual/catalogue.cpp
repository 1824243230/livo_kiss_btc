// Standalone, read-only adapter for the production shortlist. Pixel matching,
// PnP, ray support, and map checks are independently recomputed in Python.
#include "map_evidence.h"
#include <opencv2/core.hpp>
#include <algorithm>
#include <cstdio>

namespace {
std::shared_ptr<const sa_localization::MapEvidence> catalogue;
}

extern "C" int open_catalogue(const char* pcd,const char* index,const char* evidence,
                              const char* sha256,const char* calibration) try {
  sa_localization::Config cfg;
  cfg.map_path=pcd;
  cfg.metadata_path=cfg.map_path+".yaml";
  cfg.map_index_path=index;
  cfg.evidence_path=evidence;
  cfg.evidence_sha256=sha256;
  cfg.calibration_id=calibration;
  catalogue=sa_localization::MapEvidence::load(cfg);
  return catalogue->landmarks.size();
} catch(const std::exception& e) {std::fprintf(stderr,"%s\n",e.what());return -1;}

extern "C" int get_candidates(int n,unsigned char* data,int capacity,
                               double* points,unsigned char* descriptors) try {
  if(!catalogue || n<1 || n>5000)return -1;
  const auto chosen=catalogue->retrieve(cv::Mat(n,32,CV_8UC1,data));
  if(chosen.size()>size_t(capacity))return -1;
  for(const auto& lm:chosen) {
    points=std::copy_n(lm.position.data(),3,points);
    points=std::copy_n(lm.camera_position.data(),3,points);
    descriptors=std::copy_n(lm.descriptor.data(),32,descriptors);
  }
  return chosen.size();
} catch(const std::exception& e) {std::fprintf(stderr,"%s\n",e.what());return -1;}

#include "verified_visual.h"
// Extract only the calibrated virtual crops. The audit reconstructs all
// full-frame pixels, projects every source observation and runs PnP separately.
extern "C" int virtual_features(int width,int height,unsigned char* image,unsigned char* mask,
           double* focal,double* principal,int capacity,float* xy,unsigned char* features) try {
  if(!catalogue || !catalogue->canonical_views || height<=0 || width<=0)return -1;
  std::vector<cv::KeyPoint> points;
  cv::Mat d;
  sa_localization::visual::appendCanonical(cv::Mat(height,width,CV_8UC3,image),
      cv::Mat(height,width,CV_8UC1,mask),{focal[0],focal[1]},{principal[0],principal[1]},points,d);
  if(points.size()>size_t(capacity))return -1;
  for(int i=0;i<d.rows;++i) {
    *xy++=points[i].pt.x;
    *xy++=points[i].pt.y;
    features=std::copy_n(d.ptr<uint8_t>(i),32,features);
  }
  return d.rows;
} catch(const std::exception& e) {std::fprintf(stderr,"%s\n",e.what());return -1;}
