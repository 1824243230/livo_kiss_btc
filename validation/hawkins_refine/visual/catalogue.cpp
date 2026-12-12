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
