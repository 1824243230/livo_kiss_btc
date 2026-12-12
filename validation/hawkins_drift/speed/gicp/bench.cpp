#include "ncd_search_trace.h"
#include <pcl/io/pcd_io.h>
#include <iomanip>
#include <iostream>
#include <fstream>
using namespace sa_localization;
int main(int argc,char** argv){
  Config cfg;
  cfg.multi_hypothesis_en=cfg.direction_check_en=cfg.gravity_search=cfg.motion_query=true;
  cfg.calibration_id="hawkins_vlp16_mei";
  std::string dir(argv[1]);
  cfg.map_path=dir+"/mapping/C5/mapping/optimized_map.pcd";
  cfg.metadata_path=cfg.map_path+".yaml";
  cfg.map_index_path=dir+"/localization/C5/assets/outbound.idx";
  cfg.evidence_path=dir+"/localization/C5/assets/outbound.rays";cfg.evidence_sha256="94e6c88a965c856ecee67080128cc699c0a1189537c98f8ef9412064f97d7025";
  auto map=PriorMapManager::load(cfg);
  KissRelocalizer matcher(cfg);
  std::atomic<bool> cancel{false};
  Cloud query;
  if(pcl::io::loadPCDFile(dir+"/localization/C5/L6/localization/motion_205/queries/1.pcd",query)<0)return 1;
  SearchTrace trace;
  trace.record_correspondences=true;
  RefinementStats stats;trace.refinement_stats=&stats;
  auto start=std::chrono::steady_clock::now();
  auto fit=matcher.matchTraced(query,*map,Eigen::Vector3d(-0.051564895917708978,-0.013100958825539296,-0.99858371025472625),cancel,nullptr,&trace);
  std::cerr<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<" sec, "<<trace.work.size()<<" jobs "<<trace.proposals.size()<<" proposals "<<trace.candidates.size()<<" retained, complete "<<trace.complete<<"\n";
  std::cerr<<" fits "<<stats.fit_seconds<<" source "<<stats.source_seconds<<" target "<<stats.target_seconds<<"\n";
  std::cout<<std::setprecision(17);
  for(auto& item:trace.work)std::cout<<item.tile<<" "<<item.parent<<" "<<item.depth<<" "<<item.point_digest<<" "<<item.residual<<"\n";
  for(auto& item:trace.correspondences)std::cout<<item<<"\n";
  for(auto& item:trace.proposals)std::cout<<item.job<<" "<<item.level<<" "<<item.opposite<<" "<<item.pairs<<" "<<item.seed.matrix()<<" "<<item.fit.T_map_lidar.matrix()<<" "<<item.fit.reason<<"\n";
  for(auto& item:trace.candidates)std::cout<<item.T_map_lidar.matrix()<<std::endl;
}
