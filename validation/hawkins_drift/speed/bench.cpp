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
  cfg.evidence_path=dir+"/localization/C5/assets/outbound.rays";cfg.evidence_sha256="8e90933e13c3f1987fd54f935d832f826761cd1e202d9e8dd64ac0c3c4c264d7";
  auto map=PriorMapManager::load(cfg);
  KissRelocalizer matcher(cfg);
  std::atomic<bool> cancel{false};
  Cloud query;
  if(pcl::io::loadPCDFile(dir+"/localization/C5/L6/localization/motion_205/queries/1.pcd",query)<0)return 1;
  SearchTrace trace;
  trace.record_correspondences=true;
  trace.proposal_axis=Eigen::Vector3d(-.11611541088344178,.016252086048987049,-.99310275452967389);
  auto start=std::chrono::steady_clock::now();
  auto fit=matcher.matchTraced(query,*map,Eigen::Vector3d::Zero(),cancel,nullptr,&trace);
  std::cerr<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<" sec, "<<trace.work.size()<<" jobs "<<trace.proposals.size()<<" proposals "<<trace.candidates.size()<<" retained, complete "<<trace.complete<<"\n";
  std::cout<<std::setprecision(17);
  for(auto& item:trace.work)std::cout<<item.tile<<" "<<item.parent<<" "<<item.depth<<" "<<item.point_digest<<" "<<item.residual<<"\n";
  for(auto& item:trace.correspondences)std::cout<<item<<"\n";
  for(auto& item:trace.proposals)std::cout<<item.job<<" "<<item.level<<" "<<item.opposite<<" "<<item.pairs<<" "<<item.seed.matrix()<<" "<<item.fit.T_map_lidar.matrix()<<" "<<item.fit.reason<<"\n";
  for(auto& item:trace.candidates)std::cout<<item.T_map_lidar.matrix()<<std::endl;
}
