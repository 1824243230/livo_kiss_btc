#include "localization.h"
#include <pcl/io/pcd_io.h>
#include <iostream>
using namespace sa_localization;

int main(int argc,char**argv) {
  Config cfg;
  cfg.async_verify_en=cfg.multi_hypothesis_en=cfg.direction_check_en=cfg.motion_query=true;
  cfg.gravity_search=true;
  RelocalizationManager manager(cfg,{},Eigen::Matrix3d::Identity());
  manager.collected_.reset(new Cloud);
  if(argc!=2 || pcl::io::loadPCDFile(argv[1],*manager.collected_)!=0)return 1;
  RelocalizationManager::Verification task;
  task.candidates.resize(2);
  auto& m=task.motion;
  m.gravity_variance=.1;
  std::cin.read(reinterpret_cast<char*>(m.gravity.data()),24);
  m.gravity*=9.81;
  uint64_t id;
  while(std::cin.read(reinterpret_cast<char*>(&id),8)) {
    Eigen::Quaterniond r;
    auto& packet=task.packet;
    std::cin.read(reinterpret_cast<char*>(m.pose.translation().data()),24);
    std::cin.read(reinterpret_cast<char*>(r.coeffs().data()),32);
    m.pose.linear()=r.toRotationMatrix();
    packet.scan_id=task.comparison.scan_id=id;
    uint64_t n;
    std::cin.read(reinterpret_cast<char*>(&n),8);
    if(!n || n>1000000 || !std::cin)return 2;
    packet.cloud.resize(n);
    for(auto& p:packet.cloud)std::cin.read(reinterpret_cast<char*>(p.data),12);
    if(!std::cin)return 3;
    packet.cloud=filteredCloud(packet.cloud,cfg.fine_resolution,cfg.query_radius);
    auto start=std::chrono::steady_clock::now();
    bool hit=manager.newTransverseWall(task);
    std::cout<<id<<" "<<packet.cloud.size()<<" "<<int(manager.corridor_)<<" "<<manager.wall_offset_<<" "<<hit<<" "<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()<<"\n";
    manager.comparison_.scan_id=id;
    if(hit)break;
  }
}
