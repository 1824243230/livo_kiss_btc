// Diagnostic only. See README.md for the sealed C5 map and compilation notes.
#include "ncd_search_trace.h"
#include <pcl/io/pcd_io.h>
#include <iostream>
#include <fstream>
#include <random>
using namespace sa_localization;
using Vec=Eigen::Vector3d;
int main(int argc,char**argv) {
  if(argc!=2) {std::cerr<<"usage: outbound_probe RUN_DIRECTORY\n";return 2;}
  const std::string base=std::string(argv[1])+"/mapping/C5/mapping/";
  Config cfg;
  cfg.gravity_search=cfg.multi_hypothesis_en=cfg.direction_check_en=true;
  cfg.calibration_id="hawkins_vlp16_mei";
  cfg.map_path=base+"optimized_map.pcd";cfg.metadata_path=cfg.map_path+".yaml";
  cfg.map_index_path=std::string(argv[1])+"/localization/C5/assets/outbound.idx";
  cfg.evidence_path=std::string(argv[1])+"/localization/C5/assets/outbound.rays";cfg.evidence_sha256="22f30ea27a96e2c10f65ac3d9c1fdad1472848478ab0f82349c95054e2bb3e1e";
  const auto map=PriorMapManager::load(cfg);
  std::vector<Vec> positions;
  std::vector<Eigen::Matrix3d> rotations;
  {std::ifstream f(base+"optimized_trajectory.tum");double t,x,y,z,a,b,c,d;
   while(f>>t>>x>>y>>z>>a>>b>>c>>d) {
     positions.emplace_back(x,y,z);rotations.emplace_back(Eigen::Quaterniond(d,a,b,c).normalized().toRotationMatrix());}}
  if(positions.empty()) {std::cerr<<"missing outbound trajectory\n";return 2;}
  KissRelocalizer matcher(cfg);
  SearchPlan plan;
  std::atomic<bool> cancel{false};
  for(size_t i=1;i<=11;i+=2) {
    const size_t j=positions.size()*i/12;
    const Vec position=positions[j];
    Eigen::Matrix3d R=rotations[j]*Eigen::AngleAxisd(kPi,Vec::UnitZ()).toRotationMatrix();
    Cloud query;
    std::mt19937 gen(347);
    std::normal_distribution<double> noise(0.,.02);
    for(const auto& point: map->cloud()) {
      const Vec a=R.transpose()*(point.getVector3fMap().cast<double>()-position);
      if(a.norm()<1. || a.norm()>cfg.query_radius || std::abs(a.z())>0.27*a.head<2>().norm())continue;
      if(a.x()>0. && a.y()>0.)continue;
      query.push_back(pcl::PointXYZ(a.x()+noise(gen),a.y()+noise(gen),a.z()+noise(gen)));
    }
    auto g=-R.transpose()*Vec::UnitZ();
    SearchTrace trace;
    std::shared_ptr<const PreparedRefinement> ref;
    auto out=matcher.matchGravity(query,*map,g,cancel,plan,&trace,ref);
    double ep=1e6,ef=1e6;
    for(const auto& p:trace.proposals) {
      if(rotationDistance(R,p.seed.linear())<5*kPi/180.)ep=std::min(ep,(p.seed.translation()-position).norm());
      if(p.fit.success && rotationDistance(R,p.fit.T_map_lidar.linear())<5*kPi/180.)ef=std::min(ef,(p.fit.T_map_lidar.translation()-position).norm());
    }
    std::cout<<j<<" pts="<<query.size()<<" seed="<<ep<<" fit="<<ef<<" trials="<<trace.proposals.size()<<" "<<out.reason<<std::endl;
  }
}
