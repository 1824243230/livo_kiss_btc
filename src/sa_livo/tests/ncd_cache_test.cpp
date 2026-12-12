#include <kiss_matcher/ROBINMatching.hpp>
#include "localization_fixture.h"
#include "ncd_search_trace.h"
#include "../src/gicp_target_search.h"
#include <iostream>
#include <stdexcept>

// Equal-distance ties, the inclusive rejection boundary, and out-of-map
// queries all have to preserve small_gicp's original nearest point.
void packedSearchMatchesReference() {
  using namespace sa_localization::detail;
  std::vector<Eigen::Vector3d> points;
  for(int i=-18;i<=18;++i)for(int j:{-4,0,4})for(int k:{-2,2})
    points.emplace_back(i*.5,j,k);
  auto cloud=std::make_shared<small_gicp::PointCloud>(points);
  small_gicp::KdTreeBuilder builder;
  builder.max_leaf_size=4;
  const small_gicp::KdTree<small_gicp::PointCloud> tree(cloud,builder);
  const TargetLayout layout(tree.kdtree);
  const GicpTargetSearch packed(tree,1.,&layout);
  size_t inside=0,outside=0,boundary=0;
  for(int i=-44;i<=44;++i)for(double y:{-5.,-3.8,-.2,0.,1.,2.,4.,6.})
    for(double z:{-3.,-2.05,0.,1.,2.,3.}) {
      const Eigen::Vector4d q(i*.25,y,z,1.);
      size_t got,expected;
      double actual,distance;
      REQUIRE(tree.nearest_neighbor_search(q,&expected,&distance)==1);
      const auto found=packed.nearest(q,&got,&actual);
      REQUIRE(bool(found)==(distance<=1.));
      if(found) {
        REQUIRE(got==expected && actual==distance);
        ++inside;
        if(distance==1.)++boundary;
      } else ++outside;
    }
  REQUIRE(inside && outside && boundary);
  const small_gicp::KdTree<small_gicp::PointCloud> other(cloud,builder);
  bool rejected=false;
  try {GicpTargetSearch mismatched(other,1.,&layout);}
  catch(const std::invalid_argument&) {rejected=true;}
  REQUIRE(rejected);
}

void refinement_context_equivalence_and_invalidation() {
  using namespace sa_localization;
  auto cfg=fixture::config();
  char pattern[]="/tmp/sa-livo-refinement-XXXXXX";
  auto directory=mkdtemp(pattern);REQUIRE(directory);
  const std::filesystem::path folder(directory);
  struct Cleanup {std::filesystem::path path;~Cleanup(){std::error_code ec;std::filesystem::remove_all(path,ec);}} cleanup{folder};
  cfg.map_path=(folder/"prior.pcd").string();cfg.metadata_path=cfg.map_path+".yaml";
  std::filesystem::copy_file(fixture::directory()/"observable.pcd",cfg.map_path);
  std::filesystem::copy_file(fixture::directory()/"observable.pcd.yaml",cfg.metadata_path);
  auto map=PriorMapManager::load(cfg);
  REQUIRE(map->rootPreparation().extraction_seconds>0.);
  REQUIRE(map->rootPreparation().prewarm_seconds==0.);
  REQUIRE(map->rootPreparation().indexes_built==0);
  auto warm_config=cfg;
  warm_config.descriptor_cache=true;
  warm_config.prewarm_descriptor_cache=true;
  auto warm_map=PriorMapManager::load(warm_config);
  REQUIRE(warm_map->rootPreparation().levels==map->rootPreparation().levels);
  REQUIRE(warm_map->rootPreparation().indexes_built>0);
  REQUIRE(warm_map->rootPreparation().prewarm_seconds>0.);
  auto changed=map->cloud();
  for(auto& p:changed) p.x+=1.f;
  REQUIRE(pcl::io::savePCDFileBinary(cfg.map_path,changed)==0);
  auto replacement=PriorMapManager::load(cfg);
  const auto cloud=fixture::cloud("query");
  RefinementStats stats;
  for(int phase=0;phase<3;++phase) {
    if(phase==2) cfg.fine_resolution*=.75;
    const auto& active=phase==0?*map:*replacement;
    KissRelocalizer matcher(cfg);
    auto prepared=matcher.prepare(cloud,active,true,&stats);
    auto again=matcher.prepare(cloud,active,true,&stats);
    REQUIRE(stats.target_builds==size_t(phase+1));
    for(double delta:{0.,.15}) {
      auto guess=fixture::truth();guess.translation().x()+=delta+(phase?1.:0.);
      auto cold=matcher.refine(cloud,active.cloud(),guess);
      auto warm=matcher.refine(*again,guess);
      REQUIRE(cold.success && warm.success);
      REQUIRE((cold.T_map_lidar.translation()-warm.T_map_lidar.translation()).norm()<=.001);
      REQUIRE(rotationDistance(cold.T_map_lidar.linear(),warm.T_map_lidar.linear())<=.01*kPi/180.);
    }
  }
}
void preparedGlobalSeeds() {
  using namespace sa_localization;
  const auto cfg=fixture::config(); const auto target=fixture::map("rich_repeated_rooms");
  const auto query=fixture::cloud("rich_query");const Eigen::Vector3d g(0,0,-1);
  std::vector<MatchResult> original;
  for(int pass=0;pass<3;++pass) {
    RefinementStats stats;
    SearchTrace trace;trace.seconds=[] {return 0.;};trace.refinement_stats=&stats;trace.reuse_refinement=pass>0;
    const auto result=KissRelocalizer(cfg).matchTraced(query,*target,g,std::atomic<bool>{false},nullptr,&trace);
    REQUIRE(trace.complete && !result.success && trace.candidates.size()>=2);
    if(pass==0) {
      REQUIRE(stats.target_builds>=2 && stats.target_builds==stats.source_builds);
      original=trace.candidates;
    } else {
      REQUIRE(stats.target_builds==size_t(pass==1) && stats.source_builds==1);
      REQUIRE(original.size()==trace.candidates.size());
      for(size_t i=0;i<original.size();++i) {
        const auto delta=original[i].T_map_lidar.inverse()*trace.candidates[i].T_map_lidar;
        REQUIRE(delta.translation().norm()<=.001 && Eigen::AngleAxisd(delta.linear()).angle()<=.01*kPi/180.);
      }
    }
  }
}
int main() {
  using Matcher=kiss_matcher::ROBINMatching;
  try {
    packedSearchMatchesReference();
    refinement_context_equivalence_and_invalidation();
    preparedGlobalSeeds();
    std::vector<Eigen::Vector3f> a,b;
    Matcher::Feature x,y;
    for(int i=0;i<30;++i) {
      Eigen::Vector3f p(std::cos(i*.7f),std::sin(i*.4f),i*.2f);
      a.push_back(p);x.emplace_back(p);
      if(i%3) {b.push_back(p);y.emplace_back(p);}
    }
    Matcher::DescriptorIndex xi(x),yi(y);
    for(bool swap:{false,true}) {
      auto& p=swap?b:a;auto& q=swap?a:b;
      auto& s=swap?y:x;auto& t=swap?x:y;
      Matcher cold(.25),warm(.25);
      auto original=cold.establishCorrespondences(p,q,s,t,"max_core",.95,false);
      auto cached=warm.establishWithIndexes(p,q,s,t,"max_core",.95,false,swap?&yi:&xi,swap?&xi:&yi);
      if(original.empty() || original!=cached || cold.getCrossCheckedCorrespondences()!=warm.getCrossCheckedCorrespondences())
        throw std::runtime_error("cached correspondences differ");
    }
    Matcher engine(.25);
    bool rejected=false;
    try {engine.establishWithIndexes(a,b,x,y,"max_core",.95,false,&yi,&xi);}
    catch(const std::invalid_argument&) { rejected=true; }
    if(!rejected) throw std::runtime_error("foreign index accepted");
    if(!engine.establishWithIndexes({},b,{},y,"max_core",.95,false,nullptr,&yi).empty())
      throw std::runtime_error("empty descriptor query produced a match");
    return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
