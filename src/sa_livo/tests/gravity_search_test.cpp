// SPDX-License-Identifier: GPL-2.0-only
#include "ncd_search_trace.h"
#include "test_support.h"

#include <pcl/common/transforms.h>

using namespace sa_localization;
namespace {
void fallbackToSpatialSearch() {
  // Smooth asymmetric terrain. Slopes stay below 1.5, so there are no vertical walls.
  Cloud q,plane,world;
  for(int i=-28;i<32;++i) for(int j=-24;j<21;++j) {
    const float x=.3f*i+.07f,y=.3f*j+.12f;
    const float z=.7f*std::sin(.52f*x+.36f*y)+.55f*std::cos(.9f*y)+.44f*std::sin(.86f*x-.47f*y);
    q.push_back(pcl::PointXYZ(x,y,z));
    plane.push_back(pcl::PointXYZ(x,y,0.f));
  }
  Eigen::Isometry3d truth=Eigen::Isometry3d::Identity();
  truth.linear()=Eigen::AngleAxisd(kPi/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  truth.translation()=Eigen::Vector3d(3.6,-1.8,0.);
  pcl::transformPointCloud(q,world,truth.matrix().cast<float>());
  Config cfg;
  cfg.gravity_search=true;
  cfg.multi_hypothesis_en=true;
  MapMetadata info{"map","terrain","default",{0,0,-9.81}};
  PriorMapManager map(cfg,info,world);
  REQUIRE(map.rootPreparation().levels==3);
  KissRelocalizer matcher(cfg);
  std::atomic<bool> cancel{false};
  SearchTrace trace;
  const Eigen::Vector3d down(0,0,-1);
  for(const auto& gravity:std::vector<Eigen::Vector3d>{down,Eigen::Vector3d::Zero()}) {
    const auto result=matcher.matchTraced(q,map,gravity,cancel,nullptr,&trace);
    std::cout<<result.reason<<" "<<result.gravity_status<<"\n";
    REQUIRE(result.search_complete && result.success && trace.complete);
    REQUIRE(result.gravity_status==(gravity.isZero()?"gravity unavailable":"insufficient vertical structure"));
    REQUIRE(!trace.work.empty() && trace.work.front().cached);
    REQUIRE(trace.work.front().levels==std::vector<std::string>(3,"completed"));
    REQUIRE((result.T_map_lidar.translation()-truth.translation()).norm()<.15);
    REQUIRE(rotationDistance(result.T_map_lidar.linear(),truth.linear())<.03);
    REQUIRE(result.covariance.allFinite() && result.covariance.diagonal().minCoeff()>0.);
    REQUIRE(result.covariance.isApprox(result.covariance.transpose(),1e-8));
  }
  // A far isolated return forces partitioning. Several logical tiles now
  // contain the very same ordered points and descriptor pyramid.
  auto partitioned=world;
  partitioned.push_back(pcl::PointXYZ(200.f,0.f,0.f));
  PriorMapManager tiled(cfg,info,partitioned);
  REQUIRE(tiled.tiles().size()>1);
  auto recovered=matcher.matchTraced(q,tiled,down,cancel,nullptr,&trace);
  REQUIRE(recovered.success && trace.complete);
  REQUIRE((recovered.T_map_lidar.translation()-truth.translation()).norm()<.15);
  REQUIRE(std::count_if(trace.work.begin(),trace.work.end(),[](const auto& r){return r.depth==0;})==1);
  PriorMapManager flat(cfg,info,plane);
  REQUIRE(!matcher.match(plane,flat,down,cancel).success);
  SearchPlan plan;
  plan.capacity_truncated=true;
  auto result=matcher.matchPlanned(q,map,down,cancel,nullptr,plan,&trace);
  REQUIRE(!result.success && !result.search_complete && !trace.complete && result.candidates.empty());
  REQUIRE(result.reason.find("truncated")!=std::string::npos);
  plan.capacity_truncated=false;
  plan.seconds=[&]{return cfg.match_timeout;};
  result=matcher.matchPlanned(q,map,down,cancel,nullptr,plan,&trace);
  REQUIRE(!result.success && !result.search_complete && result.reason.find("timed out")!=std::string::npos);
  cancel=true;
  result=matcher.match(q,map,down,cancel);
  REQUIRE(!result.success && !result.search_complete && result.reason.find("cancelled")!=std::string::npos);
}
Cloud wallJunction() {
  Cloud q;
  // A sparse view of two joining passages, with an offset doorway.
  const auto wall=[&](float x,float y,float dx,float dy,int n) {
    for(int i=0;i<n;++i) for(int j=0;j<12;++j)
      q.push_back(pcl::PointXYZ(x+dx*i,y+dy*i,-.5f+.21f*j));
  };
  wall(-12,1,.13,0,108);wall(-12,-1,.13,0,73);
  wall(-2.5,-1,0,-.13,85);wall(2,1,0,-.13,100);
  wall(-12,-1,0,.13,16);wall(-2.5,-12,.13,0,35);
  return q;
}
void test(bool duplicate) {
  const auto q=wallJunction();
  Eigen::Isometry3d expected=Eigen::Isometry3d::Identity();
  expected.linear()=Eigen::AngleAxisd(1.94,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  expected.translation()=Eigen::Vector3d(36.,-7.,2.);
  Cloud world;
  pcl::transformPointCloud(q,world,expected.matrix().cast<float>());
  if(duplicate) {
    auto other=world;
    for(auto& p:other) p.x+=50.;
    world+=other;
  }
  Config cfg;
  cfg.gravity_search=true;
  MapMetadata info{"map","test","default",{0,0,-9.81}};
  PriorMapManager map(cfg,info,world);
  KissRelocalizer matcher(cfg);
  std::atomic<bool> cancel{false};
  const Eigen::Vector3d down(0,0,-1);
  SearchTrace trace;
  auto result=matcher.matchTraced(q,map,down,cancel,nullptr,&trace);
  REQUIRE(trace.complete);
  REQUIRE(map.rootPreparation().levels==0);
  REQUIRE(!trace.stages.empty());
  REQUIRE(trace.stages.front().name=="coarse_solve");
  std::cout<<result.reason<<" "<<result.T_map_lidar.translation().transpose()<<"\n";
  if(duplicate) {
    REQUIRE(!result.success);
    REQUIRE(result.reason=="ambiguous global candidates");
  } else {
    REQUIRE(result.success);
    auto outside=q;
    for (int i=0;i<200;++i) outside.push_back(pcl::PointXYZ(10.+.09*(i%20),6.+.15*(i/20),0.));
    REQUIRE(!matcher.match(outside,map,down,cancel).success);
    outside.push_back(pcl::PointXYZ(5000,0,0));
    REQUIRE(matcher.match(outside,map,down,cancel).reason=="gravity projection exceeds capacity");
    REQUIRE((result.T_map_lidar.translation()-expected.translation()).norm()<.15);
    REQUIRE(rotationDistance(result.T_map_lidar.linear(),expected.linear())<.03);
  }
  auto insufficient=q;
  insufficient.resize(5);
  REQUIRE(!matcher.match(insufficient,map,down,cancel).success);
  REQUIRE(!matcher.match(q,map,Eigen::Vector3d::Zero(),cancel).success);
  SearchPlan plan;
  plan.seconds=[&]{return cfg.match_timeout;};
  REQUIRE(!matcher.matchPlanned(q,map,down,cancel,nullptr,plan,&trace).success);
  REQUIRE(!trace.complete);
  cancel=true;
  REQUIRE(!matcher.match(q,map,down,cancel).success);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"FallbackToSpatialSearch",fallbackToSpatialSearch},
    {"SparseJunction",[]{test(false);}},
    {"DuplicateJunction",[]{test(true);}}
  });
}
