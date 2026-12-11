#include "localization_fixture.h"
#include "../src/gicp_target_search.h"
#include "sparse_voxel_filter.h"
#include <btc.h>
#include <kiss_matcher/FasterPFH.hpp>
#include <kiss_matcher/ROBINMatching.hpp>
#include <kiss_matcher/points/downsampling.hpp>
#include <tbb/global_control.h>
#include <algorithm>
#include <map>
#include <set>
#include <tuple>

namespace {
void equalPeaks() {
  ConfigSetting settings;
  std::string path=std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml";
  load_config_setting(path,settings);
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
  for(const auto& point:fixture::cloud("btc_observable")) {
    pcl::PointXYZI p;p.getVector3fMap()=point.getVector3fMap();p.intensity=1.;cloud->push_back(p);
  }
  BtcDescManager manager(settings);std::vector<BTC> triangles;
  manager.GenerateBtcDescs(cloud,0,triangles);
  // The fixed scene contains nine separated vertical structures. Equal
  // occupancy peaks must not all erase one another during suppression.
  REQUIRE(manager.history_binary_list_.front().size()>=3);
  REQUIRE(!triangles.empty());
}

void inputIsolation() {
  kiss_matcher::FasterPFH feature(.9f,1.5f,1.f);
  feature.points_={Eigen::Vector3f::Zero(),Eigen::Vector3f::UnitX(),Eigen::Vector3f::UnitY()};
  feature.normals_={Eigen::Vector3f::UnitZ(),Eigen::Vector3f::UnitZ(),
    Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN())};
  feature.is_valid_.assign(3,true);feature.is_valid_[2]=false;
  feature.corrs_fpfh_.resize(3);feature.corrs_fpfh_[0].neighboring_indices={0,1,2};
  auto a=Eigen::VectorXf::Zero(11).eval(),b=a,c=a;
  feature.ComputePointSPFHSignature(0,a,b,c);
  REQUIRE(a.allFinite() && b.allFinite() && c.allFinite());
  REQUIRE(std::abs(a.sum()-100.f)<1e-4 && std::abs(b.sum()-100.f)<1e-4 && std::abs(c.sum()-100.f)<1e-4);
  feature.setInputCloud({Eigen::Vector3f::Zero(),Eigen::Vector3f(100,0,0),Eigen::Vector3f(200,0,0)});
  std::vector<Eigen::Vector3f> points;std::vector<Eigen::VectorXf> descriptors;
  feature.ComputeFeature(points,descriptors);
  REQUIRE(points.empty() && descriptors.empty());
  for(size_t i=0;i<feature.points_.size();++i) {
    REQUIRE(!feature.is_valid_[i]);REQUIRE(!feature.normals_[i].allFinite());
  }
}

using Features=std::map<std::tuple<float,float,float>,Eigen::VectorXf>;
Features extract(const std::vector<Eigen::Vector3f>& cloud,int threads) {
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,threads);
  kiss_matcher::FasterPFH feature(.9f,1.5f,1.f);feature.setInputCloud(cloud);
  std::vector<Eigen::Vector3f> points;std::vector<Eigen::VectorXf> descriptors;
  feature.ComputeFeature(points,descriptors);REQUIRE(points.size()==descriptors.size());
  Features result;
  for(size_t i=0;i<points.size();++i) {
    REQUIRE(descriptors[i].allFinite());const auto& p=points[i];
    REQUIRE(result.emplace(std::make_tuple(p.x(),p.y(),p.z()),descriptors[i]).second);
  }
  return result;
}
void threadSafety() {
  std::vector<Eigen::Vector3f> cloud;
  for(const auto& point:sa_localization::filteredCloud(fixture::cloud("rich_query"),.3))cloud.push_back(point.getVector3fMap());
  const auto expected=extract(cloud,1);REQUIRE(!expected.empty());
  for(int threads:{2,8,2,8,2,8}) {
    const auto actual=extract(cloud,threads);REQUIRE(actual.size()==expected.size());
    for(const auto& entry:expected) {
      const auto found=actual.find(entry.first);REQUIRE(found!=actual.end());
      REQUIRE(found->second.isApprox(entry.second,1e-6));
    }
  }
  // Preserve exact mutual-nearest-neighbor semantics while avoiding duplicate
  // reverse lookups. The fifth target proposes source 0 but is not reciprocal.
  for(bool swapped:{false,true})for(int threads:{1,8}) {
    tbb::global_control limit(tbb::global_control::max_allowed_parallelism,threads);
    std::vector<Eigen::Vector3f> source,target;
    std::vector<Eigen::VectorXf> sf,tf;
    for(int i=0;i<7;++i) {
      source.emplace_back(i%2,i/2,0);sf.push_back(Eigen::VectorXf::Constant(33,.1f*i));
      if(i<4) {target.push_back(source.back()+Eigen::Vector3f(10,0,0));tf.push_back(sf.back());}
    }
    target.emplace_back(100,100,100);tf.push_back(Eigen::VectorXf::Constant(33,1e-5f));
    kiss_matcher::ROBINMatching matching(.2f,5000,.95f);
    if(swapped)matching.establishCorrespondences(target,source,tf,sf,"max_core",.95f,true);
    else matching.establishCorrespondences(source,target,sf,tf,"max_core",.95f,true);
    const auto pairs=matching.getCrossCheckedCorrespondences();
    const std::set<std::pair<int,int>> actual(pairs.begin(),pairs.end()),expected{{0,0},{1,1},{2,2},{3,3}};
    REQUIRE(actual==expected);
  }
}

void voxelBoundaries() {
  std::vector<Eigen::Vector3f> cloud;
  for(int i=0;i<5000;++i)cloud.emplace_back(.01f+i*1e-6f,.01f,.01f);
  cloud.emplace_back(.4f,.01f,.01f);cloud.emplace_back(-.5f,.01f,.01f);
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,4);
  auto sampled=kiss_matcher::VoxelgridSampling(cloud,.3f);
  REQUIRE(sampled.size()==3);
  std::sort(sampled.begin(),sampled.end(),[](const auto& a,const auto& b){return a.x()<b.x();});
  REQUIRE(std::abs(sampled[0].x()+.5f)<1e-6f);
  REQUIRE(std::abs(sampled[1].x()-(.01f+4999*1e-6f/2))<1e-5f);
  REQUIRE(std::abs(sampled[2].x()-.4f)<1e-6f);
}

void descriptorRatioTies() {
  using Matcher=kiss_matcher::ROBINMatching;
  std::vector<Eigen::Vector3f> a{{0,0,0},{1,0,0},{0,1,0},{0,0,1}}, b=a;
  Matcher::Feature fa,fb;
  for(int i=0;i<4;++i) fa.emplace_back(Eigen::VectorXf::Constant(33, float(i)));
  b.emplace_back(10.f,0.f,0.f);
  fb=fa;
  fb.push_back(fa.front());
  Matcher matching(.2f);
  const std::set<std::pair<int,int>> unique{{1,1},{2,2},{3,3}};
  const auto check = [&] {
    const Matcher::DescriptorIndex ia(fa), ib(fb);
    for (bool cached : {false, true}) {
      for (bool swap : {false, true}) {
        const auto* source_index = swap ? &ib : &ia;
        const auto* target_index = swap ? &ia : &ib;
        matching.establishWithIndexes(swap ? b : a, swap ? a : b, swap ? fb : fa, swap ? fa : fb,
                                      "max_core", .95f, true, cached ? source_index : nullptr,
                                      cached ? target_index : nullptr);
        const auto matches = matching.getCrossCheckedCorrespondences();
        const std::set<std::pair<int,int>> actual(matches.begin(), matches.end());
        REQUIRE(actual == unique);
      }
    }
  };
  check();
  // The repeated descriptor now lies on the smaller side. A reciprocal
  // single-neighbour lookup used to accept whichever copy FLANN returned.
  for (int i : {20, 30}) {
    a.emplace_back(float(i), 0.f, 0.f);
    fa.push_back(Eigen::VectorXf::Constant(33, float(i)));
  }
  check();
  const std::vector<Eigen::Vector3f> point{a.front()};
  const Matcher::Feature feature{fa.front()};
  matching.establishCorrespondences(point,point,feature,feature,"max_core",.95f,true);
  REQUIRE(matching.getCrossCheckedCorrespondences().empty());
  REQUIRE(matching.getNumInitialCorrespondences()==0 && matching.getNumPrunedCorrespondences()==0);
}

void coloredMapVoxelGrid() {
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  pcl::PointXYZRGB point;
  point.x=.01f;point.y=.01f;point.z=.01f;
  point.r=20;point.g=40;point.b=60;
  cloud.push_back(point);
  point.x=.03f;point.r=40;point.g=60;point.b=80;
  cloud.push_back(point);
  point.x=300.f;point.y=-240.f;point.z=230.f;
  cloud.push_back(point);
  // The full bounding box has more than INT32_MAX cells at this resolution.
  const auto result=sa_livo::sparseVoxelFilter(cloud,.1);
  REQUIRE(result.size()==2);
  REQUIRE(std::abs(result[0].x-.02f)<1e-6f);
  REQUIRE(result[0].r==30 && result[0].g==50 && result[0].b==70);
  REQUIRE(result[1].x==300.f && result[1].y==-240.f && result[1].z==230.f);
}

void boundedGicpCorrespondences() {
  const std::vector<Eigen::Vector3d> points{
    {0., 0., 0.}, {2., 0., 0.}, {-4., 4., 4.}, {0., 4., 1.}, {4., 4., 4.}, {4., -4., -4.}
  };
  auto cloud = std::make_shared<small_gicp::PointCloud>(points);
  small_gicp::KdTreeBuilder builder;
  builder.max_leaf_size = 3;
  const small_gicp::KdTree<small_gicp::PointCloud> tree(cloud, builder);
  const sa_localization::detail::GicpTargetSearch search(tree, 1.);
  bool matched = false;
  bool rejected = false;
  for (double x : {-4., -1.01, -1., -.5, 0., 1., 1.01, 2., 3., 3.01, 4.}) {
    for (double y : {0., 1., 2., 4.}) {
      for (double z : {0., 1., 4.}) {
        const Eigen::Vector4d query(x, y, z, 1.);
        size_t reference_index, index;
        double reference_distance, distance;
        REQUIRE(tree.nearest_neighbor_search(query, &reference_index, &reference_distance) == 1);
        const bool found = search.nearest(query, &index, &distance) == 1;
        REQUIRE(found == (reference_distance <= 1.));
        if (found) {
          matched = true;
          REQUIRE(index == reference_index);
          REQUIRE(distance == reference_distance);
        } else {
          rejected = true;
        }
      }
    }
  }
  REQUIRE(matched && rejected);
}

void processedTime() {
  const auto cloud=fixture::cloud("query");
  sa_localization::RelocalizationManager manager(fixture::config(),fixture::map(),Eigen::Matrix3d::Identity());
  REQUIRE(manager.processedStamp()<0 && manager.sensorEpoch()==0);
  for(double time:{10.,11.}) {
    auto packet=fixture::packet(time,cloud);
    for(auto& imu:packet.imu)imu.gyro.x()=1.; // reject movement before global matching
    REQUIRE(!manager.ingest(packet));
    REQUIRE(manager.quality().stamp==0.); // the quality timestamp keeps its meaning
    REQUIRE(manager.processedStamp()==time);
  }
  manager.request("manual request");
  REQUIRE(manager.processedStamp()==11. && manager.sensorEpoch()==0);
  auto packet=fixture::packet(2.,cloud);for(auto& imu:packet.imu)imu.gyro.x()=1.;
  REQUIRE(!manager.ingest(packet));
  REQUIRE(manager.processedStamp()==2. && manager.sensorEpoch()==1);
  REQUIRE(manager.quality().stamp==0.);
  manager.clockReset();
  REQUIRE(manager.processedStamp()<0 && manager.sensorEpoch()==2);
  manager.rejectPacket(12.,"missing IMU");
  REQUIRE(manager.processedStamp()==12. && manager.sensorEpoch()==2 && !manager.valid());
  manager.rejectPacket(3.,"new clock epoch");
  REQUIRE(manager.processedStamp()==3. && manager.sensorEpoch()==3 && !manager.valid());
  REQUIRE(manager.quality().stamp==0.);
  auto cfg=fixture::config();cfg.max_attempts=1;
  sa_localization::RelocalizationManager rejected(cfg,fixture::map("plane"),Eigen::Matrix3d::Identity());
  fixture::launch(rejected,cloud);
  fixture::await([&]{rejected.poll();return !rejected.workerBusy();},35.);
  REQUIRE(rejected.state()==sa_localization::State::FAILED);
  REQUIRE(!rejected.ingest(fixture::packet(20.,cloud)));
  REQUIRE(rejected.processedStamp()==20. && rejected.quality().stamp==0.);
  REQUIRE(rejected.state()==sa_localization::State::FAILED && !rejected.workerBusy());
  rejected.rejectPacket(21.,"missing IMU after terminal failure");
  REQUIRE(rejected.processedStamp()==21. && rejected.quality().stamp==0.);
  REQUIRE(rejected.state()==sa_localization::State::FAILED);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"BtcEqualScorePeaks",equalPeaks},{"KissFeatureInputIsolation",inputIsolation},
    {"KissFeatureThreadSafety",threadSafety},{"KissVoxelBoundarySampling",voxelBoundaries},
    {"KissDescriptorRatioTies",descriptorRatioTies},
    {"ColoredMapVoxelGrid",coloredMapVoxelGrid},
    {"ProcessedSensorTimeEvidence",processedTime},{"BoundedGicpCorrespondences",boundedGicpCorrespondences}
  });
}
