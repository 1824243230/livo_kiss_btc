#pragma once
#include "localization.h"
#include "test_support.h"
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <cstdlib>
#include <thread>
#include <unistd.h>

namespace fixture {
inline std::filesystem::path directory() {
  const char* value=std::getenv("SA_LIVO_FIXTURE_DIR");
  return value ? value : TEST_FIXTURE_DIR;
}
inline sa_localization::Cloud cloud(const std::string& name) {
  sa_localization::Cloud result;
  REQUIRE(pcl::io::loadPCDFile((directory()/(name+".pcd")).string(),result)==0);
  return result;
}
inline sa_localization::Config config() {
  sa_localization::Config result;
  result.calibration_id="validation";
  return result;
}
inline std::shared_ptr<sa_localization::PriorMapManager> map(const std::string& name="observable") {
  auto cfg=config();cfg.map_path=(directory()/(name+".pcd")).string();
  cfg.metadata_path=cfg.map_path+".yaml";
  return sa_localization::PriorMapManager::load(cfg);
}
inline Eigen::Isometry3d truth() {
  Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
  t.linear()=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation()=Eigen::Vector3d(2.,-1.,.4);return t;
}
inline std::filesystem::path output(const std::string& name) {
  std::filesystem::path root;
  if(const char* value=std::getenv("SA_LIVO_TEST_OUTPUT")) root=value;
  else {
    char path[]="/tmp/sa-livo-integration-XXXXXX";
    const char* created=mkdtemp(path);REQUIRE(created);root=created;
  }
  const auto result=root/name;
  REQUIRE(std::filesystem::create_directories(result));
  std::cout<<"artifacts: "<<result<<'\n';return result;
}
inline sa_localization::Packet packet(double stamp,const sa_localization::Cloud& cloud) {
  sa_localization::Packet p;p.stamp=stamp;p.cloud=cloud;
  for(double offset:{-.02,-.01,0.})p.imu.push_back({stamp+offset,Eigen::Vector3d(0,0,9.81),Eigen::Vector3d::Zero()});
  return p;
}
template<typename Predicate> void await(Predicate predicate,double seconds=5.) {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
  while(!predicate()) {
    REQUIRE(std::chrono::steady_clock::now()<deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
inline void launch(sa_localization::RelocalizationManager& manager,const sa_localization::Cloud& source) {
  for(int i=0;i<10 && manager.state()!=sa_localization::State::RELOCALIZING;++i)
    REQUIRE(!manager.ingest(packet(10.+.25*i,source)));
  REQUIRE(manager.state()==sa_localization::State::RELOCALIZING);
}
}
