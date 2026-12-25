#pragma once
#include "LIVMapper.h"
#include "test_support.h"

struct ScopedTestClock {
  const bool simulated=ros::Time::isSimTime();
  const ros::Time saved=ros::Time::now();
  ~ScopedTestClock(){if(simulated) ros::Time::setNow(saved);else ros::Time::init();}
};

inline std::unique_ptr<LIVMapper> makeTestMapper() {
  ros::NodeHandle node, params("~");
  params.setParam("common/img_en",0);
  params.setParam("localization/enabled",false);
  params.setParam("loop_closure/enabled",false);
  params.setParam("evaluation/enabled",false);
  params.setParam("pcd_save/pcd_save_en",false);
  params.setParam("extrin_calib/extrinsic_R",std::vector<double>{1,0,0,0,1,0,0,0,1});
  params.setParam("extrin_calib/extrinsic_T",std::vector<double>{0,0,0});
  auto mapper=std::make_unique<LIVMapper>(node,params);
  mapper->_state=StatesGroup();mapper->state_propagat=mapper->_state;
  auto& manager=*mapper->voxelmap_manager;
  manager.state_=mapper->_state;
  manager.feats_down_body_=mapper->feats_down_body;
  manager.feats_undistort_=mapper->feats_undistort;
  manager.feats_down_size_=manager.effct_feat_num_=0;
  return mapper;
}

inline InfoForm6 testVisualInformation() {
  InfoForm6 information;
  information.Lambda.setIdentity();
  information.Lambda*=100.;
  information.b.setZero();
  return information;
}

inline void runVisualUpdate(LIVMapper& mapper) {
  auto visual=testVisualInformation();
  mapper.voxelmap_manager->JointStateEstimation(mapper.state_propagat,&visual,1.);
  mapper._state=mapper.voxelmap_manager->state_;
}
