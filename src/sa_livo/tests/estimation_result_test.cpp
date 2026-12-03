#include "mapper_fixture.h"

namespace {
void fusionFailure() {
  auto mapper=makeTestMapper();
  mapper->state_propagat.cov.setZero();
  runVisualUpdate(*mapper);
  REQUIRE(mapper->voxelmap_manager->fused_last_.ok);
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void noUpdateAndReset() {
  auto mapper=makeTestMapper();runVisualUpdate(*mapper);
  REQUIRE(mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->resetTracking();
  REQUIRE(!mapper->getTrackingQuality(false).solved);
  runVisualUpdate(*mapper);REQUIRE(mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->config_setting_.max_iterations_=0;
  runVisualUpdate(*mapper);
  REQUIRE(!mapper->getTrackingQuality(false).solved);
  mapper->voxelmap_manager->resetTracking();
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void legacyFailure() {
  auto mapper=makeTestMapper();
  mapper->baseline_lio_state_estimation_=true;
  mapper->voxelmap_manager->StateEstimation(mapper->state_propagat);
  mapper->_state=mapper->voxelmap_manager->state_;
  REQUIRE(!mapper->getTrackingQuality(false).solved);
}
void finiteLimit() {
  auto mapper=makeTestMapper();
  mapper->voxelmap_manager->config_setting_.max_iterations_=1;
  runVisualUpdate(*mapper);
  REQUIRE(mapper->getTrackingQuality(false).solved);
  REQUIRE(mapper->getTrackingQuality(false).finite);
}
void laterFailure() {
  // A finite first update amplifies the frozen information vector beyond the
  // double range on rebase. This exercises a later failure without a mock solver.
  for(int iterations:{1,2}) {
    auto mapper=makeTestMapper();
    mapper->voxelmap_manager->config_setting_.max_iterations_=iterations;
    mapper->state_propagat.cov=MD(DIM_STATE,DIM_STATE)::Identity()*(-1./101.);
    auto visual=testVisualInformation();visual.b(3)=2e306;
    mapper->voxelmap_manager->JointStateEstimation(mapper->state_propagat,&visual,1.);
    REQUIRE(mapper->voxelmap_manager->state_.pos_end.allFinite());
    REQUIRE(mapper->voxelmap_manager->lastUpdateSucceeded()==(iterations==1));
  }
}
void healthyLegacy() {
  auto mapper=makeTestMapper();
  std::vector<V3D> map;
  for(int i=-30;i<=30;++i)for(int j=-30;j<=30;++j)map.emplace_back(i*.05,j*.05,1.);
  auto& manager=*mapper->voxelmap_manager;
  manager.loadPriorMap(map,.01);
  for(int i=-10;i<=10;++i)for(int j=-10;j<=10;++j) {
    PointType p;p.x=i*.1f;p.y=j*.1f;p.z=1.;mapper->feats_down_body->push_back(p);
  }
  manager.feats_down_size_=mapper->feats_down_size=mapper->feats_down_body->size();
  manager.StateEstimation(mapper->state_propagat);mapper->_state=manager.state_;
  REQUIRE(manager.effct_feat_num_>0);
  REQUIRE(manager.lastUpdateSucceeded());
  REQUIRE(mapper->getTrackingQuality(false).solved);
  REQUIRE(mapper->getTrackingQuality(false).finite);
  REQUIRE(std::isfinite(mapper->getTrackingQuality(false).raw_rms));
  mapper->state_propagat.cov(0,0)=std::numeric_limits<double>::quiet_NaN();
  manager.StateEstimation(mapper->state_propagat);
  REQUIRE(!manager.lastUpdateSucceeded());
}
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"estimation_result_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"FusionOkSolveFailed",fusionFailure},
    {"SuccessThenNoUpdateAndReset",noUpdateAndReset},
    {"LegacyUpdateFailure",legacyFailure},
    {"FiniteIterationLimit",finiteLimit},
    {"LaterIterationFailure",laterFailure},
    {"HealthyLegacyUpdate",healthyLegacy}
  });
}
