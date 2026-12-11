#include "localization_fixture.h"
#include <pcl/common/transforms.h>

using namespace sa_localization;
namespace {
struct Worker {
  std::promise<void> entered,release;
  std::shared_future<void> barrier=release.get_future().share();
  std::atomic<bool> cancelled{false};
  bool released=false;
  MatchResult run(const Cloud&,const Eigen::Vector3d&,const std::atomic<bool>& token) {
    entered.set_value();barrier.wait();cancelled=token.load();
    MatchResult result;result.success=true;result.T_map_lidar=fixture::truth();return result;
  }
  void finish() {if(!released){released=true;release.set_value();}}
  ~Worker(){finish();}
};
void stale() {
  const auto source=fixture::cloud("query");
  for(int action=0;action<4;++action) {
    Worker worker;
    auto manager=std::make_unique<RelocalizationManager>(fixture::config(),fixture::map(),Eigen::Matrix3d::Identity(),
      [&](const auto& s,const auto& g,const auto& c){return worker.run(s,g,c);});
    // Release the worker on every exceptional path before its manager joins it.
    struct Release {Worker& w;~Release(){w.finish();}} release{worker};
    fixture::launch(*manager,source);worker.entered.get_future().wait();
    const auto generation=manager->attemptId();
    if(action==0)manager->request("manual");
    if(action==1)manager->clockReset();
    if(action==2)manager->sensorWait("cancel for missing sensor");
    if(action==3){auto p=fixture::packet(14.,source);for(auto& imu:p.imu)imu.gyro.x()=1.;REQUIRE(!manager->ingest(p));}
    REQUIRE(manager->attemptId()>generation);worker.finish();
    fixture::await([&]{manager->poll();return !manager->workerBusy();});
    REQUIRE(worker.cancelled);REQUIRE(manager->state()!=State::VERIFYING);REQUIRE(!manager->valid());
  }
}
void timeout() {
  Worker worker;auto config=fixture::config();config.match_timeout=.03;
  auto manager=std::make_unique<RelocalizationManager>(config,fixture::map(),Eigen::Matrix3d::Identity(),
    [&](const auto& s,const auto& g,const auto& c){return worker.run(s,g,c);});
  struct Release {Worker& w;~Release(){w.finish();}} release{worker};
  fixture::launch(*manager,fixture::cloud("query"));worker.entered.get_future().wait();
  fixture::await([&]{manager->poll();return manager->state()!=State::RELOCALIZING;});
  REQUIRE(manager->workerBusy());worker.finish();
  fixture::await([&]{manager->poll();return !manager->workerBusy();});
  REQUIRE(worker.cancelled);REQUIRE(manager->state()!=State::VERIFYING);REQUIRE(!manager->valid());
}
void reject_common_large_correction() {
  const auto cloud=fixture::cloud("query");
  for(double shift:{.30,.45,0.}) {
    auto candidate=fixture::truth();candidate.translation().x()+=shift;
    if(!shift) candidate.linear()=candidate.linear()*Eigen::AngleAxisd(4.*kPi/180.,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    RelocalizationManager manager(fixture::config(),fixture::map(),Eigen::Matrix3d::Identity(),
      [&](const auto&,const auto&,const auto&){MatchResult r;r.success=true;r.T_map_lidar=candidate;return r;});
    fixture::launch(manager,cloud);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.state()==State::VERIFYING);
    REQUIRE(!manager.ingest(fixture::packet(14.,cloud)));
    REQUIRE(manager.state()!=State::VERIFYING);
    REQUIRE(manager.reason().find(shift?"translation":"rotation")!=std::string::npos);
    REQUIRE(!manager.ingest(fixture::packet(14.25,cloud)));
    REQUIRE(!manager.valid());
  }
}
void disagreeingAnchors() {
  const auto config=fixture::config();
  Eigen::Isometry3d previous,anchor,relative=Eigen::Isometry3d::Identity();
  const auto base=fixture::truth();
  auto first=base;first.translation().y()+=.15;
  REQUIRE(!verificationCorrection(config,base,relative,first,nullptr,previous));
  relative.translate(Eigen::Vector3d(.04,0.,0.));
  auto second=base*relative;second.translation().y()-=.15;
  const char* rejection=verificationCorrection(config,base*relative,relative,second,&previous,anchor);
  REQUIRE(rejection && std::string(rejection).find("anchor estimates disagree")!=std::string::npos);
}
void accept_bounded_anchor_corrections() {
  const auto source=fixture::cloud("query");
  RelocalizationManager manager(fixture::config(),fixture::map(),Eigen::Matrix3d::Identity(),
    [](const auto&,const auto&,const auto&){MatchResult r;r.success=true;r.T_map_lidar=fixture::truth();r.T_map_lidar.translation().x()+=.04;return r;});
  fixture::launch(manager,source);
  fixture::await([&]{manager.poll();return !manager.workerBusy();});
  REQUIRE(manager.state()==State::VERIFYING);
  REQUIRE(!manager.ingest(fixture::packet(14.,source)));
  REQUIRE(!manager.ingest(fixture::packet(14.,source))); // duplicate is not scan two
  REQUIRE(manager.state()==State::VERIFYING);
  REQUIRE(manager.ingest(fixture::packet(14.25,source)));
  REQUIRE((manager.recovery().match.T_map_lidar.translation()-fixture::truth().translation()).norm()<.2);
  manager.committed(14.25);REQUIRE(!manager.valid());
  Quality q;q.points=200;q.matches=100;q.raw_rms=.05;
  for(int i=0;i<10;++i){q.stamp=15.+i*.01;manager.updateQuality(q);REQUIRE(!manager.valid());}
  q.stamp=16.;manager.updateQuality(q);REQUIRE(manager.valid());
  REQUIRE(manager.attempts()==0);
  manager.committed(20.);
  q.stamp=20.;manager.updateQuality(q);q.stamp=21.;manager.updateQuality(q);REQUIRE(!manager.valid());
  for(int i=0;i<20;++i)manager.updateQuality(q);REQUIRE(!manager.valid());
  for(int i=1;i<=8;++i){q.stamp=21.+i*.01;manager.updateQuality(q);}
  REQUIRE(manager.valid());
}
void recoveryFailureBudget() {
  auto cfg=fixture::config();
  cfg.max_attempts=2;
  const auto source=fixture::cloud("query");
  RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
    [](const auto&,const auto&,const auto&){MatchResult r;r.success=true;r.T_map_lidar=fixture::truth();return r;});
  double stamp=10.;
  for(int attempt=1;attempt<=cfg.max_attempts;++attempt) {
    for(int scan=0;scan<10 && manager.state()!=State::RELOCALIZING;++scan) {
      stamp+=.25;
      REQUIRE(!manager.ingest(fixture::packet(stamp,source)));
    }
    REQUIRE(manager.state()==State::RELOCALIZING && manager.attempts()==attempt);
    fixture::await([&]{manager.poll();return manager.state()==State::VERIFYING;});
    stamp+=.25;REQUIRE(!manager.ingest(fixture::packet(stamp,source)));
    stamp+=.25;REQUIRE(manager.ingest(fixture::packet(stamp,source)));
    manager.committed(stamp);
    Quality bad;bad.stamp=stamp+.01;bad.solved=false;
    manager.updateQuality(bad);
    REQUIRE(manager.attempts()==attempt);
    REQUIRE(manager.state()==(attempt<cfg.max_attempts ? State::LOST : State::FAILED));
  }
  REQUIRE(!manager.ingest(fixture::packet(stamp+1.,source)));
  REQUIRE(manager.state()==State::FAILED && !manager.valid());
  manager.request("manual retry");
  REQUIRE(manager.attempts()==0);
}
void movingRecovery() {
  auto cfg=fixture::config();
  cfg.motion_query=true;
  const auto cloud=fixture::cloud("query");
  const Eigen::Vector3d speed(.50,.12,0.);
  auto pose=[&](double t) {
    Eigen::Isometry3d local=Eigen::Isometry3d::Identity();
    local.translation()=t*speed;
    local.linear()=Eigen::AngleAxisd(.15*t,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return local;
  };
  auto packet=[&](int frame) {
    const double t=frame*.1;
    Cloud current;
    pcl::transformPointCloud(cloud,current,pose(t).inverse().matrix().cast<float>());
    auto p=fixture::packet(10.+t,current);
    for(auto& sample:p.imu) sample.gyro.z()=.15; // exceeds the stationary limit
    return p;
  };
  std::atomic<bool> release{false};
  RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
    [&](const Cloud&,const Eigen::Vector3d&,const std::atomic<bool>& cancel) {
      while(!release && !cancel) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      MatchResult result;result.success=true;result.T_map_lidar=fixture::truth();return result;
    });
  int frame=0;
  for(;frame<20 && manager.state()!=State::RELOCALIZING;++frame) REQUIRE(!manager.ingest(packet(frame)));
  REQUIRE(manager.state()==State::RELOCALIZING);
  const auto generation=manager.attemptId();
  for(int i=0;i<100;++i) {
    REQUIRE(!manager.ingest(packet(frame++)));
    REQUIRE(manager.attemptId()==generation && manager.state()==State::RELOCALIZING);
  }
  release=true;
  fixture::await([&]{manager.poll();return manager.state()==State::VERIFYING;});
  auto missing=packet(frame++);
  missing.cloud.clear();
  REQUIRE(!manager.ingest(missing));
  REQUIRE(manager.state()==State::VERIFYING);
  REQUIRE(!manager.ingest(packet(frame++))); // One independent scan cannot release a map pose.
  REQUIRE(manager.ingest(packet(frame)));
  const auto& recovery=manager.recovery();
  REQUIRE(recovery.moving && !manager.valid());
  const auto expected=fixture::truth()*pose(frame*.1);
  REQUIRE((recovery.match.T_map_lidar.translation()-expected.translation()).norm()<.10);
  REQUIRE((pose(frame*.1).linear()*recovery.velocity_lidar-speed).norm()<.20);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"InconsistentAnchorEstimates",disagreeingAnchors},
    {"MovingQueryIndependentRecovery",movingRecovery},
    {"UnconfirmedRecoveriesConsumeAttempts",recoveryFailureBudget},
    {"StaleGenerationDiscarded",stale},
    {"TimeoutCancelAndLateCompletion",timeout},
    {"RecoveryNeedsFramesAndDuration",accept_bounded_anchor_corrections},
    {"accept_bounded_anchor_corrections",accept_bounded_anchor_corrections},
    {"reject_common_large_correction",reject_common_large_correction}
  });
}
