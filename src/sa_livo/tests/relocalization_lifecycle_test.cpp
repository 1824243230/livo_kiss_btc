#include "localization_fixture.h"
#include "directional_evidence.h"
#include <fstream>
#include <pcl/common/transforms.h>

using namespace sa_localization;
namespace {
void FreshTransverseWall() {
  using namespace directional_test;
  Cloud hall,wall;
  for(int i=-50;i<=40;++i) {
    const float x=.2f*i;
    for(int j=-5;j<=6;++j)for(float sign:{-1.f,1.f})
      hall.emplace_back(x,sign*1.6f+.04f*std::sin(x),.20f*j);
    for(int j=-7;j<=7;++j)hall.emplace_back(x,.20f*j,-1.2f);
  }
  for(int i=-6;i<=6;++i)for(int j=-4;j<=6;++j)wall.emplace_back(8.f,.2f*i,.2f*j);
  enum Scenario {FreshWall,LastAttempt,AlreadyVisible,UnrelatedWalls};
  for(auto mode:{FreshWall,LastAttempt,AlreadyVisible,UnrelatedWalls}) {
    auto cfg=fixture::config();
    cfg.direction_check_en=cfg.multi_hypothesis_en=cfg.motion_query=cfg.async_verify_en=true;
    cfg.gravity_search=true;cfg.retry_delay=1.e-6;cfg.max_attempts=mode==LastAttempt?1:2;
    RelocalizationManager manager(cfg,EvidenceFixture::map(scene()),Eigen::Matrix3d::Identity(),match);
    auto drain=[&]{fixture::await([&]{manager.poll();return !manager.workerBusy();});};
    int i=0;
    auto next=[&](bool transverse,float offset=0.f) {
      const double t=.1*i++;
      Cloud cloud=hall;
      if(transverse)for(auto pt:wall) {pt.x+=offset;cloud.push_back(pt);}
      const Eigen::AngleAxisf back(float(-.1*t),Eigen::Vector3f::UnitZ());
      for(auto& pt:cloud)pt.getVector3fMap()=back*pt.getVector3fMap();
      auto p=fixture::packet(10.+t,cloud);
      p.scan_id=uint64_t(std::llround((p.stamp-.09)*1.e9));
      p.imu.clear();
      for(int k=0;k<=10;++k)
        p.imu.push_back({p.stamp-.1+.01*k,Vec(0.,0.,9.81),Vec(0.,0.,.1)});
      return p;
    };
    while(i<16 && manager.state()!=State::RELOCALIZING)
      REQUIRE(!manager.ingest(next(mode==AlreadyVisible)));
    drain();
    REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==2);
    const auto session=manager.querySession();
    // A one-second query can launch before its tilt is supported. Two
    // transverse scans during that period must not force a new search.
    REQUIRE(!manager.localMotion().gravityReliable());
    for(int k=0;k<2;++k) {
      REQUIRE(!manager.ingest(next(true)));
      drain();
      REQUIRE(!manager.localMotion().gravityReliable());
      REQUIRE(manager.hypotheses()==2 && manager.querySession()==session);
    }
    while(i<16 && !manager.localMotion().gravityReliable()) {
      REQUIRE(!manager.ingest(next(mode==AlreadyVisible)));
      drain();
      REQUIRE(manager.hypotheses()==2 && manager.querySession()==session);
    }
    REQUIRE(manager.localMotion().gravityReliable());
    // A single transient patch, then two fresh scans of the same wall.
    for(bool seen:{true,false,true}) {
      REQUIRE(!manager.ingest(next(seen)));
      drain();
      REQUIRE(manager.hypotheses()==2 && manager.querySession()==session);
    }
    REQUIRE(!manager.ingest(next(true,mode==UnrelatedWalls?2.f:0.f)));
    drain();
    if(mode!=FreshWall) {
      REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==2);
      continue;
    }
    REQUIRE(manager.state()==State::COLLECTING && manager.querySession()>session);
    REQUIRE(manager.attempts()==1 && !manager.valid() && manager.hypotheses()==0);
    REQUIRE(manager.reason().find("transverse")!=std::string::npos);
    const double boundary=manager.processedStamp();
    auto stale=next(true);stale.session=session;
    REQUIRE(!manager.ingest(stale) && manager.processedStamp()==boundary);
    auto overlap=next(true);
    overlap.scan_id=uint64_t(std::llround((boundary-.001)*1.e9));
    REQUIRE(!manager.ingest(overlap) && manager.localMotion().stamp<0.);
    while(i<40 && manager.state()==State::COLLECTING)REQUIRE(!manager.ingest(next(true)));
    drain();
    REQUIRE(manager.attempts()==2 && manager.processedStamp()>boundary+cfg.stationary_seconds);
    REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==2 && !manager.valid());
  }
}
void TwoFreshScansAfterDecision() {
  using namespace directional_test;
  const auto source=fixture::cloud("query");
  enum Check {Fresh,Version,Expired,Correction,Timeout,Reordered,DelayedCurrent,MotionLimit,LatePoll,LateDelivery,
              AtBoundary,RevisionChanged,StreamGap,NewSession,ClockReset,LateBoundary,StaleSensor,AtDeadline};
  for(auto scenario:{Fresh,Version,Expired,Correction,Timeout,Reordered,DelayedCurrent,MotionLimit,LatePoll,LateDelivery,
                     AtBoundary,RevisionChanged,StreamGap,NewSession,ClockReset,LateBoundary,StaleSensor,AtDeadline}) {
    auto cfg=fixture::config();
    if(scenario==Fresh)cfg.query_record_dir=fixture::output("commit_log").string();
    cfg.direction_check_en=cfg.multi_hypothesis_en=true;
    cfg.continue_after_motion=scenario==DelayedCurrent || scenario==MotionLimit || scenario>=AtBoundary;
    cfg.async_verify_en=cfg.continue_after_motion || scenario==Expired || scenario==LatePoll || scenario==LateDelivery;
    if(scenario==Timeout)cfg.match_timeout=.3;
    if(scenario==AtDeadline)cfg.match_timeout=.5;
    // Perturb the near-field fit independently of local odometry and far evidence.
    auto map=EvidenceFixture::map(scene(),scenario==Correction?.27:0.);
    RelocalizationManager manager(cfg,map,Eigen::Matrix3d::Identity(),match);
    const double start=launch(manager,source);
    auto drain=[&] {fixture::await([&]{manager.poll();return !manager.workerBusy();});};
    for(int i=1;i<=2;++i) {
      REQUIRE(!manager.ingest(packet(start+.1*i,source)));
      drain();
    }
    REQUIRE(manager.hypotheses()==1 && manager.state()==State::VERIFYING);
    auto first=packet(start+.3,source);
    if(scenario==Timeout) {
      REQUIRE(!manager.ingest(first));REQUIRE(manager.state()!=State::VERIFYING);
      continue;
    }
    if(scenario==Fresh || scenario==Reordered) {
      auto used=packet(start+.2,source);
      used.stamp=start+.25;
      REQUIRE(!manager.ingest(used));
      if(scenario==Reordered) {
        REQUIRE(!manager.ingest(packet(start+.1,source)));
        REQUIRE(manager.state()!=State::VERIFYING && !manager.valid());
        continue;
      }
    }
    REQUIRE(!manager.ingest(first));
    drain();
    REQUIRE(!manager.takeConfirmedAtBoundary(0,first.stamp));
    if(scenario==Correction) {
      REQUIRE(manager.state()!=State::VERIFYING && !manager.valid());
      REQUIRE(manager.reason().find("translation correction")!=std::string::npos);
      continue;
    }
    REQUIRE(!manager.ingest(first));
    auto second=packet(start+.4,source,(scenario==DelayedCurrent || scenario==AtBoundary)?.04:0.);
    if(scenario==Version)second.propagation_version=1;
    if(scenario==Fresh) {
      auto duplicate=first;duplicate.stamp=start+.35;
      REQUIRE(!manager.ingest(duplicate));
      REQUIRE(manager.ingest(second));
      REQUIRE(!manager.ingest(packet(start+.5,source)));
      REQUIRE(!manager.valid() && std::abs(manager.recovery().stamp-(start+.4))<1.e-8);
      auto recorded=[&] {
        std::ifstream trace(cfg.query_record_dir+"/verification.jsonl");
        std::string line;
        while(std::getline(trace,line))
          if(line.find("\"event\":\"recovery\"")!=std::string::npos)return true;
        return false;
      };
      REQUIRE(!recorded());
      manager.committed(manager.recovery().stamp);
      REQUIRE(recorded());
      REQUIRE(manager.state()==State::RECOVERING && !manager.valid());
      continue;
    }
    REQUIRE(!manager.ingest(second));
    // Sensor time advances only 0.1 s. Wall freshness starts at enqueue and
    // includes completed work awaiting polling and confirmation awaiting use.
    if(scenario==LatePoll)std::this_thread::sleep_for(std::chrono::milliseconds(600));
    drain();
    if(scenario>=AtBoundary) {
      // A ready second fit can be taken before consuming another scan, even
      // if the next inter-scan displacement would exceed the carry limit.
      REQUIRE(manager.hasConfirmedAtBoundary() && !manager.valid());
      REQUIRE(!manager.takeConfirmedAtBoundary(0,second.stamp-.001));
      REQUIRE(manager.hasConfirmedAtBoundary());
      if(scenario==NewSession)manager.request("manual request");
      if(scenario==ClockReset)manager.clockReset();
      if(scenario==StreamGap)manager.sensorWait("IMU gap");
      if(scenario==LateBoundary)std::this_thread::sleep_for(std::chrono::milliseconds(600));
      const double now=second.stamp+(scenario==LateBoundary?-.001:scenario==StaleSensor?.6:scenario==AtDeadline?.15:0.);
      REQUIRE(manager.takeConfirmedAtBoundary(scenario==RevisionChanged?1:0,now)==(scenario==AtBoundary));
      REQUIRE(!manager.hasConfirmedAtBoundary() && !manager.takeConfirmedAtBoundary(0,second.stamp));
      REQUIRE(manager.processedStamp()==(scenario==ClockReset?-1.:second.stamp) && !manager.valid());
      if(scenario==AtBoundary) {
        const auto& recovery=manager.recovery();
        REQUIRE(recovery.stamp==second.stamp && recovery.session==manager.querySession());
        REQUIRE(recovery.match.success && recovery.moving && recovery.velocity_variance>0.);
        REQUIRE((recovery.match.T_map_lidar.translation()-fixture::truth()*Vec(.04,0.,0.)).norm()<.025);
        manager.committed(recovery.stamp);
        REQUIRE(manager.state()==State::RECOVERING && !manager.valid());
      } else {
        REQUIRE(!manager.recovery().match.success && manager.state()!=State::VERIFYING);
      }
      continue;
    }
    if(scenario==LateDelivery) {
      std::this_thread::sleep_for(std::chrono::milliseconds(600));
      REQUIRE(!manager.ingest(packet(start+.5,source)));
    }
    if(scenario==LateDelivery || scenario==LatePoll) {
      REQUIRE(manager.state()!=State::VERIFYING && !manager.valid() && !manager.recovery().match.success);
      REQUIRE(manager.reason().find("expired")!=std::string::npos);
      continue;
    }
    if(scenario==MotionLimit) {
      REQUIRE(!manager.ingest(packet(start+.5,source,.25)));
      REQUIRE(manager.state()!=State::VERIFYING && !manager.valid());
      REQUIRE(manager.reason().find("propagation")!=std::string::npos);
    } else if(scenario==DelayedCurrent) {
      REQUIRE(manager.ingest(packet(start+.5,source,.08)));
      const auto& recovery=manager.recovery();
      REQUIRE(!manager.valid() && recovery.moving && recovery.velocity_variance>0.);
      REQUIRE(std::abs(recovery.stamp-(start+.5))<1.e-7);
      REQUIRE((recovery.match.T_map_lidar.translation()-fixture::truth()*Vec(.08,0.,0.)).norm()<.025);
      REQUIRE(recovery.match.covariance.diagonal().minCoeff()>0.);
    } else {
      if(scenario==Expired)REQUIRE(!manager.ingest(packet(start+1.01,source)));
      REQUIRE(manager.state()!=State::VERIFYING && !manager.valid() && !manager.recovery().match.success);
    }
  }
}
void CancelStaleVerifier() {
  auto cfg=fixture::config();
  cfg.async_verify_en=cfg.multi_hypothesis_en=true;
  const auto cloud=fixture::cloud("query");
  enum Stop {Manual,Reset,Gap,Timeout,ReplaceMap,Destroy};
  for(auto stop:{Manual,Reset,Gap,Timeout,ReplaceMap,Destroy}) {
    auto map=fixture::map();
    cfg.match_timeout=stop==Timeout?.4:30.;
    auto manager=std::make_unique<RelocalizationManager>(cfg,map,Eigen::Matrix3d::Identity(),
        [](const auto&,const auto&,const auto&){
          MatchResult r;r.success=r.search_complete=true;r.T_map_lidar=fixture::truth();return r;
        });
    fixture::launch(*manager,cloud);
    fixture::await([&]{manager->poll();return manager->state()==State::VERIFYING;});
    const uint64_t generation=manager->attemptId();
    auto p=fixture::packet(manager->processedStamp()+.1,cloud);
    p.scan_id=uint64_t(std::llround((p.stamp-.02)*1.e9));
    std::promise<void> release,entered;
    auto gate=std::async(std::launch::async,[&] {
      std::unique_lock<std::mutex> lock(EvidenceFixture::refinement(*map));
      entered.set_value();
      return release.get_future().wait_for(std::chrono::seconds(3))==std::future_status::ready;
    });
    struct Release {std::promise<void>& signal;bool done=false;
      void open(){if(!done)signal.set_value();done=true;}
      ~Release(){open();}
    } guard{release};
    entered.get_future().wait();
    REQUIRE(!manager->ingest(p));
    REQUIRE(manager->workerBusy() && manager->state()==State::VERIFYING);
    if(stop==Destroy || stop==ReplaceMap) {
      std::weak_ptr<const PriorMapManager> old=map;
      auto stopped=std::async(std::launch::async,[m=std::move(manager)]()mutable{m.reset();});
      if(stop==ReplaceMap) {
        manager=std::make_unique<RelocalizationManager>(cfg,fixture::map(),Eigen::Matrix3d::Identity());
        REQUIRE(manager->state()==State::WAIT_SENSOR && manager->attempts()==0);
      }
      guard.open();stopped.get();REQUIRE(gate.get());map.reset();
      REQUIRE(old.expired());
      if(manager)REQUIRE(!manager->valid() && manager->hypotheses()==0);
      continue;
    }
    if(stop==Manual)manager->request("cancel verification");
    if(stop==Reset)manager->clockReset();
    if(stop==Gap)manager->sensorWait("sensor gap");
    if(stop==Timeout)fixture::await([&] {manager->poll();return manager->attemptId()>generation;});
    REQUIRE(manager->attemptId()>generation);
    const auto reason=manager->reason();
    if(stop==Timeout)REQUIRE(reason.find("timeout")!=std::string::npos);
    guard.open();REQUIRE(gate.get());
    fixture::await([&] {manager->poll();return !manager->workerBusy();});
    REQUIRE(!manager->valid() && manager->state()!=State::VERIFYING);
    REQUIRE(manager->reason()==reason && manager->hypotheses()==0 && !manager->recovery().match.success);
  }
}

void OneClusterStillPending() {
  auto cfg=fixture::config();
  cfg.direction_check_en=cfg.multi_hypothesis_en=true;
  const auto cloud=fixture::cloud("query");
  for(bool diagnostics:{false,true}) {
    if(diagnostics) cfg.query_record_dir=fixture::output("one_cluster").string();
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
        [](const auto&,const auto&,const auto&) {
          MatchResult match; match.success=match.search_complete=true;
          match.T_map_lidar=fixture::truth();match.overlap=.999;match.rmse=.005;return match;
        });
    fixture::launch(manager,cloud);
    fixture::await([&] {manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==1);
    const double start=manager.processedStamp();
    for(int i=1;i<=5;++i) {
      auto p=fixture::packet(start+.1*i,cloud);
      p.scan_id=uint64_t(std::llround((p.stamp-.02)*1e9));
      p.imu.insert(p.imu.begin(),{{p.stamp-.1,Eigen::Vector3d(0,0,9.81)}, {p.stamp-.06,Eigen::Vector3d(0,0,9.81)}});
      REQUIRE(!manager.ingest(p));
      REQUIRE(manager.state()==State::VERIFYING && !manager.valid());
    }
    REQUIRE(manager.reason().find("independent evidence")!=std::string::npos);
    manager.request("manually cancelled");
    REQUIRE(!manager.valid() && manager.hypotheses()==0);
  }
}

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
  // A small rotation about a distant sensor can move the original place
  // well outside the allowed translation even if two such fits agree.
  auto cfg=config;
  cfg.direction_check_en=cfg.multi_hypothesis_en=true;
  relative.translation().x()=30.;
  auto rotated=base*relative;
  rotated.rotate(Eigen::AngleAxisd(kPi/180.,Eigen::Vector3d::UnitZ()));
  rejection=verificationCorrection(cfg,base*relative,relative,rotated,nullptr,anchor);
  REQUIRE(rejection && std::string(rejection).find("launch anchor")!=std::string::npos);
  rotated=base*relative;
  rotated.rotate(Eigen::AngleAxisd(.1*kPi/180.,Eigen::Vector3d::UnitZ()));
  REQUIRE(!verificationCorrection(cfg,base*relative,relative,rotated,nullptr,anchor));
}
Packet movingScan(int frame,const Cloud& world) {
  const double t=.1*frame;
  auto pose=[](double s) {
    Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
    p.linear()=Eigen::AngleAxisd(.23*s+.22*s*s,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    p.translation().x()=.35*s+.55*s*s;
    return p;
  };
  Packet p;p.stamp=10.+t;
  for(int i=0;i<=10;++i) {
    const double s=t-.1+.01*i;
    p.imu.push_back({10.+s,pose(s).linear().transpose()*Eigen::Vector3d(1.1,0,9.81),Eigen::Vector3d(0,0,.23+.44*s)});
  }
  for(size_t i=0;i<world.size();++i) {
    const double offset=-.09*(i%31)/30.;
    p.point_time_from_end.push_back(offset);
    auto point=world[i];
    point.getVector3fMap()=(pose(t+offset).inverse()*point.getVector3fMap().cast<double>()).cast<float>();
    p.cloud.push_back(point);
  }
  return p;
}
// The first sweep of a moving cold start needs a translational deskew
// once speed becomes measurable. A later launch must not freeze a failed
// short-window gravity estimate for the entire search.
void SearchMotionContinuity() {
  const Cloud world=fixture::cloud("query");
  for(int mode=0;mode<5;++mode) {
    auto cfg=fixture::config();
    cfg.direction_check_en=cfg.multi_hypothesis_en=cfg.motion_query=true;
    cfg.stationary_frames=3;cfg.stationary_seconds=.25;
    const auto blocked=[](const Cloud&,const Eigen::Vector3d&,const std::atomic<bool>& stop) {
      while(!stop.load())std::this_thread::sleep_for(std::chrono::milliseconds(1));
      return MatchResult{};
    };
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),blocked);
    double max_error=0.,max_speed_error=0.,max_angle=0.;
    const double speed=2.4;
    for(int i=0;i<=17;++i) {
      Packet p;
      p.stamp=10.+.1*i;p.scan_id=uint64_t(std::llround((p.stamp-.09)*1.e9));
      for(int k=0;k<=10;++k)p.imu.push_back({p.stamp-.1+.01*k,Eigen::Vector3d(0,0,(mode==2 || mode==4)?5.:9.81)});
      for(size_t j=0;j<world.size();++j) {
        const double offset=-.09*(j%31)/30.;
        Eigen::Vector3d xyz=world[j].getVector3fMap().cast<double>();
        xyz.x()-=speed*(.1*i+offset);
        // Two sweeps follow a moving surface despite the inertial coast.
        if((mode==4 && i==12) || (mode==3 && (i==12 || i==13)))xyz.x()+=.20;
        // A brief coherent scan error should not turn a straight-line
        // coast into a rotation or large changes in deskew velocity.
        if(mode==1 && i==11) {
          xyz.x()+=.09;
          xyz=Eigen::AngleAxisd(.015,Eigen::Vector3d::UnitZ())*xyz;
        }
        p.point_time_from_end.push_back(float(offset));
        p.cloud.emplace_back(xyz.x(),xyz.y(),xyz.z());
      }
      REQUIRE(!manager.ingest(p));
      // A near-perfect short fit still shares a common scan pose error.
      // Accumulating more points cannot replace a temporal baseline.
      if(i==10) REQUIRE(!manager.localMotion().gravityReliable());
      if(i>=4) {
        REQUIRE(manager.state()==State::RELOCALIZING);
        const auto& motion=manager.localMotion();
        max_error=std::max(max_error,std::abs(motion.pose.translation().x()-.1*i*speed));
        max_speed_error=std::max(max_speed_error,std::abs(motion.velocity.x()-speed));
        max_angle=std::max(max_angle,Eigen::AngleAxisd(motion.pose.linear()).angle());
      }
    }
    REQUIRE(max_error<.08);
    REQUIRE(max_speed_error<.50);
    REQUIRE(max_angle<.008);
    REQUIRE(manager.localMotion().gravityReliable()==(mode!=2 && mode!=4));
    manager.clockReset();
    REQUIRE(!manager.localMotion().gravityReliable());
    REQUIRE(manager.localMotion().velocity.isZero());
  }
  // A LiDAR offset from a coasting IMU acquires transverse speed
  // during a turn even before the gravity estimate can be trusted.
  // The previous physical IMU sample need not be at the scan boundary.
  for(bool brackets:{false,true}) {
    auto cfg=fixture::config();
    cfg.direction_check_en=cfg.multi_hypothesis_en=cfg.motion_query=true;
    cfg.stationary_frames=3;cfg.stationary_seconds=.25;
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
        [](const Cloud&,const Eigen::Vector3d&,const std::atomic<bool>& stop) {
          while(!stop.load())std::this_thread::sleep_for(std::chrono::milliseconds(1));
          return MatchResult{};
        });
    const Eigen::Vector3d arm(.48,-.04,.02),coast(1.7,0.,0.);
    const auto rate=[](double t){return 1.2*std::max(0.,t-.4);};
    auto rotation=[&](double t){return Eigen::AngleAxisd(.5*rate(t)*(t-.4),Eigen::Vector3d::UnitZ());};
    double last=-.1,t=0.;
    for(int i=0;i<16;++i) {
      Packet p;p.imu_to_lidar=arm;p.stamp=10.+t;
      p.scan_id=uint64_t(std::llround((p.stamp-.07)*1.e9));
      auto sample=[&](double s) {
        p.imu.push_back({10.+s,Eigen::Vector3d(0,0,5.),Eigen::Vector3d(0,0,rate(s))});
      };
      if(brackets)sample(last-.015);
      for(int j=0;j<=10;++j)sample(last+(t-last)*j/10.);
      if(brackets)sample(t+.015);
      for(size_t k=0;k<world.size();++k) {
        const double off=-.07*(k%31)/30.,s=t+off;
        const Eigen::Vector3d pt=rotation(s).inverse()*(world[k].getVector3fMap().cast<double>()-s*coast+arm)-arm;
        p.point_time_from_end.push_back(float(off));
        p.cloud.emplace_back(pt.x(),pt.y(),pt.z());
      }
      REQUIRE(!manager.ingest(p));
      if(i>6) {
        const auto& motion=manager.localMotion();
        REQUIRE(manager.state()==State::RELOCALIZING && !motion.gravityReliable());
        const Eigen::Vector3d v=coast+rotation(t)*(Eigen::Vector3d(0.,0.,rate(t)).cross(arm));
        REQUIRE((motion.velocity-v).norm()<.08);
      }
      last=t;
      t+=(i%2?.12:.08);
    }
  }
}
void MovingGravityWindow() {
  // Constant world acceleration and yaw acceleration. A few mm of periodic
  // range jitter make a three-frame second difference unreliable.
  const auto world=fixture::cloud("query");
  const Eigen::Vector3d down=Eigen::Vector3d(.14,-.16,-1.).normalized();
  for(int scenario=0;scenario<3;++scenario) {
    auto cfg=fixture::config();
    cfg.motion_query=cfg.multi_hypothesis_en=cfg.gravity_search=true;
    if(scenario==2) {cfg.stationary_frames=3;cfg.stationary_seconds=.3;}
    Eigen::Vector3d submitted=Eigen::Vector3d::Constant(42.);
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
        [&](const auto&,const auto& g,const auto&) {
          submitted=g;
          MatchResult r;r.search_complete=r.success=true;r.T_map_lidar=fixture::truth();
          return r;
        });
    for(int i=0;i<15 && manager.state()!=State::RELOCALIZING;++i) {
      auto p=movingScan(i,world);
      p.imu_to_lidar=Eigen::Vector3d(.12,-.05,.04);
      p.acc_bias=Eigen::Vector3d(.08,-.04,.03);
      for(auto& a:p.imu) {
        const double s=a.stamp-10.;
        const Eigen::AngleAxisd back(-.23*s-.22*s*s,Eigen::Vector3d::UnitZ());
        const auto w=a.gyro;
        const Eigen::Vector3d alpha(0.,0.,.44);
        a.acceleration=back*(Eigen::Vector3d(1.1,0.,0.)-(scenario==1?5.:9.81)*down)
          -alpha.cross(p.imu_to_lidar)-w.cross(w.cross(p.imu_to_lidar))+p.acc_bias;
      }
      for(auto& pt:p.cloud)pt.z+=i%2?.007f:-.007f;
      REQUIRE(!manager.ingest(p));
    }
    REQUIRE(manager.state()==State::RELOCALIZING);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.state()==State::VERIFYING);
    if(scenario==0) {
      REQUIRE(manager.localMotion().gravityReliable());
      REQUIRE(std::abs(submitted.norm()-1.)<1.e-6);
      REQUIRE((submitted-down).norm()<.035);
    } else {
      REQUIRE(!manager.localMotion().gravityReliable());
      REQUIRE(submitted.isZero());
    }
    manager.clockReset();
    REQUIRE(!manager.localMotion().gravityReliable());
  }
}
void MovingQueryContinuity() {
  auto cfg=fixture::config();cfg.motion_query=true;cfg.multi_hypothesis_en=true;
  cfg.stationary_seconds=.32;cfg.stationary_frames=3;
  const auto world=fixture::cloud("query");
  Eigen::Isometry3d local;
  {
    // Interval velocities are centred at 0.05 and 0.20 s.
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity());
    REQUIRE(!manager.ingest(movingScan(0,world)));
    REQUIRE(!manager.ingest(movingScan(1,world)));
    const Eigen::Vector3d first=manager.localMotion().pose.translation();
    auto next=movingScan(3,world);
    auto mid=movingScan(2,world);
    next.imu.insert(next.imu.begin(),mid.imu.begin(),mid.imu.end()-1);
    REQUIRE(!manager.ingest(next));
    const auto& motion=manager.localMotion();
    REQUIRE(std::abs(motion.stamp-10.3)<1e-6);
    const Eigen::Vector3d v=(motion.pose.translation()-first)/.2;
    REQUIRE((motion.velocity-v-.1*(v-first/.1)/.15).norm()<1e-6);
  }
  for(bool gravity:{false,true}) {
    cfg.gravity_search=gravity;
    Eigen::Vector3d submitted;
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
        [&](const Cloud&,const Eigen::Vector3d& g,const std::atomic<bool>&) {
      submitted=g;
      MatchResult r;r.success=r.search_complete=true;r.T_map_lidar=fixture::truth();return r;
    });
    int frame=0;
    while(frame<8 && manager.state()!=State::RELOCALIZING) REQUIRE(!manager.ingest(movingScan(frame++,world)));
    REQUIRE(manager.state()==State::RELOCALIZING);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.state()==State::VERIFYING);
    REQUIRE(submitted.isZero() || std::abs(submitted.x())<.06);
    const auto& motion=manager.localMotion();
    REQUIRE(motion.rotation_variance>0 && motion.gravity_variance>0 && motion.bias_variance>0);
    REQUIRE(std::abs(motion.pose.translation().x()-(.35+.55*.1*(frame-1))*.1*(frame-1))<.08);
    REQUIRE(std::abs(Eigen::AngleAxisd(motion.pose.linear()).angle()-(.23+.22*.1*(frame-1))*.1*(frame-1))<.03);
    if(gravity) REQUIRE(local.matrix().isApprox(motion.pose.matrix(),1e-4));
    else local=motion.pose;
    // A rotating scanner can place a few returns in the previous packet's
    // time span. Only the uncovered returns belong to this integration.
    auto overlap=movingScan(frame++,world);
    overlap.cloud.push_back(pcl::PointXYZ(7.f,8.f,9.f));
    overlap.point_time_from_end.push_back(-.100040);
    REQUIRE(!manager.ingest(overlap));
    REQUIRE(manager.state()==State::VERIFYING);
    auto broken=movingScan(frame++,world);
    broken.imu.erase(broken.imu.begin()+1,broken.imu.end()-1);
    const auto generation=manager.attemptId();
    REQUIRE(!manager.ingest(broken));
    REQUIRE(manager.attemptId()>generation && manager.state()==State::COLLECTING && !manager.valid());
    REQUIRE(manager.reason().find("IMU")!=std::string::npos);
    REQUIRE(!manager.ingest(movingScan(frame,world)));
    REQUIRE(manager.attempts()==1 && !manager.valid());
  }
}
void IndependentVerificationAfterSelection() {
  auto cfg=fixture::config();cfg.multi_hypothesis_en=true;cfg.continue_after_motion=true;
  cfg.verify_translation=.10;cfg.motion_parallax=.035;
  const auto world=fixture::cloud("query");
  auto map=fixture::map();
  auto other=fixture::truth();other.translation().x()+=32.;
  Cloud repeated=map->cloud(),copy;
  auto offset=Eigen::Isometry3f::Identity();offset.translation().x()=32.f;
  pcl::transformPointCloud(repeated,copy,offset.matrix());repeated+=copy;
  auto prior=std::make_shared<PriorMapManager>(cfg,map->metadata(),repeated);
  auto scan=[&](int i) {
    auto p=fixture::packet(11.25+.1*i,world);
    p.imu.clear();
    for(int j=0;j<=10;++j)p.imu.push_back({p.stamp-.1+j*.01,Eigen::Vector3d(0,0,9.81),Eigen::Vector3d::Zero()});
    for(auto& point:p.cloud)point.x-=.06*i;
    return p;
  };
  for(int variant:{0,1,2}) {
    RelocalizationManager manager(cfg,prior,Eigen::Matrix3d::Identity(),
        [&](const auto&,const auto&,const auto&) {
      MatchResult r,a,b;r.search_complete=a.success=b.success=true;
      a.T_map_lidar=fixture::truth();b.T_map_lidar=other;
      // Two indistinguishable rooms must survive new scans. In the other
      // trials one coarse candidate is displaced beyond the verification gate.
      if(variant!=0)b.T_map_lidar.translation().x()+=.18;
      if(variant==2)std::swap(a,b);
      r.candidates={a,b};r.reason="ambiguous global candidates";return r;
    });
    fixture::launch(manager,world);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==2);
    int i=1;
    while(i<=5 && manager.hypotheses()>1) REQUIRE(!manager.ingest(scan(i++)));
    if(variant==0) {
      REQUIRE(manager.hypotheses()==2 && !manager.valid());
      const auto session=manager.querySession();
      manager.request("restart while ambiguous");
      auto old=scan(i);old.session=session;
      REQUIRE(!manager.ingest(old) && manager.hypotheses()==0);
      REQUIRE(manager.processedStamp()<old.stamp);
      continue;
    }
    REQUIRE(manager.hypotheses()==1 && !manager.valid());
    REQUIRE(!manager.ingest(scan(i-1)));
    REQUIRE(!manager.ingest(scan(i)));
    REQUIRE(!manager.ingest(scan(i++)));
    REQUIRE(manager.ingest(scan(i)));
    REQUIRE(manager.recovery().moving && manager.recovery().velocity_lidar.x()>.35);
    REQUIRE(manager.recovery().match.covariance.trace()>0);
    manager.committed(manager.recovery().stamp);
    REQUIRE(!manager.valid() && manager.state()==State::RECOVERING);
  }
  RelocalizationManager rejected(cfg,prior,Eigen::Matrix3d::Identity(),
      [](const auto&,const auto&,const auto&) {
    MatchResult r;r.search_complete=r.success=true;r.T_map_lidar=fixture::truth();
    r.T_map_lidar.translation().x()+=.3;return r;
  });
  fixture::launch(rejected,world);
  fixture::await([&]{rejected.poll();return !rejected.workerBusy();});
  REQUIRE(!rejected.ingest(scan(1)) && rejected.state()!=State::VERIFYING);
  REQUIRE(rejected.reason().find("translation")!=std::string::npos);
  disagreeingAnchors();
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
void stationaryGap() {
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=true;
  const auto cloud=fixture::cloud("query");
  RelocalizationManager m(cfg,fixture::map(),Eigen::Matrix3d::Identity());
  auto first=fixture::packet(10.,cloud);
  first.scan_id=9900000000;
  m.ingest(first);
  const auto session=m.querySession();
  auto gap=fixture::packet(10.1,cloud);
  gap.scan_id=10000000000;
  gap.imu.front().stamp=10.;
  REQUIRE(!m.ingest(gap));
  REQUIRE(m.querySession()!=session);
  REQUIRE(m.state()==State::WAIT_SENSOR);
}
void stationaryLaunchThenMotion() {
  const auto cloud=fixture::cloud("query");
  auto cfg=fixture::config();
  cfg.continue_after_motion=true;
  enum Scenario { Moving, DelayedDeparture, Still, Gap };
  for(auto scenario:{Moving,DelayedDeparture,Still,Gap}) {
    Worker worker;
    RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
      [&](const auto& s,const auto& g,const auto& c){return worker.run(s,g,c);});
    struct Release {Worker& w;~Release(){w.finish();}} release{worker};
    fixture::launch(manager,cloud);
    worker.entered.get_future().wait();
    const auto generation=manager.attemptId();
    const double origin=manager.processedStamp();
    const int departure=scenario==DelayedDeparture ? 5 : 0;
    auto moved=[&](int i) {
      const double dt=scenario==Still || i<=departure ? 0. : .1*(i-departure);
      Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
      pose.translation().x()=.6*dt;
      pose.linear()=Eigen::AngleAxisd(.1*dt,Eigen::Vector3d::UnitZ()).toRotationMatrix();
      Cloud current;
      pcl::transformPointCloud(cloud,current,pose.inverse().matrix().cast<float>());
      auto p=fixture::packet(origin+.1*i,current);
      if(dt>0) for(auto& sample:p.imu) sample.gyro.z()=.1;
      return p;
    };
    if(scenario==Gap) {
      REQUIRE(!manager.ingest(moved(7)));
      worker.finish();
      fixture::await([&]{manager.poll();return !manager.workerBusy();});
      REQUIRE(worker.cancelled && manager.attemptId()>generation);
      REQUIRE(manager.state()==State::WAIT_STATIONARY && !manager.valid());
      continue;
    }
    for(int i=1;i<=12;++i) {
      REQUIRE(!manager.ingest(moved(i)));
      REQUIRE(manager.attemptId()==generation && manager.state()==State::RELOCALIZING);
    }
    worker.finish();
    fixture::await([&]{manager.poll();return manager.state()==State::VERIFYING;});
    REQUIRE(!manager.ingest(moved(13)));
    REQUIRE(!manager.ingest(moved(13))); // A duplicate cannot complete verification.
    REQUIRE(manager.ingest(moved(14)));
    REQUIRE(manager.recovery().moving && !manager.valid());
    const double speed=scenario==Still ? 0. : .6;
    const auto expected=fixture::truth()*Eigen::Vector3d(.1*(14-departure)*speed,0,0);
    REQUIRE((manager.recovery().match.T_map_lidar.translation()-expected).norm()<.1);
    REQUIRE(std::abs(manager.recovery().velocity_lidar.norm()-speed)<.2);
  }
}
void freshMovingQueryAfterCancellation() {
  const auto cloud=fixture::cloud("query");
  auto cfg=fixture::config();
  cfg.motion_query=true;
  Worker worker;
  RelocalizationManager manager(cfg,fixture::map(),Eigen::Matrix3d::Identity(),
    [&](const auto& s,const auto& g,const auto& c){return worker.run(s,g,c);});
  struct Release {Worker& w;~Release(){w.finish();}} release{worker};
  fixture::launch(manager,cloud);
  worker.entered.get_future().wait();
  manager.request("retry while worker is still stopping");
  const auto start=manager.processedStamp();
  for(int i=1;i<=14;++i) REQUIRE(!manager.ingest(fixture::packet(start+.1*i,cloud)));
  worker.finish();
  fixture::await([&]{manager.poll();return !manager.workerBusy();});
  REQUIRE(worker.cancelled);
  REQUIRE(!manager.ingest(fixture::packet(start+1.5,cloud)));
  REQUIRE(manager.state()==State::COLLECTING && manager.attempts()==0);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"FreshTransverseWall",FreshTransverseWall},
    {"TwoFreshScansAfterDecision",TwoFreshScansAfterDecision},
    {"CancelStaleVerifier",CancelStaleVerifier},
    {"OneClusterStillPending",OneClusterStillPending},
    {"MovingGravityWindow",MovingGravityWindow},
    {"SearchMotionContinuity",SearchMotionContinuity},
    {"MovingQueryContinuity",MovingQueryContinuity},
    {"IndependentVerificationAfterSelection",IndependentVerificationAfterSelection},
    {"StaticImuGap",stationaryGap},
    {"StationaryLaunchThenMotion",stationaryLaunchThenMotion},
    {"FreshMovingQueryAfterCancellation",freshMovingQueryAfterCancellation},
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
