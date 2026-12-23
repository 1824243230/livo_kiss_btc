#include "localization.h"
#include "test_support.h"
#include <limits>

using namespace sa_localization;
namespace {
Quality healthy(double stamp) {
  Quality q;
  q.stamp=stamp; q.points=100; q.matches=80; q.raw_rms=.05;
  q.gated_rms=.05; q.position_variance=.01; q.rotation_variance=.01;
  return q;
}
const std::vector<std::function<void(Quality&)>> faults={
  [](Quality& q){q.solved=false;},
  [](Quality& q){q.position_variance=100.;},
  [](Quality& q){q.rotation_variance=1.;},
  [](Quality& q){q.raw_rms=std::numeric_limits<double>::infinity();},
  [](Quality& q){q.raw_rms=std::numeric_limits<double>::quiet_NaN();},
  [](Quality& q){q.raw_rms=10.;}
};
void eachCritical() {
  for (const auto& fault:faults) {
    TrackingQualityMonitor monitor{Config{}};
    REQUIRE(monitor.update(healthy(1.),State::TRACKING)==State::TRACKING);
    auto q=healthy(2.); fault(q);
    auto state=monitor.update(q,State::TRACKING); REQUIRE(state==State::DEGRADED);
    q.stamp=2.499; state=monitor.update(q,state); REQUIRE(state==State::DEGRADED);
    q.stamp=2.5; REQUIRE(monitor.update(q,state)==State::LOST);
  }
}
void duplicateCritical() {
  for (const auto& fault:faults) {
    TrackingQualityMonitor monitor{Config{}};
    auto q=healthy(2.);
    REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
    fault(q); auto state=monitor.update(q,State::TRACKING);
    REQUIRE(state==State::DEGRADED);
    for(int i=0;i<20;++i) REQUIRE(monitor.update(q,state)==State::DEGRADED);
    REQUIRE(monitor.update(healthy(2.),state)==State::DEGRADED);
    q.stamp=2.5; REQUIRE(monitor.update(q,state)==State::LOST);
  }
}
void lowVisual() {
  TrackingQualityMonitor monitor{Config{}};
  for(int i=0;i<=100;++i) {
    auto q=healthy(1.+i*.1);q.visual_available=true;q.visual_q=0.;
    REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
  }
}
void invalidState() {
  for (int type=0;type<5;++type) {
    TrackingQualityMonitor monitor{Config{}};
    REQUIRE(monitor.update(healthy(2.),State::TRACKING)==State::TRACKING);
    auto q=healthy(3.);
    if(type==0)q.finite=false;
    if(type==1)q.position_variance=std::numeric_limits<double>::infinity();
    if(type==2)q.rotation_variance=std::numeric_limits<double>::quiet_NaN();
    if(type==3)q.stamp=std::numeric_limits<double>::quiet_NaN();
    if(type==4)q.stamp=1.;
    REQUIRE(monitor.update(q,State::TRACKING)==State::LOST);
  }
}
void recovery() {
  Config cfg; cfg.recovering_frames=10;cfg.recovering_seconds=1.;
  TrackingQualityMonitor monitor{cfg}; auto state=State::RECOVERING;
  for(int i=0;i<10;++i) {
    state=monitor.update(healthy(1.+i*.1),state); REQUIRE(state==State::RECOVERING);
  }
  for(int i=0;i<30;++i) REQUIRE(monitor.update(healthy(1.9),state)==State::RECOVERING);
  REQUIRE(monitor.update(healthy(2.),state)==State::TRACKING);
  monitor.reset(); state=State::RECOVERING;
  REQUIRE(monitor.update(healthy(1.),state)==state);
  REQUIRE(monitor.update(healthy(3.),state)==state); // duration alone is insufficient
}
void transient() {
  TrackingQualityMonitor monitor{Config{}};
  auto q=healthy(1.);q.solved=false;
  auto state=monitor.update(q,State::TRACKING);REQUIRE(state==State::DEGRADED);
  state=monitor.update(healthy(1.1),state);REQUIRE(state==State::DEGRADED);
  REQUIRE(monitor.update(healthy(1.599),state)==State::DEGRADED);
  REQUIRE(monitor.update(healthy(1.6),state)==State::TRACKING);
  q.stamp=1.7;state=monitor.update(q,State::TRACKING);REQUIRE(state==State::DEGRADED);
  q.stamp=2.199;REQUIRE(monitor.update(q,state)==State::DEGRADED);
  q.stamp=2.2;REQUIRE(monitor.update(q,state)==State::LOST);
}
void recoveryBad() {
  for(const auto& fault:faults) {
    TrackingQualityMonitor monitor{Config{}};
    auto q=healthy(1.);fault(q);
    REQUIRE(monitor.update(q,State::RECOVERING)==State::LOST);
  }
}
void crossedResidualThresholds() {
  Config cfg; cfg.bad_rms=.1; cfg.rmse_max=.2;
  TrackingQualityMonitor monitor{cfg};
  auto q=healthy(1.);q.raw_rms=.15;
  auto state=monitor.update(q,State::TRACKING);REQUIRE(state==State::DEGRADED);
  q.stamp=1.4;state=monitor.update(q,state);REQUIRE(state==State::DEGRADED);
  state=monitor.update(healthy(1.51),state);REQUIRE(state==State::DEGRADED);
  REQUIRE(monitor.update(healthy(2.009),state)==State::DEGRADED);
  REQUIRE(monitor.update(healthy(2.01),state)==State::TRACKING);
  monitor.reset();
  REQUIRE(monitor.update(q,State::RECOVERING)==State::LOST);
}
void observationTimers() {
  TrackingQualityMonitor monitor{Config{}};auto q=healthy(1.);q.matches=20;
  auto state=monitor.update(q,State::TRACKING);REQUIRE(state==State::DEGRADED);
  q.stamp=2.999;REQUIRE(monitor.update(q,state)==State::DEGRADED);
  q.stamp=3.;REQUIRE(monitor.update(q,state)==State::LOST);
  monitor.reset();q=healthy(1.);q.matches=0;q.solved=false;
  state=monitor.update(q,State::TRACKING);REQUIRE(state==State::DEGRADED);
  q.stamp=1.299;REQUIRE(monitor.update(q,state)==State::DEGRADED);
  q.stamp=1.3;REQUIRE(monitor.update(q,state)==State::LOST);
}
void SectorAndRecoveryBoundary() {
  Config cfg;
  cfg.full_scan_quality_en=true;
  auto cycle=[](uint64_t ns,int matches=200) {
    auto q=healthy(double(ns)*1.e-9+.09);
    q.scans.push_back({ns,800,matches,.04});
    return q;
  };
  for(uint64_t dt:{488900000ULL,499999500ULL,499999999ULL,500000000ULL}) {
    TrackingQualityMonitor monitor(cfg);
    const uint64_t start=1517157300000000000ULL;
    auto state=monitor.update(cycle(start-200000000),State::TRACKING);
    auto sector=healthy(double(start)*1e-9-.08);
    sector.points=696;sector.matches=49;
    REQUIRE(monitor.update(sector,state)==State::TRACKING);
    state=monitor.update(cycle(start-100000000,49),state);
    REQUIRE(state==State::DEGRADED);
    for(uint64_t j=0;j<5;++j) {
      auto sample=cycle(start+j*100000000);
      state=monitor.update(sample,state);
      REQUIRE(state==State::DEGRADED);
      sample.stamp+=.03;
      REQUIRE(monitor.update(sample,state)==state);
    }
    state=monitor.update(cycle(start+dt),state);
    REQUIRE(state==(dt==500000000?State::TRACKING:State::DEGRADED));
  }
  for(int count:{9,10}) {
    TrackingQualityMonitor monitor(cfg);
    auto state=State::RECOVERING;
    for(int i=0;i<count;++i) {
      state=monitor.update(cycle(9000000000ULL+i*1000000000ULL/(count-1)),state);
      REQUIRE(state==(i==9?State::TRACKING:State::RECOVERING));
    }
  }
  TrackingQualityMonitor monitor(cfg);
  auto q=cycle(10000000000);
  REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
  q.degenerate=true;
  REQUIRE(monitor.update(q,State::TRACKING)!=State::TRACKING);
}
void FullScanSupportAndExpiry() {
  Config cfg; cfg.full_scan_quality_en=true;
  // One raw scan has exactly 694 points in this fixture. A low-support
  // sector must not trigger a second independent tracking decision.
  auto run=[&](int split) {
    CompleteScans scans;
    std::vector<ScanSupport> cycles;
    for(int i=0;i<694;++i) {
      auto ready=scans.observe(1000000000ULL,694,i,{double(i),0,0});
      if(i==split) {
        REQUIRE(!ready);
        REQUIRE(!scans.observe(1000000000ULL,694,i,{double(i),0,0}));
      }
      if(ready) {
        int n=0;
        for(auto& p:*ready) n+=p.x()<180;
        cycles.push_back({1000000000ULL,int(ready->size()),n,.04});
      }
    }
    REQUIRE(cycles.size()==1);
    REQUIRE(!scans.observe(1000000000ULL,694,0,{1.,2.,3.}));
    TrackingQualityMonitor monitor(cfg);
    auto q=healthy(1.1); q.scans=cycles;
    REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
    q.stamp=1.14;q.scans.clear();q.matches=45;q.points=694;
    REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
    q.stamp=1.4;q.scans=cycles;
    REQUIRE(monitor.update(q,State::TRACKING)==State::DEGRADED);
    q.stamp=1.8;
    REQUIRE(monitor.update(q,State::DEGRADED)==State::LOST);
    REQUIRE(!scans.observe(2000000000ULL,2,0,{0,0,0}));
    REQUIRE(!scans.observe(2100000000ULL,2,1,{0,0,0}));
    REQUIRE(!scans.observe(2000000000ULL,2,1,{0,0,0}));
    return cycles.front().matches;
  };
  REQUIRE(run(4)==run(673));
  {
    // Interleaved camera cuts provide no extra independent recovery frames.
    TrackingQualityMonitor monitor(cfg);
    State state=State::RECOVERING;
    for(int i=0;i<=10;++i) {
      auto q=healthy(3.09+.1*i);
      q.scans={{3000000000ULL+100000000ULL*i,100,80,.03}};
      state=monitor.update(q,state);
      if(i==10) { REQUIRE(state==State::TRACKING); break; }
      REQUIRE(state==State::RECOVERING);
      q.stamp+=.035;
      REQUIRE(monitor.update(q,state)==State::RECOVERING);
      q.stamp+=.03;
      q.scans.clear();
      REQUIRE(monitor.update(q,state)==State::RECOVERING);
    }
  }
  for (double innovation : {.3,std::numeric_limits<double>::quiet_NaN()}) {
    TrackingQualityMonitor monitor(cfg);
    auto q=healthy(2.1);
    q.scans={{2000000000ULL,100,80,.03}};
    REQUIRE(monitor.update(q,State::TRACKING)==State::TRACKING);
    q.scans.clear(); q.stamp=2.14; q.correction_translation=innovation;
    REQUIRE(monitor.update(q,State::TRACKING)!=State::TRACKING);
  }
}
void disjointScanSectors() {
  Config cfg;
  cfg.tracking_support_seconds=.1;
  auto sector=[](double begin,double end,int matches,int points) {
    Quality q=healthy(end);
    q.lidar_interval_start=begin;
    q.matches=matches;
    q.points=points;
    return q;
  };
  const auto rich=sector(1.,1.025,80,100);
  const auto sparse=sector(1.025,1.05,18,53);
  TrackingQualityMonitor monitor(cfg);
  REQUIRE(monitor.update(rich,State::TRACKING)==State::TRACKING);
  REQUIRE(monitor.update(sparse,State::TRACKING)==State::TRACKING);
  // The same 18 observations cannot be counted repeatedly to recover tracking.
  monitor.reset();
  REQUIRE(monitor.update(sparse,State::TRACKING)==State::DEGRADED);
  for(int i=0;i<5;++i) REQUIRE(monitor.update(sparse,State::DEGRADED)==State::DEGRADED);
  // A gap, overlapping interval or expired preceding sector gives no support.
  for(const auto& next:{sector(1.04,1.06,18,53),sector(1.02,1.05,18,53),sector(1.025,1.13,18,53)}) {
    monitor.reset();
    REQUIRE(monitor.update(rich,State::TRACKING)==State::TRACKING);
    REQUIRE(monitor.update(next,State::TRACKING)==State::DEGRADED);
  }
  // Current negative evidence revokes validity even within a healthy revolution.
  auto empty=sparse;empty.matches=0;
  auto one=sparse;one.matches=one.points=1;
  auto poor=sparse;poor.matches=4;
  auto failed=sparse;failed.solved=false;
  auto residual=sparse;residual.raw_rms=1.;
  auto uncertain=sparse;uncertain.position_variance=10.;
  for(const auto& next:{empty,one,poor,failed,residual,uncertain}) {
    monitor.reset();
    REQUIRE(monitor.update(rich,State::TRACKING)==State::TRACKING);
    REQUIRE(monitor.update(next,State::TRACKING)==State::DEGRADED);
    REQUIRE(monitor.update(sector(1.05,1.075,18,53),State::DEGRADED)==State::DEGRADED);
  }
  // Full scans use their independent measurement counts, including during recovery.
  monitor.reset();
  REQUIRE(monitor.update(rich,State::TRACKING)==State::TRACKING);
  auto full=sparse; full.lidar_interval_start=-1.;
  REQUIRE(monitor.update(full,State::TRACKING)==State::DEGRADED);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"EachCriticalSignalAlone",eachCritical},
    {"DuplicateStampCriticalRevokesValidity",duplicateCritical},
    {"LowVisualHealthyLio",lowVisual},
    {"InvalidStateOrRollback",invalidState},
    {"QualityRecoveryNeedsFramesAndDuration",recovery},
    {"TransientFailureRecovery",transient},
    {"RecoveryBadFrame",recoveryBad},
    {"CrossedResidualThresholds",crossedResidualThresholds},
    {"ObservationTimers",observationTimers},
    {"SectorAndRecoveryBoundary",SectorAndRecoveryBoundary},
    {"FullScanSupportAndExpiry",FullScanSupportAndExpiry},
    {"DisjointScanSectors",disjointScanSectors}
  });
}
