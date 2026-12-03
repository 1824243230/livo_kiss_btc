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
    {"ObservationTimers",observationTimers}
  });
}
