// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "offline_mapping.h"
#include "offline_observability.h"
#include <Eigen/Cholesky>
#include "offline_clock.h"
#include "test_support.h"

namespace offline_test {
using namespace sa_offline;
inline void UniqueObservationSupport() {
  Support used;
  const Source p{Source::Laser, 10, 2}, v{Source::Image, 12, 7}, m{Source::Inertial, 10, 17};
  REQUIRE(used.insert({p}));
  REQUIRE(!used.insert({p}));
  REQUIRE(!used.insert({p,v}));  // failed compressed edge cannot consume the image
  REQUIRE(used.insert({v}));
  REQUIRE(used.insert({m}));
  REQUIRE(!used.insert({m}));
  REQUIRE(used.size()==3 && used.rejected()==3);
  REQUIRE(used.conflicts().front()==p);
  const Source other{Source::Laser,11,1};
  const std::vector<Source> stale{p},fresh{other};
  REQUIRE(used.independent({{2,&stale},{3,&fresh}},2).empty());
  REQUIRE(used.insert({other}));

  std::vector<Imu> imu;
  for(int i=0;i<5;i++) imu.push_back({i*10000000LL, Vec3(0,0,.2),Vec3(0,0,1)});
  auto expected=preintegrate(imu,5000000,35000000,Vec3::Zero(),Vec3::Zero());
  imu.insert(imu.begin()+2,imu[1]);
  deduplicate(imu);
  auto got=preintegrate(imu,5000000,35000000,Vec3::Zero(),Vec3::Zero());
  REQUIRE(imu.size()==5 && got.dv.isApprox(expected.dv));
  REQUIRE(got.dv.isApprox(Vec3(0,0,.03)) && got.dp.isApprox(Vec3(0,0,.00045)));
  REQUIRE(std::abs(got.dq.angularDistance(Quat::Identity())-.006)<1.e-12);
}

template<class F> inline void expectBad(F operation) {
  bool rejected=false;
  try { operation(); } catch (const std::exception&) {rejected=true;}
  REQUIRE(rejected);
}
inline void RejectBrokenIntervals() {
  std::vector<State> frames(2);
  frames[0].header=1000; frames[0].stamp=1020;
  frames[1].header=1200; frames[1].stamp=1220;
  REQUIRE(!consumeImage(frames,0,900));
  REQUIRE(consumeImage(frames,0,1000));
  expectBad([&]{consumeImage(frames,1,1100);});  // uncommitted internal event
  REQUIRE(consumeImage(frames,1,1200));
  REQUIRE(!consumeImage(frames,2,1300));
  REQUIRE(imageKeyframe(frames,1200,1220)==1220);
  expectBad([&]{imageKeyframe(frames,1000,1220);});
  expectBad([&]{imageKeyframe(frames,1200,1200);});
  REQUIRE(pointOwner(frames,1019)==frames.begin());
  REQUIRE(pointOwner(frames,1020)==frames.begin()+1);
  REQUIRE(pointOwner(frames,1220)==frames.end());
  std::vector<Imu> imu{{0,Vec3::Zero(),Vec3::Ones()}, {10000000,Vec3::Zero(),Vec3::Ones()},
                       {120000000,Vec3::Zero(),Vec3::Ones()}};
  auto interval=[&](int64_t a,int64_t b) {
    return preintegrate(imu,a,b,Vec3::Zero(),Vec3::Zero());
  };
  REQUIRE(std::abs(interval(0,10000000).dt-.01)<1e-12);
  expectBad([&]{interval(0,120000000);});
  expectBad([&]{interval(-1,10000000);});
  expectBad([&]{interval(120000000,120000010);});
  const Bounds bounds{1000,2000,3000};
  REQUIRE(!bounds.usable(999));
  REQUIRE(bounds.usable(2000));
  REQUIRE(!bounds.usable(2001));
  expectBad([&]{bounds.usable(3000);});
  imu.push_back({120000000,Vec3::UnitX(),Vec3::Ones()});
  expectBad([&]{deduplicate(imu);});
}
} // namespace offline_test

namespace offline_test {
struct Motion {
  std::vector<Imu> imu;
  Rig rig;
  Bundle b;
  Vec3 bg{.002,-.001,.01}, ba{0,0,.02};
  Motion(bool weak) {
    for(int i=0;i<=280;i++)
      imu.push_back({i*10000000LL,bg+Vec3(0,0,.16),ba-rig.gravity});
    rig.fx=rig.fy=240; rig.cx=320; rig.cy=240;
    for(int i=0;i<8;++i) {
      double t=.4*i;
      State s;
      s.stamp=i*400000000LL;
      s.v=Vec3(1.5,.2,.15);
      s.p=t*s.v; s.q=Quat(Eigen::AngleAxisd(.16*t,Vec3::UnitZ()));
      b.states.push_back(s);
      for(int j=0;j<12;++j) {
        Vec3 normal=Vec3::Unit(weak ? 1+j%2 : j%3);
        Vec3 center(4+j%3,j%4-2,1+j/4);
        if(i==0) b.planes.push_back({center,normal,{}});
        b.planes[j].measurements.push_back({size_t(i),s.q.conjugate()*(center-s.p),
          s.q.conjugate()*normal,{{Source::Laser,s.stamp,j}}});
        if(weak) continue;
        Vec3 world(1+j%4,j/4-1,5+j%2), c=s.q.conjugate()*(world-s.p);
        if(i==0) b.tracks.push_back({world,{}});
        b.tracks[j].measurements.push_back({size_t(i),rig.fx*c.x()/c.z()+rig.cx,
            rig.fy*c.y()/c.z()+rig.cy,{Source::Image,s.stamp,j}});
      }
      auto& z=b.states.back();
      z.q=z.q*Quat(Eigen::AngleAxisd(.04*t,Vec3::UnitZ()));
      z.p.y()+=.02*t*t;
    }
  }
};
inline void NoLoopJointRecovery() {
  Motion m(false);
  const auto truth=Quat(Eigen::AngleAxisd(.16*2.8,Vec3::UnitZ()));
  auto copy=m.b;
  auto stats=solve(m.b,m.imu,m.rig);
  REQUIRE(stats.converged && stats.loops==0 && m.b.states.size()==8);
  REQUIRE(stats.plane==96 && stats.vision==96 && stats.inertial==7);
  REQUIRE(stats.cost[0]<stats.initial[0] && stats.cost[1]<stats.initial[1] && stats.cost[2]<stats.initial[2]);
  REQUIRE(m.b.states.back().q.angularDistance(truth)<.01);
  REQUIRE((m.b.states.back().bg-m.bg).norm()<.004 && (m.b.states.back().ba-m.ba).norm()<.01);
  REQUIRE((m.b.states.back().p-Vec3(4.2,.56,.42)).norm()<.03);
  copy.planes.push_back(copy.planes.front());
  copy.tracks.push_back(copy.tracks.front());
  auto repeated=solve(copy,m.imu,m.rig);
  REQUIRE(repeated.plane==stats.plane && repeated.vision==stats.vision && repeated.duplicates.size()==16);
  REQUIRE((copy.states.back().p-m.b.states.back().p).norm()<1.e-6);
  Motion init(false);
  for(auto& a:init.b.states) a.stamp+=1000000000;
  for(auto& u:init.imu) {
    u.stamp+=1000000000;
    u.gyro+=Vec3(0,0,.001)-init.bg;
  }
  for(int i=99;i>=50;i--) init.imu.insert(init.imu.begin(),{i*10000000LL,Vec3(0,0,.001),-init.rig.gravity});
  REQUIRE(solve(init.b,init.imu,init.rig).stationary==47);
  init.imu[10].gyro.x()+=1;
  REQUIRE(solve(init.b,init.imu,init.rig).stationary==0);
}
inline void PreserveTurnsAndNullspace() {
  Motion m(true);
  auto initial=m.b;
  auto stats=solve(m.b,m.imu,m.rig);
  REQUIRE(stats.weak.size()==m.b.states.size());
  REQUIRE(std::abs(stats.weak.front().axis.x())>.95);
  REQUIRE(std::abs(m.b.states.back().p.z()-.42)<.04);
  REQUIRE(m.b.states.back().q.angularDistance(Quat(Eigen::AngleAxisd(.448,Vec3::UnitZ())))<.01);
  REQUIRE(!compatible(m.b.planes[0],m.b.planes[1].origin,m.b.planes[1].normal));
  expectBad([&]{solve(initial,m.imu,m.rig,0);});
  initial.planes.clear();
  expectBad([&]{solve(initial,m.imu,m.rig);});
  m.b.states.back().v[0]=NAN;
  expectBad([&]{solve(m.b,m.imu,m.rig);});
}
} // namespace offline_test

namespace offline_test {
// The static raw sensor reads 10.1 m/s². During the motion the true
// specific force is 11.81 m/s² along the rotation axis.
inline Recording replaySequence() {
  Recording r;
  State s;
  s.stamp=1110000000;
  s.bg=Vec3(.002,-.001,.003); s.ba=Vec3(.02,.01,.05);
  r.frames.push_back(s);
  s.stamp+=1000000000;
  r.frames.push_back(s);
  r.origin.first=10000000; r.origin.last=1010000000;
  for(int i=1;i<=211;i++) {
    const Vec3 raw=(Vec3(0,0,11.81)+s.ba)*(10.1/9.81);
    r.imu.push_back({i*10000000LL,i<=101?s.bg:Vec3(s.bg+Vec3(0,0,.6)),
                     i<=101?Vec3(0,0,10.1):raw});
  }
  return r;
}
inline void ReplayImuConvention() {
  auto r=replaySequence();
  const auto& s=r.frames.front();
  calibrateImu(r);
  REQUIRE(r.origin.count==101 && std::abs(r.origin.scale-9.81/10.1)<1.e-12);
  REQUIRE(r.origin.first==10000000 && r.origin.last==1010000000);
  const auto d=preintegrate(r.imu,s.stamp,r.frames.back().stamp,s.bg,s.ba,true);
  REQUIRE(d.covariance.rows()==15 && d.covariance.isApprox(d.covariance.transpose()));
  REQUIRE(d.covariance.llt().info()==Eigen::Success);
  REQUIRE(std::abs(d.covariance(3,6))>1.e-4 && d.covariance(2,9+2)<0);
  REQUIRE(std::abs(d.covariance(2,2)-(.00095*.00095+.00004*.00004/3))<1.e-10);
  REQUIRE(std::abs(d.covariance(14,14)-.003*.003)<1.e-13);
  REQUIRE(d.dq.angularDistance(Quat(Eigen::AngleAxisd(.6,Vec3::UnitZ())))<=1.e-5);
  REQUIRE((d.dp+.5*r.rig.gravity-Vec3::UnitZ()).norm()<=1.e-4);
}
inline void RejectInvalidImuOrigin() {
  auto r=replaySequence();
  r.imu.erase(r.imu.begin()+45);
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.origin.last--;
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.frames.front().bg.x()+=.001;
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.imu[15].gyro.z()=.15;
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.frames.front().stamp=r.origin.last+1;
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.imu.erase(r.imu.begin()+101,r.imu.begin()+110);
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); r.imu.erase(r.imu.begin()+120,r.imu.begin()+125);
  expectBad([&]{calibrateImu(r);});
  r=replaySequence(); calibrateImu(r);
  expectBad([&]{calibrateImu(r);});
}
} // namespace offline_test

namespace offline_test {
inline Recording motionRecording(Motion& m) {
  Recording r;
  r.rig=m.rig; r.imu=m.imu;
  r.origin.count=101; r.origin.gyro=m.bg; r.origin.last=1000000000;
  for(auto& u:r.imu) u.stamp+=1100000000;
  for(auto& s:m.b.states) {
    s.stamp+=1100000000;
    const double n=r.frames.size();
    s.bg=m.bg+Vec3(.0001*n,0,-.0002*n);
    s.ba=Vec3(.002*n,0,.003*n);
    r.frames.push_back(s);
  }
  return r;
}
inline void FrozenAssociations() {
  auto sample=replaySequence();
  calibrateImu(sample);
  const auto& frame=sample.frames.front();
  const auto shared=preintegrate(sample.imu,frame.stamp,sample.frames.back().stamp,frame.bg,frame.ba,true,true);
  REQUIRE(std::abs(shared.covariance(2,2)-.00095*.00095)<1.e-13);
  REQUIRE(shared.covariance.rows()==9 && shared.covariance.llt().info()==Eigen::Success);
  Motion m(false);
  auto r=motionRecording(m);
  std::string fixed,original,common;
  for(const auto& group:{"C2","C1f","C3v","C3n","C1","C4","C5"}) {
    auto b=m.b;
    r.profile.variant=group;
    const bool frozen=r.profile.variant!="C1" && r.profile.variant!="C4" && r.profile.variant!="C5";
    initializeBiases(b.states,r);
    for(size_t i=0;i<b.states.size();i++) {
      REQUIRE(b.states[i].bg==r.frames[frozen?0:i].bg);
      REQUIRE(b.states[i].ba==r.frames[frozen?0:i].ba);
    }
    const auto report=solve(b,r,120);
    auto& digest=frozen?fixed:original;
    if(digest.empty()) digest=report.initial_bias_sha256;
    REQUIRE(digest.size()==64 && report.initial_bias_sha256==digest);
    if(common.empty()) common=report.association_sha256;
    REQUIRE(common.size()==64 && report.association_sha256==common);
    REQUIRE(report.plane==96 && report.vision==(r.profile.variant=="C3v"?0:96));
    REQUIRE(report.normal==(r.profile.variant=="C3n"?0:96));
    REQUIRE((report.initial[2]==0)==(r.profile.variant=="C3v"));
    REQUIRE(report.initial[1]>0 && report.cost[1]<report.initial[1]);
    if(r.profile.variant=="C2") for(const auto& s:b.states) {
      REQUIRE(s.bg==b.states.front().bg && s.ba==b.states.front().ba);
    }
  }
  REQUIRE(original!=fixed);
  m.b.planes.front().measurements.front().support.front().index+=1000;
  r.profile.variant="C1f";
  REQUIRE(solve(m.b,r,120).association_sha256!=common);
}
} // namespace offline_test

namespace offline_test {
inline void CoupledNullMode() {
  // Same two-frame data in radians/metres and degrees/millimetres.
  // Spatial and angular columns both participate in the weak support.
  auto normalized=[](double angle,double length) {
    LinearMeasurement m;
    m.J=Eigen::MatrixXd::Zero(2,30);
    m.J(0,2)=-100./angle; m.J(0,17)=100./angle; m.J(0,11)=100./angle;
    m.J(1,3)=-10./length; m.J(1,18)=10./length;
    for(int j=0;j<10;j++) {
      const auto k=j%5;
      m.J.middleCols<3>(3*j)*=normalizedStep(k,k==0 || k==3?angle:length);
    }
    return jointSupport(std::vector<State>(2),{m}).front();
  };
  const auto si=normalized(1.,1.),alternate=normalized(180./M_PI,1000.);
  REQUIRE(si.measured.isApprox(alternate.measured,1.e-10));
  REQUIRE((si.modes*si.modes.transpose()).isApprox(alternate.modes*alternate.modes.transpose(),1.e-8));
  Eigen::VectorXd first_spectrum;
  for(double heading:{0.,.7}) {
    Motion fixture(false);
    auto r=motionRecording(fixture);
    auto& b=fixture.b;
    r.profile.variant="C4";
    const Quat root(Eigen::AngleAxisd(heading,Vec3::UnitZ()));
    const Vec3 offset(5*heading,-3*heading,0);
    // Vertical landmarks at different depths support both transverse
    // translations. Rotation about their common axis remains invisible.
    for(auto& u:r.imu) {u.gyro=Vec3(0,0,.01); u.acc=-r.rig.gravity;}
    r.origin.gyro=Vec3(0,0,.01);
    for(auto& s:b.states) {
      s.q=root; s.p=offset; s.v.setZero(); s.ba.setZero();
      s.bg=Vec3(0,0,.02);
    }
    r.frames=b.states;
    for(size_t j=0;j<b.planes.size();j++) {
      auto& plane=b.planes[j];
      plane.normal=Vec3::UnitZ();
      plane.origin=offset+Vec3(0,0,1.+j);
      for(auto& m:plane.measurements) {m.normal=Vec3::UnitZ(); m.center=plane.origin-offset;}
      auto& track=b.tracks[j];
      track.world=offset+Vec3(0,0,3.+j);
      for(auto& v:track.measurements) {v.u=r.rig.cx; v.v=r.rig.cy;}
    }
    const auto report=solve(b,r,120);
    REQUIRE(report.windows.size()==1);
    const auto& w=report.windows.front();
    REQUIRE(w.first==0 && w.last==7 && w.nullity>0 && w.measured.size()==116);
    REQUIRE(w.with_prior.sum()>w.measured.sum() && w.trace.minCoeff()>0);
    REQUIRE(w.accepted.head(w.nullity).norm()<1.e-7);
    REQUIRE(w.accepted.tail(w.accepted.size()-w.nullity).norm()<=.5000001);
    if(!first_spectrum.size()) first_spectrum=w.measured;
    else REQUIRE(first_spectrum.isApprox(w.measured,1.e-8));
    // Project along the analytic gauge-free null vector
    // delta(theta_z) = -(t - mean(t)) * delta(bg_z).
    double projection=0;
    for(size_t i=0;i<b.states.size();i++) {
      const auto& s=b.states[i];
      const double yaw=2*std::atan2((s.q*root.conjugate()).z(),(s.q*root.conjugate()).w());
      projection+=-(.4*i-1.4)*.001/.02*yaw/.02+(s.bg.z()-.02)/.001;
    }
    REQUIRE(std::abs(projection)<1.e-6);
    // Start a second round from a nonzero correction. Clipping only
    // the incremental step would allow the two rounds to exceed the cap.
    auto repeated=report.windows;
    repeated.push_back(w);
    const Eigen::VectorXd scaled=w.modes*Eigen::VectorXd::Constant(w.modes.cols(),4.);
    const Eigen::VectorXd clipped=constrain(scaled,repeated);
    REQUIRE(clipped.norm()<=.5000001);
    REQUIRE((clipped-constrain(clipped+scaled,repeated)).norm()<1.e-7);
  }
}
inline void ReleaseSupportedMotion() {
  // An independent static accelerometer mean contributes exactly two
  // tangent rows to the initial prior. The norm was used for scale already.
  auto trial=[](bool calibrated,bool rotating,bool tilt) {
    Motion motion(false);
    auto rec=motionRecording(motion);
    rec.profile.variant="C5";
    if(calibrated) {
      rec.origin.first=10000000; rec.origin.last=1010000000;
      rec.origin.period=10000000; rec.origin.acc=-rec.rig.gravity;
      for(int i=109;i>=1;--i)
        rec.imu.insert(rec.imu.begin(),{i*10000000LL,motion.bg,-rec.rig.gravity});
      if(rotating)rec.imu[104].gyro.x()+=.2;
    }
    auto& root=motion.b.states.front();
    if(tilt)root.q=Quat(Eigen::AngleAxisd(.01,Vec3::UnitY()));
    else root.ba.z()=.01;
    return solve(motion.b,rec,120);
  };
  const auto without=trial(false,false,true), with=trial(true,false,true);
  REQUIRE(with.stationary_tilt_sigma>0 && without.stationary_tilt_sigma==0.);
  REQUIRE(with.initial[0]>without.initial[0]);
  REQUIRE(with.windows[0].trace[3]>without.windows[0].trace[3]);
  REQUIRE(with.windows[0].measured.isApprox(without.windows[0].measured,1.e-9));
  REQUIRE(trial(true,true,true).initial[0]==without.initial[0]);
  REQUIRE(trial(true,false,false).initial[0]==trial(false,false,false).initial[0]);
  Motion m(false);
  auto r=motionRecording(m);
  r.profile.variant="C5";
  const auto truth=Quat(Eigen::AngleAxisd(.16*2.8,Vec3::UnitZ()));
  const auto initial=m.b.states.back();
  const auto report=solve(m.b,r,120);
  const auto& last=m.b.states.back();
  REQUIRE(report.windows.size()==1 && report.windows.front().nullity==0);
  REQUIRE(last.q.angularDistance(truth)<initial.q.angularDistance(truth));
  REQUIRE((last.bg-m.bg).norm()<(initial.bg-m.bg).norm());
  REQUIRE(std::abs(last.p.z()-.42)<.04 && last.q.angularDistance(truth)<.04);
}
} // namespace offline_test

namespace offline_test {
inline void GeometrySafeBacktracking() {
  // A modest angular-rate error makes the inertial improvement large
  // enough to hide worsening planes and image reprojections in the sum.
  auto sample=[](double drift) {
    Motion fixture(false);
    auto r=motionRecording(fixture);
    auto& b=fixture.b;
    r.profile.variant="C5";
    for(size_t i=0;i<b.states.size();i++) {
      auto& s=b.states[i];
      const double t=.4*i;
      s.p=t*s.v+Vec3(0,.2*drift*t*t,0);
      s.q=Quat(Eigen::AngleAxisd((.16+drift)*t,Vec3::UnitZ()));
      r.frames[i]=s;
    }
    for(auto& u:r.imu) {u.gyro.z()+=.02; u.acc.y()+=.02;}
    return solve(b,r,120);
  };
  const auto report=sample(.01);
  REQUIRE(report.initial[0]>report.initial[1]+report.initial[2]);
  REQUIRE(report.cost[0]<report.initial[0]);
  REQUIRE(report.cost[1]<report.initial[1] && report.cost[2]<report.initial[2]);
  REQUIRE(report.converged && report.step>0 && report.step<1.);
  REQUIRE(report.geometry_rejected>0);
  // A better initial trajectory in the same conflict leaves no common
  // descent. Never mark a zero step as a successful map adjustment.
  bool rejected=false;
  try {sample(.003);}
  catch(const std::runtime_error& error) {
    rejected=std::string(error.what()).find("no supported descent")!=std::string::npos;
  }
  REQUIRE(rejected);
}

inline void CrossWindowSupport() {
  Motion fixture(false);
  auto r=motionRecording(fixture);
  auto& b=fixture.b;
  r.profile.variant="C5";
  for(size_t i=0;i<b.states.size();i++) {
    auto& s=b.states[i];
    s.stamp=1100000000LL+900000000LL*i;
    s.v=Vec3(1.5,.2,.15)*(.4/.9); s.p=s.v*(i*.9);
    s.q=Quat(Eigen::AngleAxisd(.16*i*.4,Vec3::UnitZ()));
    s.bg=fixture.bg; s.ba=fixture.ba;
  }
  r.frames=b.states;
  r.imu.clear();
  for(int i=0;i<=630;i++)
    r.imu.push_back({1100000000LL+i*10000000LL,fixture.bg+Vec3(0,0,.16*.4/.9),fixture.ba-r.rig.gravity});
  for(size_t i=0;i<b.planes.size();i++) {
    auto& measures=b.planes[i].measurements;
    if(i%2) measures.erase(measures.begin(),measures.begin()+4);
    else measures.resize(4);
  }
  auto patch=[&](size_t first,Vec3 center,int id) {
    Plane p{center,Vec3::UnitZ(),{}};
    for(size_t i=first;i<first+2;i++) {
      auto& s=b.states[i];
      PlaneObservation m{i,s.q.conjugate()*(center-s.p),s.q.conjugate()*p.normal,{}};
      m.radius=.18;
      for(int j=0;j<16;j++) m.support.push_back({Source::Laser,s.stamp,id*100+j});
      p.measurements.push_back(m);
    }
    return p;
  };
  const Vec3 center(3.55,1.,6.);
  b.planes.push_back(patch(0,center,1));
  b.planes.push_back(patch(6,center,2));
  auto positive=b;
  const auto stats=solve(positive,r,120);
  REQUIRE(stats.cross_accepted==1 && stats.max_span_s>4.);
  REQUIRE(positive.planes.size()==b.planes.size()-1);
  REQUIRE(positive.planes.back().measurements.size()==4);
  auto repeated=b;
  repeated.planes.push_back(repeated.planes.back());
  const auto replay=solve(repeated,r,120);
  REQUIRE(replay.cross_accepted==1 && !replay.duplicates.empty());
  REQUIRE(replay.plane==stats.plane && (positive.states.back().p-repeated.states.back().p).norm()<1.e-7);
  for(int mode=0;mode<4;mode++) {
    auto bad=b;
    if(mode==0) bad.planes.back()=patch(6,center+Vec3(.72,0,0),2);
    if(mode==1) bad.planes.back()=patch(6,center+Vec3(0,0,.16),2);
    if(mode==2) bad.planes.push_back(patch(6,center+Vec3(.01,0,0),3));
    if(mode==3) bad.planes.back().measurements.front().normal=Vec3::UnitY();
    const auto count=bad.planes.size();
    auto local=solve(bad,r,120);
    REQUIRE(!local.cross_accepted && local.cross_rejected>0);
    REQUIRE(local.converged && local.loops==0 && bad.planes.size()==count);
  }
}

// Fold multiple samplings of the same finite patch into one angular
// observation per time. Repeated distance samples retain their own weight.
inline void IndependentNormals() {
  auto survey=[](size_t copies,double tilt,double offset,bool reversed,
                 double lateral=0.,double variance=0.,const std::string& variant="C5",double range=0.) {
    Recording r;
    r.origin.count=50;
    r.origin.last=990000000;
    r.profile.variant=variant;
    Bundle b;
    for(int i=0;i<=120;i++)
      r.imu.push_back({1000000000LL+i*10000000LL,Vec3::Zero(),-r.rig.gravity});
    for(int i=0;i<4;i++) {
      State s;
      s.stamp=1000000000LL+i*400000000LL;
      b.states.push_back(s);
    }
    r.frames=b.states;
    for(size_t k=0;k<copies;k++) {
      const Vec3 center=Vec3(4.+k*offset,k*lateral,0);
      const Vec3 normal=(reversed && (k%2)?-1.:1.)*Vec3::UnitX();
      Plane p{center,normal,{}};
      for(size_t i=0;i<b.states.size();i++) {
        const Vec3 observed=Quat(Eigen::AngleAxisd(i%2?tilt:-tilt,Vec3::UnitZ()))*normal;
        PlaneObservation m{i,center+range*normal,observed,{}};
        m.radius=.15; m.extent=.4; m.normal_variance=variance;
        for(int j=0;j<12;j++) m.support.push_back({Source::Laser,b.states[i].stamp,int64_t(12*k+j)});
        p.measurements.push_back(m);
      }
      b.planes.push_back(p);
    }
    return solve(b,r,120);
  };
  const auto one=survey(1,.01,0.,false);
  const auto same=survey(3,.01,0.,true,.2);
  const auto separate=survey(2,.01,.4,false);
  const auto distant=survey(2,.01,0.,true,1.2);
  const auto uncertain=survey(1,.01,0.,false,0.,.039*.039,"C4");
  const auto legacy=survey(3,.01,0.,true,.2,0.,"C1");
  REQUIRE(one.initial[1]>.1 && same.plane==3*one.plane);
  REQUIRE(same.normal_groups==4 && same.normal_correlated==12 && same.normal_max_group==3);
  REQUIRE(std::abs(same.normal_effective-4.)<1.e-8);
  REQUIRE(std::abs(same.initial[1]-one.initial[1])<1.e-8);
  REQUIRE(std::abs(separate.initial[1]-2*one.initial[1])<1.e-8);
  REQUIRE(std::abs(distant.initial[1]-2*one.initial[1])<1.e-8);
  REQUIRE(std::abs(uncertain.initial[1]-.5*one.initial[1])<1.e-8);
  REQUIRE(std::abs(legacy.initial[1]-3*one.initial[1])<1.e-8);
  expectBad([&]{survey(1,.01,0.,false,0.,-1.);});
  // A 4 sigma outlier costs 6.875 with Huber(2.5). Averaging must
  // happen outside that loss, also for the robust Schur projection.
  const double outlier=2.*std::asin(2.*.039);
  const auto farOne=survey(1,outlier,0.,false);
  const auto farFour=survey(4,outlier,0.,false);
  const auto withRange=survey(4,outlier,0.,false,0.,0.,"C5",.022);
  REQUIRE(farFour.plane==16 && farFour.normal==16);
  REQUIRE(std::abs(farOne.initial[1]-4.*6.875)<1.e-8);
  REQUIRE(std::abs(farFour.initial[1]-farOne.initial[1])<1.e-8);
  REQUIRE(std::abs(withRange.initial[1]-farFour.initial[1]-16.*.5)<1.e-8);
  const double rangeTrace=3.*std::pow(.20/.022,2);
  REQUIRE(std::abs(farFour.windows[0].trace[1]-farOne.windows[0].trace[1]-3.*rangeTrace)<1.e-6);
  // Static, head-on patches have exactly 1 range and 2 normal tangents.
  // Marginalizing each fixed landmark removes one common mode per axis.
  const auto exact=survey(3,0.,0.,true);
  const auto sq=[](double x){return x*x;};
  const double trace=3.*(3.*sq(.20/.022)+2.*sq(.02/.039));
  REQUIRE(exact.windows.size()==1 && std::abs(exact.windows[0].trace[1]-trace)<1.e-6);
}
} // namespace offline_test
namespace offline_test {
inline void TrustedNormals() {
  // Two independent angular biases per axis, each observed twice in
  // adjacent cells. The alternating signs balance the fit at every frame.
  auto survey=[](double tilt) {
    Recording r;
    r.origin.count=50; r.origin.last=990000000;
    r.profile.variant="C5";
    Bundle b;
    for(int i=0;i<=120;i++)
      r.imu.push_back({1000000000LL+i*10000000LL,Vec3::Zero(),-r.rig.gravity});
    for(int i=0;i<4;i++) {
      State s;
      s.stamp=1000000000LL+i*400000000LL;
      b.states.push_back(s);
    }
    r.frames=b.states;
    for(int j=0;j<12;j++) {
      const Vec3 normal=Vec3::Unit(j/4),center=4.*normal;
      Plane p{center,normal,{}};
      for(size_t i=0;i<b.states.size();i++) {
        const auto angle=(i+j/2)%2?tilt:-tilt;
        const Vec3 observed=Quat(Eigen::AngleAxisd(angle,normal.unitOrthogonal()))*normal;
        PlaneObservation m{i,center,observed,{}};
        m.radius=.15; m.extent=.4;
        for(int k=0;k<12;k++) m.support.push_back({Source::Laser,b.states[i].stamp,12*j+k});
        p.measurements.push_back(m);
      }
      b.planes.push_back(p);
    }
    return solve(b,r,120);
  };
  REQUIRE(survey(.01).trusted.size()==4);
  const auto biased=survey(.13);
  REQUIRE(biased.normal_max_group==2 && biased.normal_groups==24);
  REQUIRE(biased.trusted.empty());
}
} // namespace offline_test
