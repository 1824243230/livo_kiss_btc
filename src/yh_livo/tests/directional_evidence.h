// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "localization_fixture.h"
#include "map_evidence.h"
#include <opencv2/features2d.hpp>
#include <fstream>

namespace sa_localization {
struct EvidenceFixture {
  static std::mutex& refinement(const PriorMapManager& map) {return map.refinement_mutex_;}
  static const auto& evidence(const RelocalizationManager& manager) {return manager.comparison_.evidence;}
  static std::shared_ptr<PriorMapManager> map(std::shared_ptr<const MapEvidence> evidence,double offset=0.) {
    auto m=fixture::map();
    if(offset!=0.) {
      Cloud cloud=m->cloud();
      for(auto& p:cloud)p.x+=offset;
      m=std::make_shared<PriorMapManager>(fixture::config(),m->metadata(),cloud);
    }
    m->evidence_=std::move(evidence);
    return m;
  }
};
}

namespace directional_test {
using namespace sa_localization;
using Vec=Eigen::Vector3d;
using Pose=Eigen::Isometry3d;
inline Pose opposite(Pose p) {
  p.linear()=Eigen::AngleAxisd(kPi,Vec::UnitZ()).toRotationMatrix()*p.linear();
  return p;
}
inline Vec endpoint(int i) {
  const double range=23.+(i%4)*8.,angle=-.84+.16*i;
  return Vec(std::cos(angle)*range,std::sin(angle)*range,.5+i*.14);
}
inline std::shared_ptr<MapEvidence> scene(bool symmetric=false,bool covered=true) {
  auto map=std::make_shared<MapEvidence>();
  const auto pose=fixture::truth(),other=opposite(pose);
  for(int i=0;i<12;++i) {
    map->addRay(pose.translation(),pose*endpoint(i),1,i);
    if(!covered)continue;
    if(symmetric)map->addRay(other.translation(),other*endpoint(i),2,i);
    else {
      // Two distinct origins see the same early terminator.
      const Vec hit=other*(endpoint(i)*.73);
      map->addRay(other.translation(),hit,2,i);
      map->addRay(other.translation()+Vec(.13,0.,0.),hit,3,i);
    }
  }
  return map;
}
inline Packet packet(double stamp,const Cloud& source,double shift=0.) {
  Packet p=fixture::packet(stamp,source);
  p.scan_id=uint64_t(std::llround((p.stamp-.02)*1e9));
  p.imu.insert(p.imu.begin(),{{p.stamp-.1,Vec(0,0,9.81)}, {p.stamp-.06,Vec(0,0,9.81)}});
  for(auto& pt:p.cloud)pt.x-=shift;
  for(uint64_t i=0;i<12;++i) {
    p.independent.push_back({p.scan_id,i,stamp,Vec::Zero(),endpoint(int(i))-Vec(shift,0,0)});
    p.independent.push_back(p.independent.back());
  }
  for(int i=0;i<500;++i)
    p.independent.push_back({p.scan_id,100+uint64_t(i),stamp,Vec::Zero(),Vec(3.,i*.001,0.)});
  return p;
}
inline MatchResult match(const Cloud&,const Vec&,const std::atomic<bool>&) {
  MatchResult a,b,result;
  a.success=b.success=true;
  a.T_map_lidar=fixture::truth();b.T_map_lidar=opposite(fixture::truth());
  result.search_complete=true;
  result.candidates={b,a};
  return result;
}
inline double launch(RelocalizationManager& manager,const Cloud& query) {
  fixture::launch(manager,query);
  fixture::await([&] {manager.poll();return !manager.workerBusy();});
  REQUIRE(manager.state()==State::VERIFYING && manager.hypotheses()==2);
  return manager.processedStamp();
}
} // namespace directional_test
inline void SplitViewExclusions() {
  using namespace directional_test;
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=true;
  cfg.query_record_dir="counterfactual";
  const Pose truth=fixture::truth();
  Pose rival=truth;
  rival.translation().y()+=120.;
  auto point=[](int group,int i)->Vec {
    return Eigen::AngleAxisd(.08*group,Vec::UnitZ())*endpoint(i);
  };
  auto data=std::make_shared<MapEvidence>();
  for(int group:{0,1})for(int i=0;i<12;++i) {
    const auto xyz=point(group,i);
    const int id=group*12+i;
    data->addRay(truth.translation(),truth*xyz,1,id);
    // Only A sees the reverse obstruction. Only B sees the remote one.
    const Pose blocked=group?rival:opposite(truth);
    const Vec hit=blocked*(xyz*.73);
    data->addRay(blocked.translation(),hit,2,id);
    data->addRay(blocked.translation()+Vec(.13,0.,0.),hit,3,id);
  }
  auto map=EvidenceFixture::map(data);
  const std::atomic<bool> cancel{false};
  enum Mode { Split, NoB, UnknownPlace, Duplicate, NoCurrent, NoParallax, NewPlace, Veto };
  for(auto mode:{Split,NoB,UnknownPlace,Duplicate,NoCurrent,NoParallax,NewPlace,Veto}) {
    DirectionalComparison comparison;
    std::vector<MatchResult> places(2);
    places[0].T_map_lidar=rival;
    places[1].T_map_lidar=truth;
    if(mode==UnknownPlace)places[0].T_map_lidar.translation().x()+=120.;
    cfg.motion_query=mode==NoParallax;
    for(int i=0;i<4;++i) {
      Packet p;
      p.scan_id=(mode==Duplicate && i==3)?3:i+1;
      p.stamp=1.+.1*i;
      if(mode==NewPlace && i==3)places.emplace_back();
      if(mode==Veto && i==3)comparison.visual_conflict=true;
      if(!(mode==NoCurrent && i==3))for(int j=0;j<12;++j)
        p.independent.push_back({p.scan_id,uint64_t(j),p.stamp,Vec::Zero(),point(mode==NoB?0:i%2,j)});
      comparison.compare(cfg,*map,p,LocalMotion{},places,{},.5,1,cancel);
      REQUIRE(comparison.winner_without_far==-1);
      if(mode==Split && i==3) {
        REQUIRE(comparison.evidence[1].predicted.support()>=6);
        REQUIRE(comparison.evidence[0].predicted.conflict()>=6);
        REQUIRE(comparison.evidence[1].opposite.conflict()<6);
        REQUIRE(comparison.winner==1);
      } else REQUIRE(comparison.winner==-1);
    }
  }
  // Old wins cannot outvote a newer pair of independent contradictions.
  // The last two frames only disprove the virtual reverse, not the rival.
  cfg.motion_query=false;
  DirectionalComparison c;
  std::vector<MatchResult> candidates(2);
  candidates[0].T_map_lidar=rival;
  candidates[1].T_map_lidar=truth;
  for(int i=1;i<=6;++i) {
    DirectionalComparison::Observation hit{{12,0},{0,0},true,true};
    DirectionalComparison::Observation blocked{{0,6},{0,0},false,false};
    if(i<=4)std::swap(hit,blocked);
    c.history.push_back({uint64_t(i),.1*i,Pose::Identity(),true,{hit,blocked}});
  }
  for(int i:{7,8}) {
    Packet p;
    p.stamp=.1*i;
    p.scan_id=i;
    for(int j=0;j<12;++j)
      p.independent.push_back({p.scan_id,uint64_t(j),p.stamp,Vec::Zero(),point(0,j)});
    c.compare(cfg,*map,p,LocalMotion{},candidates,{},0.,1,cancel);
    REQUIRE(c.winner==-1);
  }
  const auto source=fixture::cloud("query");
  cfg.query_record_dir.clear();
  cfg.async_verify_en=true;
  auto search=[&](const Cloud&,const Vec&,const std::atomic<bool>&) {
    auto result=match(source,Vec::Zero(),cancel);
    result.candidates[0].T_map_lidar=rival;
    return result;
  };
  for(double offset:{0.,.27}) {
    RelocalizationManager manager(cfg,EvidenceFixture::map(data,offset),Eigen::Matrix3d::Identity(),search);
    const double start=launch(manager,source);
    auto advance=[&](int frame) {
      auto p=packet(start+.1*frame,source);
      p.independent.clear();
      for(int j=0;j<12;++j)
        p.independent.push_back({p.scan_id,uint64_t(j),p.stamp,Vec::Zero(),point(frame%2,j)});
      REQUIRE(!manager.ingest(p));
      fixture::await([&]{manager.poll();return !manager.workerBusy();});
      return p.stamp;
    };
    for(int i=1;i<=4;++i)advance(i);
    REQUIRE(!manager.hasConfirmedAtBoundary());
    if(offset!=0.) {
      REQUIRE(manager.hypotheses()==2 && manager.state()==State::VERIFYING);
      continue;
    }
    REQUIRE(manager.hypotheses()==1);
    advance(5);
    REQUIRE(!manager.hasConfirmedAtBoundary());
    const double stamp=advance(6);
    REQUIRE(manager.takeConfirmedAtBoundary(0,stamp));
    REQUIRE(!manager.valid());
  }
}

inline void RejectSingleSurface() {
  using namespace directional_test;
  const auto source=fixture::cloud("query");
  const auto pose=fixture::truth(),other=opposite(pose);
  for(bool moving:{false,true}) {
    auto cfg=fixture::config();
    cfg.multi_hypothesis_en=cfg.direction_check_en=true;
    cfg.continue_after_motion=moving;
    auto data=std::make_shared<MapEvidence>();
    std::vector<Vec> wall;
    for(int y=-5;y<=19;y+=4) for(double z:{-.7,.7}) {
      const Vec p(25.,y,z);
      wall.push_back(p);
      data->addRay(pose.translation(),pose*p);
      const Vec stop=other*(.72*p);
      data->addRay(other.translation(),stop);
      data->addRay(other.translation()+Vec(0.,.15,0.),stop);
    }
    RelocalizationManager manager(cfg,EvidenceFixture::map(data),Eigen::Matrix3d::Identity(),match);
    const double start=launch(manager,source);
    for(int i=1;i<=2;++i) {
      const double shift=moving?.15*i:0.;
      auto p=packet(start+.1*i,source,shift);
      p.independent.clear();
      for(const auto& pt:wall)
        p.independent.push_back({p.scan_id,p.independent.size(),p.stamp,Vec::Zero(),pt-Vec(shift,0.,0.)});
      REQUIRE(!manager.ingest(p));
      const auto& true_pose=EvidenceFixture::evidence(manager).at(1);
      REQUIRE(true_pose.predicted.support()>=6 && true_pose.opposite.conflict()>=6);
    }
    REQUIRE(manager.hypotheses()==2 && manager.state()==State::VERIFYING);
  }
}
inline void RangeAndViewConsistency() {
  RejectSingleSurface();
  using namespace directional_test;
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=true;
  const auto source=fixture::cloud("query");
  enum Condition { Asymmetric, Symmetric, Unknown, NoFar, RepeatedCell, Moving, WithholdSecond };
  for(auto mode:{Asymmetric,Symmetric,Unknown,NoFar,RepeatedCell,Moving,WithholdSecond}) {
    cfg.continue_after_motion=mode==Moving;
    auto map=EvidenceFixture::map(scene(mode==Symmetric,mode!=Unknown));
    RelocalizationManager manager(cfg,map,Eigen::Matrix3d::Identity(),match);
    const double start=launch(manager,source);
    for(int frame=1;frame<=2;++frame) {
      auto p=packet(start+.1*frame,source,mode==Moving?.15*frame:0.);
      if(mode==NoFar || (mode==WithholdSecond && frame==2))p.independent.clear();
      if(mode==RepeatedCell)for(auto& e:p.independent)e.point=endpoint(1);
      REQUIRE(!manager.ingest(p));
      REQUIRE(!manager.ingest(p));
      REQUIRE(!manager.valid() && manager.state()==State::VERIFYING);
      if(frame==1) {
        REQUIRE(manager.hypotheses()==2);
        const auto& records=EvidenceFixture::evidence(manager);
        REQUIRE(records.size()==2);
        const auto& true_pose=records[1];
        if(mode==NoFar)REQUIRE(true_pose.predicted.support()==0);
        else if(mode==RepeatedCell)REQUIRE(true_pose.predicted.support()<=1);
        else {
          REQUIRE(true_pose.predicted.support()==12);
          REQUIRE(true_pose.predicted.bands[0].support==9 && true_pose.predicted.bands[1].support==3);
          REQUIRE(true_pose.predicted.bands[0].point_support==9 && true_pose.predicted.bands[1].point_support==3);
        }
      }
    }
    if(mode==Asymmetric || mode==Moving) {
      REQUIRE(manager.hypotheses()==1);
      REQUIRE(manager.reason().find("independent scans")!=std::string::npos);
      if(mode==Asymmetric) {
        REQUIRE(!manager.ingest(packet(start+.3,source)));
        REQUIRE(manager.ingest(packet(start+.4,source)));
        REQUIRE(rotationDistance(manager.recovery().match.T_map_lidar.linear(),fixture::truth().linear())<.03);
      }
    } else {
      REQUIRE(manager.hypotheses()==2);
      REQUIRE(manager.reason().find("independent evidence")!=std::string::npos);
    }
  }
}

inline void IndependentVisualVotes() {
  using namespace directional_test;
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=cfg.cross_view_en=true;
  auto camera=std::make_shared<QueryCamera>();
  camera->width=320;camera->height=240;camera->focal=160.;
  camera->ray=[](const Eigen::Vector2d& p){return Vec((p.x()-160.)/160.,(p.y()-120.)/160.,1.);};
  camera->project=[](const Vec& p){return Eigen::Vector2d(160.+160.*p.x()/p.z(),120.+160.*p.y()/p.z());};
  cfg.query_camera=camera;
  cv::Mat image(240,320,CV_8U),descriptors;
  cv::RNG(19).fill(image,cv::RNG::UNIFORM,0,256);
  std::vector<cv::KeyPoint> points;
  const auto source=fixture::cloud("query");
  enum Case {ContradictoryPairs,Missing,Sparse,OneView,Support,Conflict,NewPlace,Future,PreviousSession,OneImage};
  for(auto mode:{ContradictoryPairs,Support,Conflict,NewPlace,Missing,Sparse,OneView,Future,PreviousSession,OneImage}) {
    auto data=scene();
    auto pose=mode==Support?fixture::truth():opposite(fixture::truth());
    if(mode==NewPlace)pose.translation().x()+=7.;
    auto addTracks=[&](const Pose& anchor,size_t offset) {
      for(size_t i=0;i<(mode==Sparse?17:points.size());++i) {
        VisualLandmark lm;
        lm.camera_position=anchor.translation();
        lm.position=anchor*((4.+(i%7)*.5)*camera->ray({points[i].pt.x,points[i].pt.y}));
        std::copy_n(descriptors.ptr<uint8_t>(i),32,lm.descriptor.begin());
        data->addView(1,offset+i,lm);
        if(mode!=OneView)lm.camera_position+=Vec(.24,0.,0.);
        data->addView(2,offset+i,lm);
      }
    };
    cv::ORB::create(1200)->detectAndCompute(image,cv::Mat(),points,descriptors);
    REQUIRE(points.size()>100);
    addTracks(pose,0);
    cv::Mat other(240,320,CV_8U);
    if(mode==ContradictoryPairs) {
      cv::RNG(20).fill(other,cv::RNG::UNIFORM,0,256);
      cv::ORB::create(1200)->detectAndCompute(other,cv::Mat(),points,descriptors);
      addTracks(fixture::truth(),5000);
      // Present A, then an incompatible B after A has left the image window.
      // Also cover an overlap where both anchors were visible at once.
      const auto map=EvidenceFixture::map(data);
      const std::atomic<bool> cancel{false};
      auto pair=[&](const cv::Mat& pixels,double start) {
        std::deque<QueryImage> result;
        for(int j=1;j<=2;++j) {
          QueryImage im;
          im.stamp=start+.03*j;im.header_ns=std::llround(im.stamp*1.e9);
          im.session=1;im.model=camera;im.calibration_id=cfg.calibration_id;
          im.pixels=std::make_shared<const cv::Mat>(pixels+j);
          result.push_back(im);
        }
        return result;
      };
      for(bool overlap:{false,true}) {
        DirectionalComparison comparison;
        std::vector<MatchResult> places{match(source,Vec::Zero(),cancel).candidates[0]};
        auto step=[&](double stamp,const std::deque<QueryImage>& images) {
          comparison.compare(cfg,*map,packet(stamp,source),LocalMotion{},places,images,10.,1,cancel);
        };
        auto a=pair(image,10.),b=pair(other,10.1);
        step(10.1,a);
        REQUIRE(comparison.evidence.front().visual==VisualVote::Support);
        if(overlap) {
          a.insert(a.end(),b.begin(),b.end());
          step(10.2,a);
          REQUIRE(comparison.evidence.front().visual==VisualVote::Conflict);
        }
        step(10.3,b);
        step(10.4,b);
        REQUIRE(comparison.winner<0);
        for(const auto& record:comparison.evidence) REQUIRE(record.visual==VisualVote::Conflict);
        // A new attempt on the same geometry may accept B.
        comparison={};
        places.resize(1);
        step(10.5,b);
        step(10.6,b);
        REQUIRE(places.size()==2 && comparison.winner==1);
      }
    }
    RelocalizationManager manager(cfg,EvidenceFixture::map(data),Eigen::Matrix3d::Identity(),match);
    const double start=launch(manager,source);
    for(int frame=1;frame<=(mode==ContradictoryPairs?5:2);++frame) {
      auto p=packet(start+.1*frame,source);
      if((frame==1 && mode!=Missing) || (frame==2 && mode==ContradictoryPairs))for(int j=1;j<=2;++j) {
        QueryImage im;
        im.stamp=start+.1*(frame-1)+.03*(mode==OneImage?1:j)+(mode==Future?1.:0.);
        im.header_ns=std::llround(im.stamp*1.e9);
        im.session=manager.querySession()+(mode==PreviousSession?1:0);
        im.model=camera;im.calibration_id=cfg.calibration_id;
        im.pixels=std::make_shared<const cv::Mat>((frame==1?image:other)+j);
        p.images.push_back(im);
      }
      REQUIRE(!manager.ingest(p));
      REQUIRE(manager.state()==State::VERIFYING && !manager.valid());
      const auto& records=EvidenceFixture::evidence(manager);
      REQUIRE(records.size()>=2);
      const auto expected=mode==Support?VisualVote::Support:
          (mode==Conflict || mode==NewPlace || mode==ContradictoryPairs)?VisualVote::Conflict:VisualVote::Unknown;
      REQUIRE(records[1].visual==expected);
      if(mode==ContradictoryPairs && frame>=2)REQUIRE(records[0].visual==VisualVote::Conflict);
      if(mode==NewPlace)REQUIRE(records.size()==3 && records[2].visual==VisualVote::Support);
    }
    REQUIRE(manager.hypotheses()==(mode==NewPlace?3:(mode==Conflict || mode==ContradictoryPairs)?2:1));
  }
}

inline void EmptySearchVisualRecall() {
  using namespace directional_test;
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=cfg.cross_view_en=true;
  auto camera=std::make_shared<QueryCamera>();
  camera->width=320;camera->height=240;camera->focal=160.;
  camera->ray=[](const Eigen::Vector2d& p){return Vec((p.x()-160.)/160.,(p.y()-120.)/160.,1.);};
  camera->project=[](const Vec& p){return Eigen::Vector2d(160.+160.*p.x()/p.z(),120.+160.*p.y()/p.z());};
  cfg.query_camera=camera;
  auto data=scene();
  cv::Mat image(240,320,CV_8U),descriptors;
  data->visual_mask=cv::Mat(image.size(),CV_8U,cv::Scalar(255));
  cv::RNG(53).fill(image,cv::RNG::UNIFORM,0,256);
  std::vector<cv::KeyPoint> keys;
  auto detector=cv::ORB::create(1200);
  detector->setFastThreshold(10);
  detector->detectAndCompute(image,data->visual_mask,keys,descriptors);
  REQUIRE(keys.size()>=250);
  const auto anchor=fixture::truth();
  for(size_t i=0;i<250;++i) {
    VisualLandmark lm;
    lm.camera_position=anchor.translation();
    lm.position=anchor*((4.+(i%7)*.5)*camera->ray({keys[i].pt.x,keys[i].pt.y}));
    std::copy_n(descriptors.ptr<uint8_t>(i),32,lm.descriptor.begin());
    data->addView(1,i,lm);
    lm.camera_position+=Vec(.24,0.,0.);
    data->addView(2,i,lm);
  }
  const auto out=fixture::output("empty_search_visual");
  cfg.map_path=(out/"observable.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  std::filesystem::copy_file(fixture::directory()/"observable.pcd",cfg.map_path);
  std::filesystem::copy_file(fixture::directory()/"observable.pcd.yaml",cfg.metadata_path);
  std::ofstream(out/"optimized_trajectory.tum")<<"poses";
  std::ofstream(out/"offline_summary.yaml")<<"sources";
  cfg.map_index_path=(out/"geometry.index").string();
  cfg.evidence_path=(out/"verified.bin").string();
  fixture::map()->writeIndex(cfg.map_index_path);
  data->save(cfg,cfg.evidence_path);
  cfg.evidence_sha256=data->digest(cfg.evidence_path);
  const auto map=PriorMapManager::load(cfg);
  const auto source=fixture::cloud("query");
  enum Case { Complete, Incomplete, NoSecondImage, NoRays, Disabled };
  for(auto mode:{Complete,Incomplete,NoSecondImage,NoRays,Disabled}) {
    cfg.cross_view_en=mode!=Disabled;
    RelocalizationManager manager(cfg,map,Eigen::Matrix3d::Identity(),
      [mode](const auto&,const auto&,const auto&) {
        MatchResult r;r.search_complete=mode!=Incomplete;r.reason="empty search";return r;
      });
    fixture::launch(manager,source);
    fixture::await([&]{manager.poll();return !manager.workerBusy();});
    REQUIRE(!manager.valid() && manager.hypotheses()==0);
    if(mode==Incomplete || mode==Disabled) {
      REQUIRE(manager.state()!=State::VERIFYING);
      continue;
    }
    REQUIRE(manager.state()==State::VERIFYING);
    const double t=manager.processedStamp();
    auto first=packet(t+.1,source);
    for(int j=1;j<=(mode==NoSecondImage?1:2);++j) {
      QueryImage im;
      im.stamp=t+.03*j;im.header_ns=std::llround(im.stamp*1.e9);
      im.session=manager.querySession();im.model=camera;im.calibration_id=cfg.calibration_id;
      im.pixels=std::make_shared<const cv::Mat>(image+j);
      first.images.push_back(im);
    }
    if(mode==NoRays)first.independent.clear();
    REQUIRE(!manager.ingest(first));
    if(mode==NoSecondImage) {
      REQUIRE(manager.state()!=State::VERIFYING && manager.hypotheses()==0);
      continue;
    }
    REQUIRE(manager.hypotheses()==1 && !manager.valid());
    REQUIRE(EvidenceFixture::evidence(manager).front().visual==VisualVote::Support);
    auto next=packet(t+.2,source);
    if(mode==NoRays)next.independent.clear();
    REQUIRE(!manager.ingest(next));
    if(mode==NoRays) {
      REQUIRE(manager.reason().find("independent evidence")!=std::string::npos);
      continue;
    }
    REQUIRE(manager.reason().find("independent scans")!=std::string::npos);
    REQUIRE(!manager.ingest(packet(t+.3,source)));
    REQUIRE(manager.ingest(packet(t+.4,source)));
    REQUIRE((manager.recovery().match.T_map_lidar.translation()-anchor.translation()).norm()<.05);
  }
}
