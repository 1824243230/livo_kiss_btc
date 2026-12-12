// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "mapper_fixture.h"

inline void SlowVerificationDoesNotBlock() {
  using namespace sa_localization;
  auto mapper=makeTestMapper();
  auto& cfg=mapper->localization_config_;
  cfg.enabled=cfg.async_verify_en=cfg.multi_hypothesis_en=cfg.continue_after_motion=true;
  cfg.stationary_seconds=.2;cfg.stationary_frames=2;cfg.motion_parallax=.02;
  mapper->direct_bag_path_="bounded-verification";
  mapper->localization_status_pub_=mapper->nh.advertise<sa_livo::LocalizationStatus>("/test/verification_status",1);
  MapMetadata meta;
  meta.frame_id=cfg.frame_id;meta.calibration_id=cfg.calibration_id;meta.version="synthetic-slow";
  meta.gravity=Eigen::Vector3d(0.,0.,-9.81);
  const auto cloud=fixture::cloud("observable");
  mapper->prior_map_=std::make_shared<PriorMapManager>(cfg,meta,cloud);
  mapper->localization_=std::make_unique<RelocalizationManager>(cfg,mapper->prior_map_,Eigen::Matrix3d::Identity(),
      [](const auto&,const auto&,const auto&) {
        MatchResult result,a,b;
        result.search_complete=a.success=b.success=true;
        b.T_map_lidar.translation().x()+=60.;
        result.candidates={a,b};
        return result;
      });
  auto& loc=*mapper->localization_;
  int index=0;
  auto consume=[&](double shift) {
    const double stamp=10.+.1*index++;
    PointCloudXYZI::Ptr scan(new PointCloudXYZI);
    for(const auto& point:cloud) {
      PointType p{};
      p.x=point.x-shift;p.y=point.y;p.z=point.z;p.curvature=0.;
      scan->push_back(p);
    }
    mapper->lid_raw_data_buffer.push_back(scan);
    mapper->lid_header_time_buffer.push_back(stamp);
    for(int j=9;j>=0;--j) {
      auto m=boost::make_shared<sensor_msgs::Imu>();
      m->header.stamp.fromSec(stamp-.01*j);m->linear_acceleration.z=9.81;
      mapper->imu_buffer.push_back(m);
    }
    mapper->last_timestamp_lidar=mapper->last_timestamp_imu=stamp;
    REQUIRE(mapper->processLocalization());
    REQUIRE(std::abs(loc.processedStamp()-stamp)<1.e-6 && !loc.valid());
    REQUIRE(mapper->lid_raw_data_buffer.empty() && mapper->imu_buffer.size()<=1);
    REQUIRE(!mapper->localization_buffer_overrun_);
  };
  while(index<8 && loc.state()!=State::RELOCALIZING)consume(0.);
  fixture::await([&]{loc.poll();return loc.state()==State::VERIFYING;});
  std::promise<void> entered,release;
  auto gate=std::async(std::launch::async,[&] {
    std::unique_lock<std::mutex> lock(EvidenceFixture::refinement(*mapper->prior_map_));
    entered.set_value();
    return release.get_future().wait_for(std::chrono::seconds(15))==std::future_status::ready;
  });
  struct Guard {std::promise<void>& signal;bool sent=false;~Guard(){if(!sent)signal.set_value();}} guard{release};
  entered.get_future().wait();
  const double start=loc.processedStamp();
  for(int i=1;i<=cfg.max_lidar_buffer+4;++i) {
    consume(.04*i);
    REQUIRE(loc.state()==State::VERIFYING && loc.workerBusy());
    REQUIRE(gate.wait_for(std::chrono::seconds(0))!=std::future_status::ready);
  }
  REQUIRE(loc.processedStamp()-start>.1*cfg.max_lidar_buffer);
  REQUIRE(loc.localMotion().pose.translation().x()>1.);
  const auto stats=loc.verificationStats();
  REQUIRE(stats.running==1 && stats.pending==1 && stats.replaced>=size_t(cfg.max_lidar_buffer));
  release.set_value();guard.sent=true;
  REQUIRE(gate.get());
  fixture::await([&]{loc.poll();return !loc.workerBusy();});
  REQUIRE(loc.hypotheses()==2 && !loc.valid());
}
