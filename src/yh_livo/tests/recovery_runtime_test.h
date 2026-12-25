#include <filesystem>
#pragma once
#include "recovery_inputs.h"
namespace {
void RecoveryInvalidSetup() {
  using namespace yh_livo;
  for(int i=0;i<10;++i) {
    RecoveryConfig c;
    c.mode="active";c.stage="joint";
    if(i==0) c.stage="";
    if(i==1) c.mode="enable";
    if(i==2) c.max_age=std::numeric_limits<double>::quiet_NaN();
    if(i==3) c.candidates=1;
    if(i==4) c.references=0;
    if(i==5) c.accepted=-1;
    if(i==6) c.release=c.weak;
    if(i==7) c.weak=0.;
    if(i==8) c.stage="unknown";
    bool rejected=false;
    try { c.validate(i!=9); } catch(const std::invalid_argument& e) {
      REQUIRE(std::string(e.what()).find("saif/recovery")!=std::string::npos);
      rejected=true;
    }
    REQUIRE(rejected);
  }
}
void RecoveryOffShadowParity() {
  using namespace yh_livo;
  RecoveryConfig c;
  c.validate(false);
  REQUIRE(!c.enabled());
  auto off=makeTestMapper();
  REQUIRE(!off->recovery_);
  c.mode="shadow"; c.stage="joint"; c.validate(true);
  REQUIRE(c.enabled() && !c.active());
  const auto before=off->_state;
  StatesGroup candidate=before; candidate.pos_end.x()=9.;
  c.apply(off->_state,candidate);
  REQUIRE((off->_state-before).isZero() && off->_state.cov==before.cov);
  c.mode="active";c.apply(off->_state,candidate);
  REQUIRE(off->_state.pos_end.x()==9.);
  // Use a distinct ROS namespace. The trial output directory does not exist yet.
  ros::NodeHandle node,params("~recovery_test");
  params.setParam("common/img_en",1);
  params.setParam("imu/imu_en",true);
  params.setParam("extrin_calib/extrinsic_R",std::vector<double>{1,0,0,0,1,0,0,0,1});
  params.setParam("extrin_calib/extrinsic_T",std::vector<double>{0,0,0});
  params.setParam("extrin_calib/Rcl",std::vector<double>{1,0,0,0,1,0,0,0,1});
  params.setParam("extrin_calib/Pcl",std::vector<double>{0,0,0});
  params.setParam("camera/model","Pinhole");
  params.setParam("camera/height",480);params.setParam("camera/width",640);
  params.setParam("camera/fx",295.);params.setParam("camera/fy",263.);
  params.setParam("camera/cx",320.);params.setParam("camera/cy",240.);
  params.setParam("preprocess/lidar_type",int(VELO16));
  params.setParam("preprocess/feature_extract_enabled",false);
  params.setParam("lio/adaptive_support_en",true);
  params.setParam("saif/observability_en",true);
  params.setParam("sa_vio/local_quality_en",true);
  params.setParam("saif/recovery/mode","shadow");
  params.setParam("saif/recovery/stage","joint");
  params.setParam("evaluation/enabled",true);
  const auto path=std::filesystem::temp_directory_path()/("corridor_"+std::to_string(ros::WallTime::now().toNSec()));
  params.setParam("evaluation/output_dir",path.string());
  {
    LIVMapper shadow(node,params);
    REQUIRE(shadow.recovery_ && shadow.recovery_->config.enabled());
    REQUIRE(std::filesystem::exists(path/"recovery_events.csv"));
    REQUIRE(std::filesystem::exists(path/"recovery_sources.csv"));
    auto& previous=*shadow.recovery_;
    previous.inputs.append({1000000000,1,3,1005000000,{1.,1.,1.}},3);
    previous.history.frames[23]={};
    previous.trial.frames[42]={};
    previous.segment=5;
  }
  // A restarted session must be independent even when the namespace is reused.
  params.setParam("evaluation/output_dir",(path/"restart").string());
  {
    LIVMapper restarted(node,params);
    REQUIRE(restarted.recovery_);
    auto& fresh=*restarted.recovery_;
    REQUIRE(fresh.segment==0 && fresh.inputs.checkpoint()==0);
    REQUIRE(fresh.history.frames.empty() && fresh.trial.frames.empty());
    REQUIRE(fresh.history.window.clones().empty());
    REQUIRE(fresh.history.window.jointCovariance().size()==0);
  }
  params.setParam("evaluation/output_dir",(path/"off").string());
  params.setParam("saif/recovery/mode","off");
  {
    LIVMapper explicit_off(node,params);
    REQUIRE(!explicit_off.recovery_);
    REQUIRE(!std::filesystem::exists(path/"off"/"recovery_events.csv"));
  }
}
}
