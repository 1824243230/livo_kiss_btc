// SPDX-License-Identifier: GPL-2.0-only
#include "sa_vio.h"
#include <vikit/pinhole_camera.h>
#include <stdexcept>
#define CHECK_MASK(x) do { if (!(x)) throw std::runtime_error("recovery mask: " #x); } while(false)

void RecoveryDirectMask() {
  vk::PinholeCamera camera(160,120,1.,100,100,80,60);
  vk::PinholeCamera distorted(160,120,1.,100,100,80,60,.1);
  StatesGroup x;
  x.rot_end.setIdentity();
  x.pos_end.setZero();
  cv::Mat image(120,160,CV_8UC1,cv::Scalar(100));
  cv::Mat valid(120,160,CV_8UC1,cv::Scalar(255));
  valid.colRange(0,10).setTo(0);
  SAVioManager vio;
  vio.setCamera(&distorted);
  vio.setExtrinsics(M3D::Identity(),V3D::Zero(),M3D::Identity(),V3D::Zero());
  CHECK_MASK(vio.recoveryCamera()[0] == 0.);
  CHECK_MASK(!cv::countNonZero(vio.recoveryMask(image,x)));
  vio.setCamera(&camera);
  vio.setValidMask(valid);
  const auto k=vio.recoveryCamera();
  CHECK_MASK(k[0]==100. && k[1]==100. && k[2]==80. && k[3]==60.);
  cv::Mat a=vio.recoveryMask(image,x);
  CHECK_MASK(cv::norm(valid,a,cv::NORM_INF)==0.);
  a.setTo(0);
  CHECK_MASK(cv::norm(valid,vio.recoveryMask(image,x),cv::NORM_INF)==0.);
  pointWithVar anchor{};
  anchor.point_b=anchor.point_w=V3D(0.,0.,4.);
  anchor.normal=V3D::UnitZ();
  anchor.var=anchor.body_var=M3D::Identity()*.0001;
  vio.advanceWindow(image,x,{anchor},1.);
  x.pos_end.x()=.8;
  auto b=vio.recoveryMask(image,x);
  CHECK_MASK(!cv::countNonZero(b(cv::Rect(57,57,8,8))));
  CHECK_MASK(b.at<uchar>(60,80) && !b.at<uchar>(60,8));
  CHECK_MASK(vio.windowSize()==1 && vio.window().front().obs.at(0).nused==1);
  auto cfg=vio.getConfig();
  cfg.local_quality_en=cfg.patch_information_en=cfg.plane_patch_warp_en=true;
  vio.setConfig(cfg);
  x.pos_end.z()=2.;
  auto c=vio.recoveryMask(image,x);
  CHECK_MASK(!c.at<uchar>(66,46) && !c.at<uchar>(54,34) && c.at<uchar>(60,51));
}
