// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Geometry>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

namespace sa_localization::visual {
using Vec = Eigen::Vector3d;

// Coordinates of each actual ORB observation, in the rectified camera.
struct Camera {
  Eigen::Isometry3d world_camera;
  Eigen::Vector2d focal, principal;

  Vec ray(const cv::Point2f& uv) const {
    const auto xy=(Eigen::Vector2d(uv.x,uv.y)-principal).cwiseQuotient(focal).eval();
    return world_camera.linear()*Vec(xy.x(),xy.y(),1.).normalized();
  }
  bool observes(const cv::Point2f& uv,const Vec& point) const {
    const Vec q=world_camera.inverse()*point;
    if(!(q.z()>=.6 && q.z()<30.))return false;
    auto projected=(principal+focal.cwiseProduct(q.head<2>())/q.z()).eval();
    return (projected-Eigen::Vector2d(uv.x,uv.y)).squaredNorm()<=4.;
  }
};

inline bool triangulate(const Camera& a,const cv::Point2f& pa,
                        const Camera& b,const cv::Point2f& pb,Vec& result) {
  const Vec offset=b.world_camera.translation()-a.world_camera.translation();
  if(offset.squaredNorm()<.01)return false;
  const Vec u=a.ray(pa),v=b.ray(pb);
  const double cosine=u.dot(v),sine2=1.-cosine*cosine;
  // Near parallel rays make the solved range dominated by pixel noise.
  if(!(sine2>=.02*.02))return false;
  const double first=(offset.dot(u)-cosine*offset.dot(v))/sine2;
  const double second=(cosine*offset.dot(u)-offset.dot(v))/sine2;
  if(!(first>0 && second>0))return false;
  const Vec x=a.world_camera.translation()+.5*(first*u+offset+second*v);
  if(!a.observes(pa,x) || !b.observes(pb,x))return false;
  result=x;
  return true;
}

// The nearest usable frame may still have too little parallax. Try two
// older distinct baselines, bounding descriptor work even on a slow turn.
template<class Views,class Center,class Visit>
void visitBaselines(Views& previous,const Vec& center,Center position,Visit visit) {
  int tried=0;
  Vec last=center;
  for(auto it=previous.rbegin();it!=previous.rend() && tried<3;++it) {
    const Vec origin=position(*it);
    if((origin-center).norm()<.10 || (origin-last).norm()<.10)continue;
    visit(*it);
    last=origin;
    ++tried;
  }
}

// Camera-rigid texture stays at the same pixels across distant viewpoints.
// Count each selected image once, regardless of ORB pyramid duplicates.
class OcclusionMask {
 public:
  explicit OcclusionMask(const cv::Mat& valid)
      : valid_(valid.clone()),hits_(cv::Mat::zeros(valid.size(),CV_8UC1)) {}
  bool sample(const Vec& center) {
    if(centers_.size()>=24 || !center.allFinite())return false;
    for(const auto& c:centers_) if((center-c).squaredNorm()<1.5*1.5)return false;
    centers_.push_back(center);
    return true;
  }
  void record(const std::vector<cv::KeyPoint>& points) {
    cv::Mat occupied=cv::Mat::zeros(hits_.size(),CV_8UC1);
    for(const auto& k:points)cv::circle(occupied,k.pt,2,cv::Scalar(1),-1);
    hits_+=occupied;
  }
  cv::Mat mask() const {
    if(centers_.size()<8)return valid_.clone();
    cv::Mat fixed=hits_>=double(centers_.size())/2.;
    // Suppress the half-patch neighbourhood too. Never expose a pixel
    // excluded by calibration or remove more than 25% of the valid field.
    cv::dilate(fixed,fixed,cv::Mat(),{-1,-1},16);
    cv::Mat out=valid_.clone();
    out.setTo(0,fixed);
    if(cv::countNonZero(out)*4<3*cv::countNonZero(valid_))return valid_.clone();
    return out;
  }
 private:
  cv::Mat valid_,hits_;
  std::vector<Vec> centers_;
};
// Sample only rays already inside the measured image. A virtual quarter
// turn puts an obliquely seen wall (or floor) into a front-facing patch.
// Opposite travel directions then see the same patch axes. Its ORB pixels
// must be mapped back into the original camera before triangulation or PnP.
inline void appendCanonical(const cv::Mat& input,const cv::Mat& valid,
                            const Eigen::Vector2d& focal,const Eigen::Vector2d& principal,
                            std::vector<cv::KeyPoint>& keys,cv::Mat& descriptors) {
  if(!focal.allFinite() || !principal.allFinite() || focal.minCoeff()<=0)return;
  cv::Mat gray;
  if(input.channels()==3)cv::cvtColor(input,gray,cv::COLOR_BGR2GRAY);
  else gray=input;
  constexpr int w=320,h=240;
  constexpr double f=110.;
  const cv::Matx33d K(focal.x(),0.,principal.x(),0.,focal.y(),principal.y(),0.,0.,1.);
  auto detector=cv::ORB::create(260,1.2f,5);
  detector->setFastThreshold(10);
  for(int axis:{0,1})for(double sign:{-1.,1.}) {
    // The optical axis itself lies outside a normal pinhole camera.
    // Use a shifted crop of the rotated image, always in front of it.
    const cv::Matx33d rays=axis==0 ?
        cv::Matx33d(0.,0.,sign*f, 0.,1.,-h*.5, -sign,0.,f*.75+w*.5*(1.+sign)) :
        cv::Matx33d(1.,0.,-w*.5, 0.,0.,sign*f, 0.,-sign,f*.75+h*.5*(1.+sign));
    const auto H=K*rays;
    cv::Mat patch,mask;
    cv::warpPerspective(gray,patch,H,{w,h},cv::INTER_LINEAR|cv::WARP_INVERSE_MAP);
    cv::warpPerspective(valid,mask,H,{w,h},cv::INTER_NEAREST|cv::WARP_INVERSE_MAP);
    cv::erode(mask,mask,cv::Mat(),{-1,-1},16,cv::BORDER_CONSTANT,cv::Scalar(0));
    std::vector<cv::KeyPoint> found;
    cv::Mat binary;
    detector->detectAndCompute(patch,mask,found,binary);
    for(size_t i=0;i<found.size();++i) {
      auto k=found[i];
      const auto q=H*cv::Vec3d(k.pt.x,k.pt.y,1.);
      k.pt={float(q[0]/q[2]),float(q[1]/q[2])};
      if(!cv::Rect(0,0,input.cols,input.rows).contains(cv::Point(k.pt)) ||
         !valid.at<uchar>(cv::Point(k.pt)))continue;
      k.class_id=axis*2+(sign>0);
      keys.push_back(k);
      descriptors.push_back(binary.row(int(i)));
    }
  }
}
} // namespace sa_localization::visual
