// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "verified_visual.h"
#include "map_evidence.h"

inline void ReverseWallVisibility() {
  using Vec=Eigen::Vector3d;
  sa_localization::MapEvidence wall,sparse,edge;
  const Vec p(0.,1.,.1),a(-2.,0.,.1),b(2.,0.,.1);
  REQUIRE((p-a).dot(p-b)<0.);
  for(int i=-4;i<=4;++i)for(int j=-4;j<=4;++j) {
    const Vec sample=p+Vec(i*.08,0.,j*.08);
    wall.addRay(a,sample);
    edge.addRay(a,sample);
    edge.addRay(a,p+Vec(0.,i*.08,j*.08));
    if(!j)sparse.addRay(a,sample);
    else sparse.addRay(Vec(-34.,0.,0.),sample);
  }
  REQUIRE(wall.sameSurfaceSide(p,a,b));
  REQUIRE(wall.sameSurfaceSide(p,b,a));
  REQUIRE(!wall.sameSurfaceSide(p,a,Vec(2.,2.,.1)));
  REQUIRE(!wall.sameSurfaceSide(p,a,Vec(2.,1.,.1)));
  REQUIRE(!wall.sameSurfaceSide(p+Vec(0.,.2,0.),a,b));
  REQUIRE(!sparse.sameSurfaceSide(p,a,b));
  REQUIRE(!edge.sameSurfaceSide(p,a,b));
}

inline void VerifiedStereoGeometry() {
  using namespace sa_localization::visual;
  Camera first{Eigen::Isometry3d::Identity(),{300.,270.},{320.,240.}};
  Camera second=first;
  second.world_camera.translation().x()=.5;
  const cv::Point2f a(380,267),b(350,267);
  const Eigen::Vector3d truth(1.,.5,5.);
  Eigen::Vector3d point;
  REQUIRE(triangulate(first,a,second,b,point));
  REQUIRE((point-truth).norm()<1.e-8);
  REQUIRE(!triangulate(first,a,first,b,point));
  REQUIRE(!triangulate(first,a,second,a,point));
  REQUIRE(!triangulate(first,b,second,a,point));
  REQUIRE(!triangulate(first,a,second,{350,280},point));
  second.world_camera.translation().x()=.09;
  REQUIRE(!triangulate(first,a,second,b,point));
  // An immediately preceding camera moves only .11 m. At 10 m it
  // supplies too little parallax, but an older camera resolves depth.
  std::vector<Camera> previous(5,first);
  previous[4].world_camera.translation().x()=.11;
  previous[3].world_camera.translation().x()=.4;
  previous[2].world_camera.translation().x()=.7;
  previous[1].world_camera.translation().x()=1.;
  previous[0].world_camera.translation().x()=1.5;
  size_t attempts=0,valid=0;
  visitBaselines(previous,first.world_camera.translation(),
      [](const Camera& c){return c.world_camera.translation().eval();},
      [&](const Camera& c) {
        ++attempts;
        cv::Point2f uv(320.-30.*c.world_camera.translation().x(),240.);
        if(triangulate(first,{320.,240.},c,uv,point)) {
          REQUIRE((point-Eigen::Vector3d(0.,0.,10.)).norm()<1.e-4);
          ++valid;
        }
      });
  REQUIRE(attempts==3 && valid==2);
  first.world_camera.linear()=Eigen::AngleAxisd(.62,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  first.world_camera.translation()=Eigen::Vector3d(100.,-20.,5.);
  second=first;
  second.world_camera.translate(Eigen::Vector3d(.5,0.,0.));
  REQUIRE(triangulate(first,a,second,b,point));
  REQUIRE((point-first.world_camera*truth).norm()<1.e-8);
}

inline void MovingCameraMask() {
  using namespace sa_localization::visual;
  cv::Mat original(240,320,CV_8U,cv::Scalar(255));
  original.at<uchar>(20,20)=0;
  OcclusionMask observations(original);
  for(int i=0;i<12;++i) {
    REQUIRE(observations.sample({2.*i,0,0}));
    REQUIRE(!observations.sample({2.*i+.1,0,0}));
    observations.record({cv::KeyPoint(80,180,31),cv::KeyPoint(25+20*i,60,31)});
    if(i==6) REQUIRE(cv::countNonZero(observations.mask()!=original)==0);
  }
  auto mask=observations.mask();
  REQUIRE(!mask.at<uchar>(180,80) && !mask.at<uchar>(20,20));
  REQUIRE(mask.at<uchar>(60,25) && original.at<uchar>(180,80));
  OcclusionMask excessive(original);
  std::vector<cv::KeyPoint> dense;
  for(int x=0;x<320;x+=15)for(int y=0;y<240;y+=15)dense.emplace_back(x,y,31);
  for(int i=0;i<10;++i) {
    REQUIRE(excessive.sample({2.*i,0,0}));
    excessive.record(dense);
  }
  REQUIRE(cv::countNonZero(excessive.mask()!=original)==0);
}

// Render the same planar texture on the right wall of an outbound view and
// the left wall of a camera looking 180 degrees back from four metres away.
inline void CanonicalReverseDescriptors() {
  using namespace sa_localization::visual;
  cv::Mat wall(480,480,CV_8U);
  cv::RNG(708).fill(wall,cv::RNG::UNIFORM,0,256);
  cv::GaussianBlur(wall,wall,{3,3},.8);
  cv::Mat images[2],masks[2];
  for(int j=0;j<2;++j) {
    cv::Mat remap(480,640,CV_32FC2,cv::Scalar(-1,-1));
    for(int y=0;y<480;++y)for(int x=0;x<640;++x) {
      const double d=(1-2*j)*(x-320.);
      if(d<=75)continue;
      const double z=300./d;
      remap.at<cv::Vec2f>(y,x)={float(240.-(1-2*j)*(z-2.)*110.),float(240.+(y-240)*z*110./260.)};
    }
    cv::remap(wall,images[j],remap,cv::Mat(),cv::INTER_LINEAR);
    masks[j]=images[j]>0;
  }
  auto count=[&](bool canonical) {
    auto orb=cv::ORB::create(1200);
    orb->setFastThreshold(10);
    std::vector<cv::KeyPoint> k[2];
    cv::Mat d[2];
    for(int i=0;i<2;++i) {
      orb->detectAndCompute(images[i],masks[i],k[i],d[i]);
      if(canonical)appendCanonical(images[i],masks[i],{300.,260.},{320.,240.},k[i],d[i]);
    }
    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> matches;
    std::vector<cv::DMatch> back;
    matcher.knnMatch(d[0],d[1],matches,2);
    matcher.match(d[1],d[0],back);
    int n=0;
    for(const auto& row:matches) {
      if(row.size()!=2 || row[0].distance>=.75*row[1].distance)continue;
      const int a=row[0].queryIdx,b=row[0].trainIdx;
      if(back[b].trainIdx!=a)continue;
      const auto p=k[0][a].pt;
      const double z=300./(p.x-320.);
      const cv::Point2f target(320.-300./(4.-z),240.+(p.y-240.)*z/(4.-z));
      if(z>0 && z<4. && cv::norm(target-k[1][b].pt)<3.)++n;
    }
    return n;
  };
  const int old=count(false),updated=count(true);
  std::cout<<"oblique wall mutual inliers "<<old<<" -> "<<updated<<"\n";
  REQUIRE(updated>=18 && updated>old);
}
