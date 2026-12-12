// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "offline_mapping.h"
#include <Eigen/Eigenvalues>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <iostream>

namespace sa_offline::stop {
using Span=std::pair<size_t,size_t>;
using XYZ=Eigen::Vector3f;
using Cloud=std::vector<XYZ>;

inline bool quiet(const Recording& r,Time start,Time end) {
  if(start>=end || r.imu.empty())return false;
  auto from=std::upper_bound(r.imu.begin(),r.imu.end(),start,[](Time t,const Imu& m){return t<m.stamp;});
  double weight=0.;
  Vec3 mean=Vec3::Zero(),spin=Vec3::Zero();
  double moment=0.;
  Time last=start;
  for(auto it=from;it!=r.imu.end() && it->stamp<=end;++it) {
    if(it->stamp<=last || it->stamp-last>maxImuGap || !(it->gyro.norm()<r.origin.max_gyro))return false;
    ++weight;
    mean+=it->acc;
    spin+=it->gyro;
    moment+=it->acc.squaredNorm();
    last=it->stamp;
  }
  if(weight<r.origin.minimum || end-last>maxImuGap)return false;
  mean/=weight;spin/=weight;
  return std::abs(mean.norm()-r.rig.gravity.norm())<.15 && spin.norm()<.01 &&
         moment/weight-mean.squaredNorm()<r.origin.max_std*r.origin.max_std;
}

struct Witness {
  cv::Mat image;
  Cloud cloud;
  Time stamp=0,scan=0;
};

inline Witness between(const Recording& r,Time a,Time b) {
  Witness w;
  // The offline graph creates plane observations only at |t-key| <= 110 ms.
  // Use one other revolution in the interior. No test echo (>=20 m),
  // no time selected by either adjacent keyframe and no image keyframe.
  constexpr Time exclusion=110000000;
  if(b-a<=2*exclusion)return w;
  const Time begin=a+exclusion,end=b-exclusion,middle=a+(b-a)/2;
  for(size_t j=0;j<r.frames.size();++j) {
    const Time t=r.frames[j].stamp;
    if(t<=a || t>=b || (w.stamp && std::abs(w.stamp-middle)<=std::abs(t-middle)))continue;
    if(r.gray[j].size()!=size_t(r.rig.width)*r.rig.height)continue;
    w.stamp=t;
    w.image=cv::Mat(r.rig.height,r.rig.width,CV_8UC1,const_cast<uint8_t*>(r.gray[j].data()));
  }
  if(!w.stamp)return w;
  const double blind=r.rig.blind*r.rig.blind;
  auto it=std::upper_bound(r.scans.begin(),r.scans.end(),begin,[](Time t,const Scan& s){return t<s.stamp;});
  for(;it!=r.scans.end() && it->stamp<end;++it) {
    Cloud sample;
    for(const auto& p:it->points) {
      if(p.offset<0 || it->stamp+p.offset>=end || !p.xyz.allFinite() || p.ring>=16)continue;
      const double d=p.xyz.squaredNorm();
      if(d>blind && d<400.)sample.push_back(p.xyz);
    }
    if(sample.size()>w.cloud.size()) {
      w.scan=it->stamp;
      w.cloud=std::move(sample);
    }
  }
  return w;
}

inline bool stablePixels(const cv::Mat& a,const cv::Mat& b,const cv::Mat& mask) {
  std::vector<cv::Point2f> p,flow,back;
  cv::goodFeaturesToTrack(a,p,110,.012,14,mask);
  if(p.size()<18)return false;
  std::vector<uchar> valid,recovered;
  std::vector<float> error;
  cv::calcOpticalFlowPyrLK(a,b,p,flow,valid,error);
  cv::calcOpticalFlowPyrLK(b,a,flow,back,recovered,cv::noArray());
  std::set<int> cells;
  std::size_t count=0;
  for(size_t i=0;i<p.size();++i) {
    if(!valid[i] || !recovered[i] || error[i]>18 || cv::norm(p[i]-back[i])>.8 ||
       cv::norm(flow[i]-p[i])>1.3)continue;
    ++count;
    cells.insert(int(p[i].y*3/a.rows)*4+int(p[i].x*4/a.cols));
  }
  // Require most of the original features, not just the surviving matches.
  return count>=18 && count*10>=9*p.size() && cells.size()>=6;
}

// Azimuth coverage alone cannot determine whether six independent twists
// are observable. Use disjoint local plane patches in the actual matched
// cloud and the loop verification's default eigenvalue ratio.
inline bool fullRank(const Cloud& matched) {
  struct Patch {
    Vec3 sum=Vec3::Zero();
    Eigen::Matrix3d outer=Eigen::Matrix3d::Zero();
    double count=0;
  };
  std::map<std::array<int,3>,Patch> bins;
  double meanRange=0.;
  for(const XYZ& x:matched) {
    const Vec3 p=x.cast<double>();
    const auto v=(p/1.15).array().floor().cast<int>().eval();
    auto& bin=bins[{v.x(),v.y(),v.z()}];
    bin.sum+=p;
    bin.outer.noalias()+=p*p.transpose();
    ++bin.count;
    meanRange+=p.norm();
  }
  if(matched.empty() || !(meanRange>0.))return false;
  meanRange/=double(matched.size());
  Eigen::MatrixXd info=Eigen::MatrixXd::Zero(6,6);
  int count=0;
  for(const auto& [key,bin]:bins) {
    if(bin.count<12)continue;
    const Vec3 c=bin.sum/bin.count;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(bin.outer/bin.count-c*c.transpose());
    const auto& lam=eig.eigenvalues();
    if(eig.info()!=Eigen::Success || lam[1]<.004 || lam[0]>std::min(.0015,.08*lam[1]))continue;
    const Vec3 n=eig.eigenvectors().col(0);
    Eigen::Matrix<double,6,1> h;
    h<<c.cross(n)/meanRange,n;
    info.noalias()+=h*h.transpose();
    ++count;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> spectrum(info,Eigen::EigenvaluesOnly);
  const auto& ev=spectrum.eigenvalues();
  if(spectrum.info()!=Eigen::Success || !(ev[5]>0.))return false;
  std::cerr<<" planes="<<count<<" ratio="<<ev[0]/ev[5];
  return ev[0]>=1.e-4*ev[5];
}

inline bool overlap(const Cloud& source,const Cloud& target) {
  if(std::min(source.size(),target.size())<200)return false;
  constexpr float radius=2*.022f;
  using Key=std::array<int,3>;
  auto key=[](const XYZ& p)->Key {
    return {int(std::floor(p.x()/radius)),int(std::floor(p.y()/radius)),int(std::floor(p.z()/radius))};
  };
  std::map<Key,Cloud> grid;
  for(const auto& p:target)grid[key(p)].push_back(p);
  std::set<int> sectors;
  Cloud matched;
  for(const auto& p:source) {
    const auto [x,y,z]=key(p);
    bool found=false;
    for(int i=x-1;!found && i<=x+1;++i)
      for(int j=y-1;!found && j<=y+1;++j)
        for(int k=z-1;!found && k<=z+1;++k) {
          auto it=grid.find({i,j,k});
          if(it==grid.end())continue;
          for(const auto& q:it->second)
            if((q-p).squaredNorm()<=radius*radius){found=true;break;}
        }
    if(found) {
      matched.push_back(p);
      sectors.insert(2*int(std::floor(std::atan2(p.y(),p.x())*(4./std::acos(-1.))))+(p.z()>0));
    }
  }
  return matched.size()*10>=9*source.size() && sectors.size()>=6 && fullRank(matched);
}

inline std::vector<Span> detect(const Recording& r,const std::vector<State>& keys) {
  std::vector<Span> runs;
  if(keys.size()<4 || r.gray.size()!=r.frames.size() || r.scans.empty() ||
      !(r.rig.fx>0. && r.rig.fy>0.) ||
      r.mask.empty() || r.mask.size()!=size_t(r.rig.width)*r.rig.height)return runs;
  cv::Mat mask(r.rig.height,r.rig.width,CV_8UC1,const_cast<uint8_t*>(r.mask.data())),safe;
  cv::erode(mask,safe,cv::Mat(),cv::Point(-1,-1),10,cv::BORDER_CONSTANT,cv::Scalar(0));
  size_t first=0;
  Witness reference;
  auto finish=[&](size_t end) {
    // Only constrain poses bracketed on both sides by qualified gaps.
    if(first && end>=first+2 && (keys[end].stamp-keys[first-1].stamp)*1.e-9>=r.origin.duration)
      runs.push_back({first,end-1});
    first=0;
  };
  for(size_t i=1;i<keys.size();++i) {
    const auto a=keys[i-1].stamp,b=keys[i].stamp;
    if(!quiet(r,a,b)){finish(i-1);continue;}
    auto w=between(r,a,b);
    std::cerr<<"rest-gap "<<i<<" image="<<w.stamp<<" scan="<<w.scan<<" points="<<w.cloud.size();
    if(!w.stamp || !w.scan || w.cloud.size()<200) {
      std::cerr<<" unsupported\n";
      finish(i-1);continue;
    }
    if(first) {
      const bool visual=reference.stamp<w.stamp && stablePixels(reference.image,w.image,safe);
      const bool geometry=reference.scan<w.scan && overlap(reference.cloud,w.cloud) && overlap(w.cloud,reference.cloud);
      std::cerr<<" klt="<<visual<<" reciprocal="<<geometry;
      if(!(visual && geometry))finish(i-1);
    }
    std::cerr<<"\n";
    if(!first){first=i;reference=std::move(w);}
  }
  finish(keys.size()-1);
  return runs;
}
}
