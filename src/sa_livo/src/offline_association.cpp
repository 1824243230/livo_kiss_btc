// SPDX-License-Identifier: GPL-2.0-only
#include "offline_mapping.h"
#include "offline_clock.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <Eigen/Eigenvalues>
#include <iostream>

namespace sa_offline {
namespace {
using Cell=std::tuple<int,int,int>;
Cell cell(const Vec3& p) {
  const auto v=(p/1.15).array().floor().cast<int>().eval();
  return {v.x(),v.y(),v.z()};
}
struct Moments {
  Vec3 sum=Vec3::Zero();
  Eigen::Matrix3d outer=Eigen::Matrix3d::Zero();
  std::vector<Source> support;
  void add(const Vec3& p,const Source& id) {
    sum+=p; outer.noalias()+=p*p.transpose(); support.push_back(id);
  }
};

// Build disjoint local surface tracks. An observation represents one
// keyframe's independent samples, with no duplicated point-to-map edge.
size_t surfaces(const Recording& r,Bundle& b,const Curve& curve) {
  std::vector<std::map<Cell,Moments>> bins(b.states.size());
  auto bounds=r.bounds();
  bounds.first=b.states.front().stamp; bounds.last=b.states.back().stamp;
  auto byTime=[](const State& a,Time t){return a.stamp<t;};
  for(const auto& scan:r.scans) {
    for(size_t i=0;i<scan.points.size();++i) {
      const auto& raw=scan.points[i];
      const Time t=scan.stamp+raw.offset;
      if(!bounds.usable(t)) continue;
      auto it=std::lower_bound(b.states.begin(),b.states.end(),t,byTime);
      if(it!=b.states.begin() && t-std::prev(it)->stamp<it->stamp-t) --it;
      if(std::abs(it->stamp-t)>110000000) continue;
      const auto owner=pointOwner(r.frames,t);
      if(owner==r.frames.end() || !owner->admitted) continue;
      const double d=raw.xyz.squaredNorm();
      if(!(d>r.rig.blind*r.rig.blind && d<std::min(900.,r.rig.max_range*r.rig.max_range))) continue;
      const auto pose=curve.at(t);
      const Vec3 world=pose.q*(r.rig.imu_lidar*raw.xyz.cast<double>())+pose.p;
      bins[it-b.states.begin()][cell(world)].add(world,{Source::Laser,scan.stamp,static_cast<int64_t>(i)});
    }
  }
  std::map<Cell,size_t> live;
  size_t conflicts=0;
  for(size_t j=0;j<bins.size();j++) {
    const auto& pose=b.states[j];
    for(auto& [id,bin]:bins[j]) {
      const double n=bin.support.size();
      if(n<12) continue;
      const Vec3 center=bin.sum/n;
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(bin.outer/n-center*center.transpose());
      const auto& lambda=eig.eigenvalues();
      if(eig.info()!=Eigen::Success || lambda[1]<.004 || lambda[0]>std::min(.0015,.08*lambda[1])) continue;
      Vec3 normal=eig.eigenvectors().col(0);
      auto existing=live.find(id);
      bool join=false;
      if(existing!=live.end()) {
        const auto& plane=b.planes[existing->second];
        const auto first=plane.measurements.front().index, last=plane.measurements.back().index;
        if(pose.stamp-b.states[last].stamp<900000000 && pose.stamp-b.states[first].stamp<4000000000LL) {
          join=compatible(plane,center,normal);
          if(!join) ++conflicts;
        }
      }
      if(!join) {
        live[id]=b.planes.size();
        b.planes.push_back({center,normal,{}});
      }
      auto& plane=b.planes[live[id]];
      if(plane.normal.dot(normal)<0) normal=-normal;
      // First-order PCA eigenvector perturbation in the less constrained
      // tangent direction. Roundoff can make a planar sample's λ0 negative.
      const double gap=lambda[1]-lambda[0];
      const double variance=std::max(0.,lambda[0])*lambda[1]/(n*gap*gap);
      plane.measurements.push_back({j,pose.q.conjugate()*(center-pose.p),
          pose.q.conjugate()*normal,std::move(bin.support),std::sqrt(lambda[1]),
          variance,2.*std::sqrt(lambda[2])});
    }
    bins[j].clear();
  }
  auto single=[](const Plane& a){return a.measurements.size()<2;};
  b.planes.erase(std::remove_if(b.planes.begin(),b.planes.end(),single),b.planes.end());
  return conflicts;
}

// Stereo by motion, without a LiDAR depth residual. Reject poorly
// conditioned rays and behind-camera or mismatched observations.
bool triangulate(Track& track,const Rig& rig,const std::vector<State>& states) {
  if(track.measurements.size()<3) return false;
  Eigen::Matrix3d A=Eigen::Matrix3d::Zero();
  Vec3 b=Vec3::Zero();
  const auto extr=rig.camera_imu.inverse();
  for(const auto& m:track.measurements) {
    const auto& s=states.at(m.index);
    const Vec3 o=s.p+s.q*extr.translation();
    Vec3 ray=s.q*(extr.linear()*Vec3((m.u-rig.cx)/rig.fx,(m.v-rig.cy)/rig.fy,1).normalized());
    const auto proj=(Eigen::Matrix3d::Identity()-ray*ray.transpose()).eval();
    A+=proj; b+=proj*o;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(A);
  if(eig.eigenvalues()[0]<.00025*eig.eigenvalues()[2]) return false;
  track.world=A.ldlt().solve(b);
  if(!track.world.allFinite()) return false;
  for(const auto& m:track.measurements) {
    const auto& s=states[m.index];
    const Vec3 x=rig.camera_imu*(s.q.conjugate()*(track.world-s.p));
    if(x.z()<.6 || x.z()>60 || std::hypot(rig.fx*x.x()/x.z()+rig.cx-m.u,
                                          rig.fy*x.y()/x.z()+rig.cy-m.v)>3.5) return false;
  }
  return true;
}

struct Feature {
  cv::Point2f pixel;
  Track track;
  int64_t id;
};

std::vector<Track> visual(const Recording& r,std::vector<State>& keys) {
  constexpr int capacity=110;
  const auto& rig=r.rig;
  const auto bounds=r.bounds();
  cv::Mat mask(rig.height,rig.width,CV_8UC1,const_cast<uint8_t*>(r.mask.data())),previous;
  cv::Mat safe;
  cv::erode(mask,safe,cv::Mat(),cv::Point(-1,-1),10,cv::BORDER_CONSTANT,cv::Scalar(0));
  std::vector<Feature> active;
  int64_t id=0;
  std::vector<Track> candidates;
  auto finish=[&](Feature& f) {
    if(f.track.measurements.size()>=3) candidates.push_back(std::move(f.track));
  };
  for(size_t i=0;i<r.frames.size();i++) {
    const State& frame=r.frames[i];
    if(!bounds.usable(frame.stamp)) continue;
    const bool last=i+1==r.frames.size() || r.frames[i+1].stamp>bounds.last;
    cv::Mat image(rig.height,rig.width,CV_8UC1,const_cast<uint8_t*>(r.gray.at(i).data()));
    std::vector<double> shift;
    if(!active.empty()) {
      std::vector<cv::Point2f> old,found,back;
      std::vector<uchar> valid,check;
      std::vector<float> error;
      for(const auto& f:active) old.push_back(f.pixel);
      cv::calcOpticalFlowPyrLK(previous,image,old,found,valid,error);
      cv::calcOpticalFlowPyrLK(image,previous,found,back,check,cv::noArray());
      std::vector<Feature> keep;
      for(size_t j=0;j<active.size();j++) {
        auto& f=active[j];
        const auto p=found[j];
        if(!valid[j] || !check[j] || cv::norm(back[j]-old[j])>.8 || error[j]>18 ||
           !cv::Rect(0,0,rig.width,rig.height).contains(cv::Point(p)) || !safe.at<uchar>(cv::Point(p))) {
          finish(f); continue;
        }
        const auto& m=f.track.measurements.back();
        shift.push_back(std::hypot(m.u-p.x,m.v-p.y));
        f.pixel=p; keep.push_back(std::move(f));
      }
      active.swap(keep);
    }
    previous=image;
    std::sort(shift.begin(),shift.end());
    if(!keys.empty() && !last) {
      const auto& k=keys.back();
      const auto dt=frame.stamp-k.stamp;
      const bool parallax=!shift.empty() && shift[shift.size()/2]>30;
      const bool support=frame.rank>k.rank || (!k.admitted && frame.admitted);
      if(dt<140000000 || (dt<(frame.rank<4 ? 260000000 : 430000000) && !support && !parallax &&
         (frame.p-k.p).norm()<1. && frame.q.angularDistance(k.q)<.14)) continue;
    }
    keys.push_back(frame);
    cv::Mat detect=safe.clone();
    for(const auto& f:active) cv::circle(detect,f.pixel,14,cv::Scalar(0),-1);
    if(int(active.size())<capacity && !last) {
      std::vector<cv::Point2f> fresh;
      cv::goodFeaturesToTrack(image,fresh,capacity-int(active.size()),.012,14,detect);
      for(const auto& point:fresh) active.push_back({point,{Vec3::Zero(),{}},id++});
    }
    for(auto& f:active) {
      f.track.measurements.push_back({keys.size()-1,f.pixel.x,f.pixel.y,{Source::Image,frame.header,f.id}});
      if(last || f.track.measurements.size()==9) finish(f);
    }
    active.erase(std::remove_if(active.begin(),active.end(),
      [](const Feature& f){return f.track.measurements.empty();}),active.end());
  }
  return candidates;
}
} // namespace

void connectSurfaces(Bundle& b,Report& report) {
  // Keep the original local observations. A confirmed link replaces the
  // two independent plane parameters with one, without adding a second
  // copy of any residual. Reject repeated raw sources before voting.
  auto& planes=b.planes;
  std::map<Source,size_t> owner;
  std::vector<bool> remove(planes.size(),false);
  std::map<Cell,std::vector<size_t>> spatial;
  for(size_t i=0;i<planes.size();i++) {
    const auto& p=planes[i];
    if(p.measurements.size()<2 || p.measurements.front().support.empty()) continue;
    const Source id=p.measurements.front().support.front();
    auto [it,inserted]=owner.emplace(id,i);
    if(!inserted) {
      const auto& prev=planes[it->second].measurements;
      const bool same=prev.size()==p.measurements.size() &&
          std::equal(prev.begin(),prev.end(),p.measurements.begin(),
                     [](const auto& a,const auto& b){return a.support==b.support;});
      if(same) {remove[i]=true; report.duplicates.push_back(id);}
      continue;
    }
    spatial[cell(p.origin)].push_back(i);
  }
  auto stamp=[&](const PlaneObservation& m){return b.states.at(m.index).stamp;};
  auto covers=[&](const Plane& p,const Plane& candidate) {
    std::set<size_t> views;
    for(const auto& m:p.measurements) {
      const auto& state=b.states.at(m.index);
      const Vec3 normal=state.q*m.normal;
      const Vec3 shift=state.p+state.q*m.center-candidate.origin;
      // Reproject the finite patch into this observation. A similar
      // infinite supporting plane cannot establish shared visibility.
      if(std::abs(normal.dot(candidate.normal))<.997 || std::abs(candidate.normal.dot(shift))>.04 ||
         std::abs(normal.dot(shift))>.04) return false;
      if(m.support.size()>=12 && shift.norm()<=m.radius) views.insert(m.index);
    }
    return views.size()>=2;
  };
  auto visible=[&](const Plane& p,const Plane& q) {
    const Vec3 a=b.states[p.measurements.back().index].p-p.origin;
    const Vec3 bview=b.states[q.measurements.front().index].p-p.origin;
    return (a-bview).norm()>=.30 && a.dot(p.normal)*bview.dot(p.normal)>0 &&
           a.cross(bview).norm()>.01*a.norm()*bview.norm() && covers(p,q) && covers(q,p);
  };
  std::vector<std::vector<size_t>> matches(planes.size());
  for(const auto& [key,local]:spatial) for(auto i:local) {
    const auto& p=planes[i];
    const auto [x,y,z]=key;
    for(int a=x-1;a<=x+1;a++) for(int c=y-1;c<=y+1;c++) for(int d=z-1;d<=z+1;d++) {
      auto found=spatial.find({a,c,d});
      if(found==spatial.end()) continue;
      for(auto j:found->second) {
        const auto& q=planes[j];
        if(stamp(q.measurements.front())-stamp(p.measurements.back())<=4000000000LL) continue;
        if(!visible(p,q)) {++report.cross_rejected; continue;}
        matches[i].push_back(j);
        matches[j].push_back(i);
      }
    }
  }
  // Both patches must have exactly one counterpart. In a fork no
  // nearest-neighbour tie break can turn ambiguity into a connection.
  for(size_t i=0;i<planes.size();i++) for(auto j:matches[i]) {
    auto& p=planes[i]; auto& q=planes[j];
    if(stamp(p.measurements.front())>=stamp(q.measurements.front())) continue;
    if(matches[i].size()!=1 || matches[j].size()!=1) {++report.cross_rejected; continue;}
    for(auto& m:q.measurements) {
      if(p.normal.dot(q.normal)<0) m.normal=-m.normal;
      p.measurements.push_back(std::move(m));
    }
    report.max_span_s=std::max(report.max_span_s,
        (stamp(p.measurements.back())-stamp(p.measurements.front()))*1.e-9);
    remove[j]=true;
    ++report.cross_accepted;
  }
  size_t kept=0;
  for(size_t i=0;i<planes.size();i++) if(!remove[i]) {
    if(kept!=i) planes[kept]=std::move(planes[i]);
    ++kept;
  }
  planes.resize(kept);
}

void initializeBiases(std::vector<State>& states,const Recording& r) {
  if(!r.profile.frozen()) return;
  for(auto& s:states) {
    s.bg=r.frames.at(0).bg;
    s.ba=r.frames.at(0).ba;
  }
}

Solution optimize(const Recording& r) {
  cv::setNumThreads(2);
  Solution result;
  auto candidates=visual(r,result.states);
  initializeBiases(result.states,r);
  for(int outer=0;outer<(r.profile.frozen()?1:2);outer++) {
    Bundle b;
    b.states=result.states;
    const Curve curve(b.states,r.imu,r.rig.gravity);
    const auto conflicts=surfaces(r,b,curve);
    for(auto& candidate:candidates)
      if(triangulate(candidate,r.rig,b.states)) b.tracks.push_back(candidate);
    std::cerr<<"round="<<outer+1<<" keyframes="<<b.states.size()<<" plane_tracks="<<b.planes.size()
             <<" vision_tracks="<<b.tracks.size()<<" conflicts="<<conflicts<<"\n";
    auto report=solve(b,r,160);
    report.conflicts=conflicts;
    std::cerr<<report.termination<<"\n";
    result.iterations.push_back(std::move(report));
    result.states=std::move(b.states);
    result.tracks=std::move(b.tracks);
  }
  return result;
}
} // namespace sa_offline
