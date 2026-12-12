// SPDX-License-Identifier: GPL-2.0-only
#include "localization.h"
#include "map_evidence.h"
#include "verified_visual.h"
#include <Eigen/Eigenvalues>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

namespace sa_localization {
namespace {
using Pose=Eigen::Isometry3d;
using Vec=Eigen::Vector3d;
Pose interpolate(const Pose& a,const Pose& b,double alpha) {
  Pose p=Pose::Identity();
  p.linear()=Eigen::Quaterniond(a.linear()).slerp(alpha,Eigen::Quaterniond(b.linear())).toRotationMatrix();
  p.translation()=(1.-alpha)*a.translation()+alpha*b.translation();
  return p;
}
}

bool RelocalizationManager::integrateScan(Packet& packet,Pose& prediction,GravityInterval* interval) {
  const auto& imu=packet.imu;
  auto& offsets=packet.point_time_from_end;
  if(imu.size()<2 || (!offsets.empty() && offsets.size()!=packet.cloud.size()) ||
     !std::isfinite(packet.stamp) || !packet.acc_bias.allFinite() || !packet.gyro_bias.allFinite()) return false;
  constexpr double eps=1e-6;
  double begin=packet.stamp;
  for(double offset:offsets) {
    if(!std::isfinite(offset) || offset>eps || offset<-config_.sensor_timeout) return false;
    begin=std::min(begin,packet.stamp+offset);
  }
  if(motion_stamp_>=0) {
    if(packet.stamp<=motion_stamp_ || packet.stamp-motion_stamp_>config_.sensor_timeout) return false;
    // Adjacent spinning scans can overlap at the firing boundary. The local
    // state already covers the previous interval. Never rewind or extrapolate
    // its motion to deskew those points, or count them as new support.
    if(begin<=motion_stamp_) {
      size_t kept=0;
      for(size_t i=0;i<offsets.size();++i) {
        if(packet.stamp+offsets[i]<=motion_stamp_) continue;
        packet.cloud[kept]=packet.cloud[i];
        offsets[kept++]=offsets[i];
      }
      if(kept<size_t(config_.min_query_points)) return false;
      packet.cloud.resize(kept);
      offsets.resize(kept);
    }
    begin=motion_stamp_;
  }
  if(imu.front().stamp>begin+eps || imu.back().stamp<packet.stamp-eps) return false;
  for(size_t i=0;i<imu.size();++i) {
    if(!std::isfinite(imu[i].stamp))return false;
    if(i && (imu[i].stamp<=imu[i-1].stamp || imu[i].stamp-imu[i-1].stamp>config_.motion_imu_gap+eps))
      return false;
  }
  // Integrate the IMU origin, then move back to the LiDAR origin at each knot.
  // Before tilt is constrained by scan motion use rotational deskew and the
  // measured scan velocity, without adding specific force as global acceleration.
  const Vec lever=R_imu_lidar_.transpose()*packet.imu_to_lidar;
  auto omega=[&](const ImuSample& s)->Vec{return R_imu_lidar_.transpose()*(s.gyro-packet.gyro_bias);};
  const bool track_lever=interval && config_.motion_query && config_.direction_check_en;
  Vec velocity=local_velocity_;
  if(!track_lever) velocity-=local_pose_.linear()*omega(imu.front()).cross(lever);
  Pose p=local_pose_;
  std::vector<std::pair<double,Pose>> knots{{begin,p}};
  motion_.bias_variance=std::pow(config_.reset_gyro_bias_std,2);
  for(size_t i=1;i<imu.size();++i) {
    const auto& a=imu[i-1];const auto& b=imu[i];
    const double lo=std::max(begin,a.stamp),hi=std::min(packet.stamp,b.stamp);
    const double dt=hi-lo;
    if(dt<=0)continue;
    // Raw IMU packets bracket the scan. Use the rate at the actual
    // boundary for both position integration and end velocity.
    auto arm_rate=[&](double t)->Vec {
      const double f=(t-a.stamp)/(b.stamp-a.stamp);
      return p.linear()*((1.-f)*omega(a)+f*omega(b)).cross(lever);
    };
    if(track_lever && knots.size()==1) {
      interval->lever_delta_v=-arm_rate(lo);
      velocity+=interval->lever_delta_v;
    }
    const double u=(.5*(lo+hi)-a.stamp)/(b.stamp-a.stamp);
    const Vec w=(1-u)*omega(a)+u*omega(b);
    const Vec axis=w.norm()>1e-10 ? w.normalized() : Vec::UnitX();
    const Eigen::Matrix3d mid=p.linear()*Eigen::AngleAxisd(.5*dt*w.norm(),axis).toRotationMatrix();
    const Vec specific=R_imu_lidar_.transpose()*((1-u)*a.acceleration+u*b.acceleration-packet.acc_bias);
    const Vec force=mid*specific;
    if(interval) {
      // In the query anchor frame, without a gravity or initial speed assumption.
      interval->delta_p+=dt*interval->delta_v+.5*dt*dt*force;
      interval->delta_v+=dt*force;
    }
    Vec acc=Vec::Zero();
    if(motion_.gravityReliable())acc=force+motion_.gravity;
    p.translation()+=dt*velocity+.5*dt*dt*acc-p.linear()*lever;
    velocity+=dt*acc;
    p.linear()=p.linear()*Eigen::AngleAxisd(dt*w.norm(),axis).toRotationMatrix();
    p.translation()+=p.linear()*lever;
    if(track_lever && (hi==packet.stamp || i+1==imu.size()))interval->lever_delta_v+=arm_rate(hi);
    knots.emplace_back(hi,p);
    motion_.rotation_variance+=dt*std::pow(config_.gyro_std_max,2)+dt*dt*motion_.bias_variance;
  }
  if(!validTransform(p) || knots.back().first<packet.stamp-eps)return false;
  if(interval) interval->rotation_variance=motion_.rotation_variance;
  const Pose end_inverse=p.inverse();
  auto atTime=[&](double t)->std::optional<Pose> {
    auto right=std::lower_bound(knots.begin(),knots.end(),t,[](const auto& node,double time){return node.first<time;});
    if(right==knots.end())return {};
    if(right==knots.begin())return end_inverse*right->second;
    const auto& left=*(right-1);
    return end_inverse*interpolate(left.second,right->second,(t-left.first)/(right->first-left.first));
  };
  for(size_t i=0;i<offsets.size();++i) {
    const auto delta=atTime(packet.stamp+offsets[i]);
    if(!delta)continue;
    auto point=packet.cloud[i].getVector3fMap();
    point=(*delta*point.cast<double>()).cast<float>();
  }
  if(config_.direction_check_en) {
    // Echoes may extend beyond the selected near-field scan. The extra
    // stream must never extend the original IMU interval in either direction.
    std::set<uint64_t> seen;
    size_t kept=0;
    for(auto echo:packet.independent) {
      if(!packet.scan_id || echo.scan_id!=packet.scan_id || !std::isfinite(echo.stamp) ||
         echo.stamp<double(packet.scan_id)*1.e-9-eps || echo.stamp<begin || echo.stamp<=motion_stamp_ ||
         echo.stamp>packet.stamp || !echo.point.allFinite() || !echo.origin.allFinite() ||
         !seen.insert(echo.index).second)continue;
      const auto delta=atTime(echo.stamp);
      if(!delta)continue;
      echo.origin=*delta*echo.origin;
      echo.point=*delta*echo.point;
      packet.independent[kept++]=echo;
    }
    packet.independent.resize(kept);
  }
  prediction=p;
  return true;
}

bool usableImage(const QueryImage& im,const Config& cfg,double end,double previous,uint64_t session) {
  if(!im.pixels || im.pixels->empty() || im.header_ns<0 || im.session!=session || im.camera!=0 ||
     im.calibration_id!=cfg.calibration_id || (cfg.query_camera && im.model!=cfg.query_camera) || !std::isfinite(im.stamp) ||
     im.stamp<=previous || im.stamp>end || end-im.stamp>cfg.query_image_seconds)return false;
  // The synchronizer already applied both offsets. Check its result against the
  // original integer clock, allowing only floating-point epoch rounding.
  const double expected=(static_cast<long double>(im.header_ns)+im.correction_ns)*1.e-9L;
  return std::abs(expected-im.stamp)<=1.e-9+3.*std::numeric_limits<double>::epsilon()*std::abs(im.stamp);
}

void RelocalizationManager::retainImages(const Packet& packet,const Pose& relative) {
  while(!images_.empty() && packet.stamp-images_.front().stamp>config_.query_image_seconds)images_.pop_front();
  for(auto image:packet.images) {
    if(!usableImage(image,config_,packet.stamp,image_boundary_,query_session_) ||
       (!images_.empty() && image.stamp<=images_.back().stamp))continue;
    if(image_boundary_<0 && config_.motion_query && image.stamp<packet.stamp)continue;
    image.T_anchor_lidar=image_boundary_<0 ? relative : interpolate(image_pose_,relative,
        (image.stamp-image_boundary_)/(packet.stamp-image_boundary_));
    images_.push_back(std::move(image));
    while(images_.size()>size_t(config_.query_image_capacity))images_.pop_front();
  }
  image_pose_=relative;image_boundary_=packet.stamp;
}

namespace {
using Vote=VisualVote;
struct Evidence { Vote vote=Vote::Unknown;Pose anchor=Pose::Identity(); };
struct Features {
  const QueryImage* image;
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
};

bool consistent(const Pose& a,const Pose& b,double distance,double angle) {
  return (a.translation()-b.translation()).norm()<=distance && rotationDistance(a.linear(),b.linear())<=angle;
}

// The same descriptors are used for all poses. Screen for viewpoint and
// z-buffer occlusions before mutual ratio matching in descriptor space.
Evidence visualPose(const Features& frame,const std::vector<VisualLandmark>& landmarks,const Pose& anchor,
                    bool retrieve=false,const MapEvidence* surfaces=nullptr) {
  const auto& im=*frame.image;
  const auto& camera=*im.model;
  const Pose predicted=anchor*im.T_anchor_lidar;
  const Pose T_camera_map=camera.T_camera_lidar*predicted.inverse();
  const Vec center=T_camera_map.inverse().translation();
  struct Projection {size_t id,cell;double depth;};
  std::vector<Projection> visible;
  const int cols=(camera.width+7)/8;
  std::vector<double> depth(cols*((camera.height+7)/8),std::numeric_limits<double>::infinity());
  for(size_t i=0;i<landmarks.size();++i) {
    if(retrieve) {visible.push_back({i,0,0.});continue;}
    const auto& lm=landmarks[i];
    const Vec xyz=T_camera_map*lm.position;
    if(xyz.z()<.4 || xyz.z()>35.)continue;
    const auto uv=camera.project(xyz);
    if(!uv.allFinite() || uv.x()<1 || uv.y()<1 || uv.x()>=camera.width-1 || uv.y()>=camera.height-1)continue;
    if(camera.mask && !camera.mask->at<uint8_t>(int(uv.y()),int(uv.x())))continue;
    if((lm.position-lm.camera_position).dot(lm.position-center)<=0 &&
       (!surfaces || !surfaces->sameSurfaceSide(lm.position,lm.camera_position,center)))continue;
    const size_t cell=(int(uv.y())/8)*cols+int(uv.x())/8;
    depth[cell]=std::min(depth[cell],xyz.z());visible.push_back({i,cell,xyz.z()});
  }
  cv::Mat map_descriptors;
  std::vector<Vec> positions;
  std::set<std::tuple<int,int,int>> voxels;
  for(const auto& v:visible) {
    if(v.depth>depth[v.cell]+.35)continue;
    const auto& lm=landmarks[v.id];
    const auto bin=(lm.position/.12).array().floor().cast<int>().eval();
    if(!voxels.emplace(bin.x(),bin.y(),bin.z()).second)continue;
    map_descriptors.push_back(cv::Mat(1,32,CV_8U,const_cast<uint8_t*>(lm.descriptor.data())));
    positions.push_back(lm.position);
  }
  constexpr int minimum=18;
  if(map_descriptors.rows<minimum || frame.descriptors.rows<minimum)return {};
  cv::BFMatcher matcher(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> pairs;
  std::vector<cv::DMatch> back;
  matcher.knnMatch(frame.descriptors,map_descriptors,pairs,2);
  matcher.match(map_descriptors,frame.descriptors,back);
  std::vector<cv::Point3d> objects;
  std::vector<cv::Point2d> rays;
  std::vector<Eigen::Vector2d> pixels;
  for(const auto& pair:pairs) {
    if(pair.size()!=2 || pair[0].distance>=.75*pair[1].distance)continue;
    const auto& m=pair[0];
    if(back[m.trainIdx].trainIdx!=m.queryIdx)continue;
    const auto pt=frame.keypoints[m.queryIdx].pt;
    const Eigen::Vector2d pixel(pt.x,pt.y);
    const Vec ray=camera.ray(pixel);
    if(!ray.allFinite() || ray.z()<1e-4)continue;
    const auto& X=positions[m.trainIdx];
    objects.emplace_back(X.x(),X.y(),X.z());rays.emplace_back(ray.x()/ray.z(),ray.y()/ray.z());
    pixels.push_back(pixel);
  }
  if(objects.size()<minimum)return {};
  cv::Mat r,t,R;
  std::vector<int> inliers;
  if(!cv::solvePnPRansac(objects,rays,cv::Mat::eye(3,3,CV_64F),cv::noArray(),r,t,false,150,
                         3./camera.focal,.999,inliers,cv::SOLVEPNP_EPNP))return {};
  cv::Rodrigues(r,R);
  Pose pose=Pose::Identity();
  for(int i=0;i<3;++i) {
    pose.translation()[i]=t.at<double>(i);
    for(int j=0;j<3;++j)pose.linear()(i,j)=R.at<double>(i,j);
  }
  if(!validTransform(pose))return {};
  std::set<int> cells;
  std::set<std::pair<int,int>> unique_pixels;
  int good=0;
  for(int k:inliers) {
    const auto& X=objects[k];const Vec q=pose*Vec(X.x,X.y,X.z);
    if(q.z()<=0 || !((camera.project(q)-pixels[k]).norm()<=3.))continue;
    // Rectifications share a sensor exposure. Do not count an ORB
    // detected in two patches as two independent reprojections.
    if(!unique_pixels.emplace(cvRound(pixels[k].x()),cvRound(pixels[k].y())).second)continue;
    ++good;cells.insert(4*int(3*pixels[k].y()/camera.height)+int(4*pixels[k].x()/camera.width));
  }
  if(good<minimum || cells.size()<6)return {};
  const Pose fit=pose.inverse()*camera.T_camera_lidar;
  const Pose corrected=fit*im.T_anchor_lidar.inverse();
  if(retrieve || consistent(fit,predicted,.30,4.*kPi/180.))return {Vote::Support,corrected};
  if(!consistent(fit,predicted,1.,12.*kPi/180.) && consistent(fit,predicted,4.,35.*kPi/180.))
    return {Vote::Conflict,corrected};
  return {};
}
// Retrieve across the whole landmark catalogue, with no pose prior. Use the
// best descriptor of each multi-view point, keeping the source viewpoint for
// a second, visibility-constrained solve around the retrieved pose.
Evidence independentVisual(const Config& cfg,const MapEvidence& map,const std::deque<QueryImage>& images,
                           double start,double end,uint64_t session,const std::atomic<bool>& cancel,
                           std::array<int64_t,2>& sources,std::vector<DirectionalComparison::ImageResult>& cache) {
  const auto& landmarks=map.landmarks;
  const auto& ids=map.observations();
  if(!cfg.cross_view_en || landmarks.size()<36 || ids.size()!=landmarks.size() || images.size()<2)return {};
  const bool verified=!map.visual_mask.empty();
  std::vector<size_t> usable;
  cv::Mat descriptors;
  if(!verified) {
    std::map<uint64_t,std::vector<size_t>> tracks;
    for(size_t i=0;i<ids.size();++i)tracks[ids[i].second].push_back(i);
    for(const auto& [key,track]:tracks) {
      const auto& first=landmarks[track.front()];
      bool baseline=false;
      for(auto i:track)
        if(ids[i].first!=ids[track.front()].first && (first.camera_position-landmarks[i].camera_position).norm()>=.10 &&
           (first.position-landmarks[i].position).norm()<=.12)baseline=true;
      if(!baseline)continue;
      for(auto i:track) {
        if((first.position-landmarks[i].position).norm()>.12)continue;
        usable.push_back(i);
        descriptors.push_back(cv::Mat(1,32,CV_8U,const_cast<uint8_t*>(landmarks[i].descriptor.data())));
      }
    }
    if(usable.size()<36)return {};
  }
  auto orb=cv::ORB::create(1200);
  if(verified)orb->setFastThreshold(10);
  std::vector<std::pair<int64_t,Pose>> anchors;
  std::vector<DirectionalComparison::ImageResult> next;
  for(auto it=images.rbegin();it!=images.rend();++it) {
    if(cancel.load())return {};
    const auto& image=*it;
    if(!usableImage(image,cfg,end,start,session) || !image.model || image.model->focal<=0 ||
       !image.model->project || !image.model->ray || !validTransform(image.T_anchor_lidar) ||
       image.pixels->cols!=image.model->width || image.pixels->rows!=image.model->height ||
       (!anchors.empty() && image.header_ns>=anchors.back().first))continue;
    // Adjacent verification tasks share most immutable images. Reuse a
    // single-image solve, never its vote or membership in a previous pair.
    const auto cached=std::find_if(cache.begin(),cache.end(),[&](const auto& item) {
      const auto& old=item.image;
      return old.session==image.session && old.header_ns==image.header_ns && old.pixels==image.pixels &&
          old.model==image.model && old.T_anchor_lidar.matrix()==image.T_anchor_lidar.matrix();
    });
    if(cached!=cache.end()) {
      next.push_back(*cached);
      if(cached->anchor)anchors.emplace_back(image.header_ns,*cached->anchor);
      continue;
    }
    next.push_back({image,std::nullopt});
    Features frame{&image};
    cv::Mat mask=image.model->mask?*image.model->mask:cv::Mat();
    if(verified) {
      if(map.visual_mask.size()!=image.pixels->size())continue;
      if(mask.empty())mask=map.visual_mask;
      else {
        cv::Mat intersection;
        cv::bitwise_and(mask,map.visual_mask,intersection);
        mask=intersection;
      }
    }
    orb->detectAndCompute(*image.pixels,mask,frame.keypoints,frame.descriptors);
    if(map.canonical_views) {
      const auto& project=image.model->project;
      const Eigen::Vector2d center=project(Vec(0.,0.,1.));
      const Eigen::Vector2d focal=project(Vec(1.,1.,1.))-center;
      visual::appendCanonical(*image.pixels,mask,focal,center,frame.keypoints,frame.descriptors);
    }
    if(frame.descriptors.rows<18)continue;
    std::vector<VisualLandmark> chosen;
    if(verified)chosen=map.retrieve(frame.descriptors);
    else {
      std::vector<cv::DMatch> matches;
      cv::BFMatcher(cv::NORM_HAMMING).match(descriptors,frame.descriptors,matches);
      std::map<uint64_t,cv::DMatch> best;
      for(const auto& m:matches) {
        const auto id=ids[usable[m.queryIdx]].second;
        auto prev=best.find(id);
        if(prev==best.end() || m.distance<prev->second.distance)best[id]=m;
      }
      for(const auto& [id,m]:best)chosen.push_back(landmarks[usable[m.queryIdx]]);
    }
    if(chosen.size()<18 || cancel.load())continue;
    auto retrieval=visualPose(frame,chosen,Pose::Identity(),true);
    if(retrieval.vote==Vote::Unknown)continue;
    auto result=visualPose(frame,chosen,retrieval.anchor,false,map.canonical_views?&map:nullptr);
    if(result.vote==Vote::Support) {
      next.back().anchor=result.anchor;
      anchors.emplace_back(image.header_ns,result.anchor);
    }
  }
  cache=std::move(next);
  // Inspect every independently supported pair in the retained window. A
  // second reliable place contradicts the first even if its frames are older.
  Evidence reference;
  for(size_t i=0;i<anchors.size();++i)for(size_t j=i+1;j<anchors.size();++j) {
    const auto& a=anchors[i];const auto& b=anchors[j];
    if(!consistent(a.second,b.second,.30,4.*kPi/180.))continue;
    if(reference.vote==Vote::Unknown) {
      reference={Vote::Support,a.second};
      sources={{b.first,a.first}};
    } else if(!consistent(reference.anchor,a.second,.30,4.*kPi/180.) ||
              !consistent(reference.anchor,b.second,.30,4.*kPi/180.)) {
      reference.vote=Vote::Conflict;
      break;
    }
  }
  return reference;
}

Vote visualVote(const std::vector<Features>& frames,const std::vector<VisualLandmark>& landmarks,const Pose& anchor) {
  Evidence reference;
  int count=0;
  for(const auto& frame:frames) {
    const auto obs=visualPose(frame,landmarks,anchor);
    if(obs.vote==Vote::Unknown)continue;
    if(!count)reference=obs;
    if(obs.vote!=reference.vote || !consistent(obs.anchor,reference.anchor,.3,4.*kPi/180.))return Vote::Unknown;
    ++count;
  }
  return count>=2 ? reference.vote : Vote::Unknown;
}
}

std::vector<VisualVote> compareVisualEvidence(const Config& cfg,const std::deque<QueryImage>& images,
    const std::vector<VisualLandmark>& landmarks,const std::vector<MatchResult>& alternatives,
    double start,double end,uint64_t session) {
  std::vector<VisualVote> votes(alternatives.size(),Vote::Unknown);
  if(!cfg.multi_hypothesis_en || landmarks.empty() || images.size()<2)return votes;
  std::vector<Features> frames;
  try {
    auto orb=cv::ORB::create(1200);
    for(const auto& image:images) {
      if(!usableImage(image,cfg,end,start,session) || !image.model || image.model->focal<=0 ||
          !image.model->project || !image.model->ray ||
          image.pixels->cols!=image.model->width || image.pixels->rows!=image.model->height)continue;
      Features f{&image};
      orb->detectAndCompute(*image.pixels,image.model->mask?*image.model->mask:cv::Mat(),f.keypoints,f.descriptors);
      if(!f.descriptors.empty())frames.push_back(std::move(f));
      start=image.stamp;
    }
    if(frames.size()>=2)
      for(size_t i=0;i<alternatives.size();++i) votes[i]=visualVote(frames,landmarks,alternatives[i].T_map_lidar);
  } catch(const cv::Exception&) {
    std::fill(votes.begin(),votes.end(),Vote::Unknown);
  }
  return votes;
}

namespace {
// Relative to the independent LiDAR trajectory only. A window of six
// separated cells over at least three azimuth sectors must have map
// predictions. Unknown coverage cannot dilute conflicts or prove uniqueness.
HeadingEvidence scoreRays(const Config& cfg,const MapEvidence& map,const Packet& packet,
                          const LocalMotion& motion,const Pose& map_anchor,const std::atomic<bool>& cancel,uint8_t* structure=nullptr) {
  HeadingEvidence result;
  const Pose sensor=map_anchor*motion.pose;
  using Cell=std::tuple<int,int,int,int,int>;
  struct Observation {bool hit=false,blocked=false;double distance=0.;Vec point=Vec::Zero();};
  std::map<Cell,Observation> cells;
  for(const auto& echo:packet.independent) {
    if(cancel.load())return {};
    const Vec delta=echo.point-echo.origin;
    const double range=delta.norm();
    if(!(range>20. && range<150.) || echo.scan_id!=packet.scan_id || echo.stamp>packet.stamp)continue;
    const int band=range<40.?0:1;
    const int sector=int(std::floor(std::atan2(delta.y(),delta.x())*36./kPi));
    const auto bin=echo.point.array().floor().cast<int>().eval();
    auto& cell=cells[{band,sector,bin.x(),bin.y(),bin.z()}];
    // Two sigma using the map resolution floor, range, angular uncertainty
    // and one revolution of uncertain translation. Cap the acceptance radius.
    const double variance=cfg.map_sigma*cfg.map_sigma+cfg.fine_resolution*cfg.fine_resolution+
        .0004+range*range*(1e-6+motion.rotation_variance)+.01*motion.velocity_variance;
    if(!std::isfinite(variance) || variance<=0.)continue;
    const double tolerance=std::clamp(2.*std::sqrt(variance),.25,.65);
    double residual;
    const auto vote=map.probe(sensor*echo.origin,sensor*echo.point,tolerance,&residual);
    auto& counts=result.bands[band];
    if(vote==RayVote::Support) {
      ++counts.point_support;
      counts.squared_residual+=residual*residual;
      counts.normalized_residual+=residual*residual/variance;
      cell.hit=true;
      cell.distance=range;cell.point=echo.point;
    } else if(vote==RayVote::Conflict) {
      ++counts.point_conflict;
      cell.blocked=true;
    } else ++counts.point_unknown;
  }
  std::set<int> sectors;
  double low=150.,high=0.;
  Vec mean=Vec::Zero();
  Eigen::Matrix3d scatter=Eigen::Matrix3d::Zero();
  for(const auto& [key,c]:cells) {
    auto& counts=result.bands[std::get<0>(key)];
    if(c.hit==c.blocked) {++counts.unknown;continue;}
    if(c.hit) {
      ++counts.support;
      const Vec offset=c.point-mean;
      mean+=offset/result.support();
      scatter.noalias()+=offset*(c.point-mean).transpose();
      sectors.insert(std::get<1>(key));
      low=std::min(low,c.distance);high=std::max(high,c.distance);
    } else ++counts.conflict;
  }
  if(structure && result.support()>=6) {
    // A tilted wall spans many sectors and ranges even at rest. Require
    // independent cells to spread beyond the map noise along the best
    // fitting plane normal, for moving and stationary views alike.
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(scatter/result.support(),Eigen::EigenvaluesOnly);
    *structure=spectrum.info()==Eigen::Success && spectrum.eigenvalues()[0]>4.*cfg.map_sigma*cfg.map_sigma;
  }
  result.sectors=int(sectors.size());
  result.depth_span=std::max(0.,high-low);
  return result;
}

using Row=DirectionalComparison::Row;
using Counts=DirectionalComparison::Counts;

// A pair can only vote using the same scan and the same local motion.
// An unknown map cell cannot remove an alternative. In particular, a
// small denominator must not give a weak observation a decisive ratio.
bool excludes(const Counts& live,const Counts& other) {
  return live.support>=6 && live.support>live.conflict &&
      other.conflict>=6 && other.ratio()<=.40 && live.ratio()-other.ratio()>=.25;
}

struct Views {
  const Row* first=nullptr;
  int count=0;
  bool separated=false,stationary=false;
  void add(const Config& cfg,const Row& row,bool deep) {
    ++count;
    if(!first) {first=&row;return;}
    const auto delta=first->pose.inverse()*row.pose;
    const double distance=delta.translation().norm(),angle=Eigen::AngleAxisd(delta.linear()).angle();
    const double rotation=cfg.stationary_rotation_deg*kPi/180.;
    separated|=distance>=cfg.motion_parallax || angle>=rotation;
    stationary|=first->still && row.still && deep &&
        distance<=cfg.stationary_translation && angle<=rotation;
  }
  bool confirmed() const {return separated || stationary;}
};

int evaluateViews(const Config& cfg,const Packet& packet,const LocalMotion& motion,
                  std::vector<DirectionalEvidence>& records,const std::vector<uint8_t>& structure,
                  std::deque<Row>& history) {
  if(records.empty())return -1;
  // Candidate extension starts a new comparison. A second use of the
  // same scan, an empty control or a time rollback cannot certify a place.
  if(!history.empty() && history.back().observations.size()!=records.size())history.clear();
  if(!history.empty() && (packet.scan_id<=history.back().scan || packet.stamp<=history.back().stamp))return -1;
  constexpr size_t max_rows=256;
  while(!history.empty() && (history.size()>=max_rows ||
        packet.stamp-history.front().stamp>cfg.match_timeout))history.pop_front();
  Row current{packet.scan_id,packet.stamp,motion.pose,!cfg.motion_query && motion.velocity.norm()<=.05,{}};
  current.observations.reserve(records.size());
  for(size_t i=0;i<records.size();++i) {
    auto& r=records[i];
    r.scans=r.views=r.strong_scans=r.excluded_places=0;
    r.reverse_excluded=false;r.first_scan=0;
    current.observations.push_back({{r.predicted.support(),r.predicted.conflict()},
        {r.opposite.support(),r.opposite.conflict()},structure[i] && r.predicted.sectors>=3,
        r.predicted.depth_span>=4.});
  }
  history.push_back(std::move(current));
  int selected=-1;
  for(size_t i=0;i<records.size();++i) {
    auto& r=records[i];
    if(r.visual==Vote::Conflict)continue;
    Views strong;
    int balance=0;
    for(const auto& row:history) {
      const auto& a=row.observations[i];
      balance+=a.predicted.support-a.predicted.conflict;
      if(a.structured && a.predicted.support>=6 && a.predicted.ratio()>=.75)
        strong.add(cfg,row,a.deep);
    }
    r.strong_scans=strong.count;
    if(!strong.count)continue;
    // Compare every rival separately, including the virtual reverse at
    // the launch pose. Require repeated, unbalanced counterevidence. A
    // symmetric pair cannot win through ordering or an early lucky scan.
    for(size_t j=0;j<records.size();++j) {
      if(i!=j && records[j].visual==Vote::Support)continue;
      Views against,contrary;
      for(const auto& row:history) {
        const auto& a=row.observations[i];
        const auto& rival=row.observations[j];
        const auto& b=i==j?a.opposite:rival.predicted;
        if(excludes(a.predicted,b)) {
          against.add(cfg,row,a.deep);
          contrary={};
        } else if(excludes(b,a.predicted)) {
          // A new independent contradiction invalidates old exclusions.
          // Unknown rows neither contradict nor interrupt a sequence.
          contrary.add(cfg,row,i==j || rival.deep);
          if(contrary.confirmed())against={};
        }
      }
      if(!against.confirmed() || contrary.count)continue;
      if(i==j)r.reverse_excluded=true;
      else ++r.excluded_places;
    }
    // Preserve the first completely decisive scan for corridor re-query
    // suppression. A partial comparison alone must not inhibit a re-query.
    const auto& live=history.back().observations[i];
    bool decisive=live.structured && live.predicted.ratio()>=.75 && excludes(live.predicted,live.opposite);
    for(size_t j=0;j<records.size() && decisive;++j)if(i!=j)
      decisive=records[j].visual!=Vote::Support && excludes(live.predicted,history.back().observations[j].predicted);
    if(decisive) {
      r.first_scan=packet.scan_id;r.first_view=motion.pose;r.scans=r.views=1;
    }
    if(!strong.confirmed() || !r.reverse_excluded || r.excluded_places+1!=int(records.size()) ||
       balance<=0 || live.predicted.support<6 || live.predicted.support<=live.predicted.conflict)continue;
    r.scans=strong.count;r.views=strong.separated?2:1;
    r.first_scan=strong.first->scan;r.first_view=strong.first->pose;
    if(selected!=-1)return -1;
    selected=int(i);
  }
  return selected;
}

}

void DirectionalComparison::compare(const Config& cfg,const PriorMapManager& map,const Packet& packet,
    const LocalMotion& motion,std::vector<MatchResult>& candidates,const std::deque<QueryImage>& images,
    double launch,uint64_t session,const std::atomic<bool>& cancel) {
  winner=winner_without_far=-1;
  if(packet.scan_id<=scan_id || !map.evidence() || !validTransform(motion.pose))return;
  scan_id=packet.scan_id;
  Evidence visual;
  std::array<int64_t,2> sources{{-1,-1}};
  try { visual=independentVisual(cfg,*map.evidence(),images,launch,packet.stamp,session,cancel,sources,image_results); }
  catch(const cv::Exception&) {visual={};}
  // The rolling image window may forget an independently verified place.
  // Keep the first anchor and any disagreement until the attempt is reset.
  if(!visual_conflict && visual.vote!=Vote::Unknown) {
    visual_sources=sources;
    if(visual.vote==Vote::Conflict ||
       (visual_anchor && !consistent(*visual_anchor,visual.anchor,.30,4.*kPi/180.)))
      visual_conflict=true;
    else if(!visual_anchor)visual_anchor=visual.anchor;
  }
  if(visual_conflict)visual.vote=Vote::Conflict;
  if(visual.vote==Vote::Support && std::none_of(candidates.begin(),candidates.end(),[&](const auto& c) {
      return consistent(c.T_map_lidar,visual.anchor,.30,4.*kPi/180.);
    })) {
    // A newly retrieved place competes on equal terms. Its visual support
    // alone cannot pass either the range test or the final two GICP fits.
    MatchResult place;
    place.T_map_lidar=visual.anchor;place.reason="multi-view image retrieval";
    candidates.push_back(place);
    // Earlier scans did not score the new candidate. Keep visual vetoes
    // for the whole attempt, including across candidate-set extensions.
    for(auto& record:evidence) {
      record.views=record.scans=0;record.first_scan=0;
    }
  }
  evidence.resize(candidates.size());
  for(size_t i=0;i<candidates.size();++i) {
    const auto& anchor=candidates[i].T_map_lidar;
    if(visual.vote==Vote::Conflict)evidence[i].visual=Vote::Conflict;
    else if(visual.vote==Vote::Support && evidence[i].visual!=Vote::Conflict) {
      if(consistent(anchor,visual.anchor,.30,4.*kPi/180.))evidence[i].visual=Vote::Support;
      else if(!consistent(anchor,visual.anchor,1.,12.*kPi/180.))evidence[i].visual=Vote::Conflict;
    }
  }
  const Eigen::AngleAxisd reverse(kPi,map.metadata().gravity.normalized());
  auto score=[&](const Packet& observation,std::vector<DirectionalEvidence>& records,std::deque<Row>& rows) {
    std::vector<uint8_t> structure(candidates.size());
    for(size_t i=0;i<candidates.size();++i) {
      if(cancel.load())return -1;
      const auto& anchor=candidates[i].T_map_lidar;
      auto counter=anchor;
      counter.linear()=reverse*anchor.linear();
      records[i].predicted=scoreRays(cfg,*map.evidence(),observation,motion,anchor,cancel,&structure[i]);
      records[i].opposite=scoreRays(cfg,*map.evidence(),observation,motion,counter,cancel);
    }
    return cancel.load()?-1:evaluateViews(cfg,observation,motion,records,structure,rows);
  };
  if(!cfg.query_record_dir.empty()) {
    // Counterfactual replay of exactly the same candidates, motion and
    // visual evidence. No held-out echo is present in the control.
    Packet control;
    control.scan_id=packet.scan_id;control.stamp=packet.stamp;
    auto replay=evidence;
    std::deque<Row> empty;
    winner_without_far=score(control,replay,empty);
  }
  winner=score(packet,evidence,history);
}

void DirectionalComparison::compareLegacy(const Config& cfg,const PriorMapManager& map,const Packet& packet,
    const LocalMotion& motion,const std::vector<MatchResult>& candidates,const std::deque<QueryImage>& images,
    double launch,uint64_t session,const std::atomic<bool>& cancel) {
  winner=-1;
  evidence.assign(candidates.size(),{});
  const auto& relative=motion.pose;
  if(consistent(last_view,relative,cfg.motion_parallax,cfg.stationary_rotation_deg*kPi/180.))return;
  last_view=relative;
  const auto votes=compareVisualEvidence(cfg,images,map.visualLandmarks(),candidates,launch,packet.stamp,session);
  KissRelocalizer matcher(cfg);
  auto prepared=matcher.prepare(packet.cloud,map);
  if(!prepared)return;
  const double angle=cfg.verify_rotation_deg*kPi/180.;
  size_t supported=0,excluded=0,index=0;
  bool needs_visual_support=false;
  for(size_t i=0;i<candidates.size();++i) {
    if(cancel.load())return;
    const auto& anchor=candidates[i].T_map_lidar;
    const Pose prediction=anchor*relative;
    const auto fit=matcher.refine(*prepared,prediction,true);
    const Vote visual=votes[i];
    // Missing coverage, a failed solve and an occlusion are all unknown. To
    // contradict a location geometrically, require successful, observable fits
    // from two views agreeing on a different common anchor.
    bool supported_fit=false,conflict=false;
    if(fit.success && validTransform(fit.T_map_lidar) && fit.overlap>=cfg.overlap_min && fit.rmse<=cfg.rmse_max) {
      supported_fit=consistent(prediction,fit.T_map_lidar,cfg.verify_translation,angle);
      if(!supported_fit && consistent(prediction,fit.T_map_lidar,4.,35.*kPi/180.)) {
        const Pose estimate=fit.T_map_lidar*relative.inverse();
        conflict=contradicted[i] && consistent(estimate,contradictions[i],cfg.verify_translation,angle);
        contradictions[i]=estimate;contradicted[i]=true;
      } else contradicted[i]=false;
    } else contradicted[i]=false;
    evidence[i].visual=visual;
    evidence[i].predicted.bands[0].support=supported_fit;
    evidence[i].predicted.bands[0].conflict=conflict;
    evidence[i].predicted.bands[0].unknown=!supported_fit && !conflict;
    if(conflict && visual!=Vote::Support)++excluded;
    else if(visual==Vote::Conflict) {++excluded;needs_visual_support=true;}
    else if(supported_fit) {++supported;index=i;}
  }
  if(supported==1 && excluded+1==candidates.size() && (!needs_visual_support || votes[index]==Vote::Support))
    winner=int(index);
}
} // namespace sa_localization
