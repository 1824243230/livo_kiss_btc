// SPDX-License-Identifier: GPL-2.0-only
// Derive an immutable retrieval index solely from the frozen outbound bundle.
#include "offline_export.h"
#include "offline_clock.h"
#include "localization.h"
#include "map_evidence.h"
#include "verified_visual.h"
#include <opencv2/features2d.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <sstream>
#include <iostream>

using namespace sa_offline;
namespace {
std::vector<sa_localization::VisualLandmark> landmarks(const Recording& r,const Path& dir) {
  std::ifstream keys(dir/"keyframes.csv"), tracks(dir/"tracks.csv");
  std::string line;
  std::map<Time,Vec3> centers;
  std::getline(keys,line);
  while(std::getline(keys,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream input(line);
    Time t; Vec3 p; Quat q;
    if(!(input>>t>>p.x()>>p.y()>>p.z()>>q.x()>>q.y()>>q.z()>>q.w()))
      throw std::runtime_error("malformed offline keyframe");
    centers[t]=p+q*r.rig.camera_imu.inverse().translation();
  }
  struct Sample {cv::Point2f pixel;Vec3 world;};
  std::map<Time,std::vector<Sample>> samples;
  std::getline(tracks,line);
  while(std::getline(tracks,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream input(line);
    Time id,t,k;
    Sample s;
    if(!(input>>id>>t>>k>>s.pixel.x>>s.pixel.y>>s.world.x()>>s.world.y()>>s.world.z()) ||
       !centers.count(k)) throw std::runtime_error("invalid image landmark index");
    samples[imageKeyframe(r.frames,t,k)].push_back(s);
  }
  auto orb=cv::ORB::create(900);
  std::vector<sa_localization::VisualLandmark> result;
  cv::Mat mask(r.rig.height,r.rig.width,CV_8UC1,const_cast<uint8_t*>(r.mask.data()));
  for(size_t i=0;i<r.frames.size();++i) {
    Time t=r.frames[i].stamp;
    const auto it=samples.find(t);
    if(it==samples.end() || !r.frames[i].admitted) continue;
    cv::Mat gray(r.rig.height,r.rig.width,CV_8UC1,const_cast<uint8_t*>(r.gray.at(i).data()));
    std::vector<cv::KeyPoint> features;
    cv::Mat descriptors;
    orb->detectAndCompute(gray,mask,features,descriptors);
    for(const auto& s:it->second) {
      int best=-1;
      double distance=3.;
      for(size_t j=0;j<features.size();++j) {
        const double error=cv::norm(features[j].pt-s.pixel);
        if(error<distance) { distance=error; best=static_cast<int>(j); }
      }
      if(best<0) continue;
      sa_localization::VisualLandmark l;
      l.position=s.world;
      l.camera_position=centers.at(t);
      std::copy_n(descriptors.ptr<uint8_t>(best),l.descriptor.size(),l.descriptor.begin());
      result.push_back(l);
    }
  }
  return result;
}

// The original v1 index stays byte-compatible. Verified evidence uses
// descriptors of the triangulated keypoints, never a nearby LK track.
void verifiedViews(const Recording& r,const Path& dir,sa_localization::MapEvidence& evidence) {
  using namespace sa_localization::visual;
  const auto& rig=r.rig;
  cv::Mat mask(rig.height,rig.width,CV_8UC1,const_cast<uint8_t*>(r.mask.data()));
  OcclusionMask occlusion(mask);
  struct Image {
    Time header;
    Camera camera;
    cv::Mat pixels;
  };
  std::vector<Image> images;
  auto sample=cv::ORB::create(1200);
  for(const auto& key:readKeyframes(dir)) {
    auto it=std::lower_bound(r.frames.begin(),r.frames.end(),key.stamp,
                             [](const State& a,Time t){return a.stamp<t;});
    if(it==r.frames.end() || it->stamp!=key.stamp)throw std::runtime_error("unbound keyframe");
    if(!it->admitted)continue;
    const auto& gray=r.gray.at(it-r.frames.begin());
    cv::Mat pixels(rig.height,rig.width,CV_8UC1,const_cast<uint8_t*>(gray.data()));
    Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
    pose.translation()=key.p;
    pose.linear()=key.q.toRotationMatrix();
    Camera camera{pose*rig.camera_imu.inverse(),{rig.fx,rig.fy},{rig.cx,rig.cy}};
    images.push_back({it->header,camera,pixels});
    if(!occlusion.sample(camera.world_camera.translation()))continue;
    std::vector<cv::KeyPoint> points;
    sample->detect(pixels,points,mask);
    occlusion.record(points);
  }
  evidence.visual_mask=occlusion.mask();
  evidence.canonical_views=true;
  auto orb=cv::ORB::create(1200);
  orb->setFastThreshold(10);
  cv::BFMatcher matcher(cv::NORM_HAMMING);
  struct View {
    const Image* image;
    std::vector<cv::KeyPoint> points;
    cv::Mat descriptors;
    std::set<std::pair<int,int>> used;
    std::set<std::array<int,3>> cells;
  };
  std::deque<View> previous;
  size_t pairs=0,geometry=0,supported=0,canonical=0;
  for(const auto& image:images) {
    View b{&image};
    orb->detectAndCompute(image.pixels,evidence.visual_mask,b.points,b.descriptors);
    appendCanonical(image.pixels,evidence.visual_mask,image.camera.focal,image.camera.principal,b.points,b.descriptors);
    if(b.points.size()<2)continue;
    const Vec3 center=image.camera.world_camera.translation();
    while(!previous.empty() && image.header-previous.front().image->header>2000000000LL)
      previous.pop_front();
    visitBaselines(previous,center,
        [](const View& view){return view.image->camera.world_camera.translation().eval();},
        [&](View& a) {
      const Vec3 origin=a.image->camera.world_camera.translation();
      std::vector<std::vector<cv::DMatch>> matches;
      std::vector<cv::DMatch> back;
      matcher.knnMatch(a.descriptors,b.descriptors,matches,2);
      matcher.match(b.descriptors,a.descriptors,back);
      for(const auto& row:matches) {
        if(row.size()!=2 || row[0].distance>64 || row[0].distance>=.75*row[1].distance)continue;
        const auto i=row[0].queryIdx,j=row[0].trainIdx;
        auto pixel=[](const cv::Point2f& p){return std::make_pair(cvRound(p.x),cvRound(p.y));};
        const auto pa=pixel(a.points[i].pt),pb=pixel(b.points[j].pt);
        if(back[j].trainIdx!=i || a.used.count(pa) || b.used.count(pb))continue;
        ++pairs;
        Vec3 point;
        if(!triangulate(a.image->camera,a.points[i].pt,image.camera,b.points[j].pt,point))continue;
        ++geometry;
        const auto bin=(point/.12).array().floor().cast<int>().eval();
        const std::array<int,3> cell={bin.x(),bin.y(),bin.z()};
        if(a.cells.count(cell) || b.cells.count(cell) || !evidence.touchesSurface(point))continue;
        sa_localization::VisualLandmark l;
        l.position=point;
        l.camera_position=origin;
        std::copy_n(a.descriptors.ptr<uint8_t>(i),32,l.descriptor.begin());
        evidence.addView(a.image->header,supported,l);
        l.camera_position=center;
        std::copy_n(b.descriptors.ptr<uint8_t>(j),32,l.descriptor.begin());
        evidence.addView(image.header,supported,l);
        a.used.insert(pa);b.used.insert(pb);
        a.cells.insert(cell);b.cells.insert(cell);
        canonical+=a.points[i].class_id>=0 || b.points[j].class_id>=0;
        ++supported;
      }
    });
    previous.push_back(std::move(b));
  }
  std::cout<<"outbound_masked_pixels="<<cv::countNonZero(mask!=evidence.visual_mask)
           <<" reciprocal="<<pairs<<" triangulated="<<geometry<<" supported="<<supported<<" canonical="<<canonical<<"\n";
}

void rays(const Recording& r,const Path& dir,sa_localization::MapEvidence& evidence) {
  // Rebuild the exported IMU curve, including bias, velocity and initialization
  // scale. Only direct, admitted measurements can assert free space.
  const auto states=readKeyframes(dir);
  const Curve curve(states,r.imu,r.rig.gravity);
  const Bounds bounds{states.front().stamp,states.back().stamp,r.input.stop};
  for(const auto& scan:r.scans) for(size_t i=0;i<scan.points.size();++i) {
    const auto& sample=scan.points[i];
    const Time t=scan.stamp+sample.offset;
    const double d=sample.xyz.cast<double>().norm();
    if(!(d>r.rig.blind && d<r.rig.max_range) || !std::isfinite(sample.intensity) ||
       !bounds.usable(t) || (d<=20 && i%32)) continue;
    auto owner=pointOwner(r.frames,t);
    if(owner==r.frames.end() || !owner->admitted) continue;
    const auto pose=curve.at(t);
    const Vec3 o=pose.p+pose.q*r.rig.imu_lidar.translation();
    const Vec3 p=pose.p+pose.q*(r.rig.imu_lidar*sample.xyz.cast<double>());
    evidence.addRay(o,p,scan.stamp,i);
  }
}
}

int main(int argc,char** argv) try {
  const bool extra=argc==6 && std::string(argv[4])=="--evidence";
  if(argc!=4 && !extra) throw std::invalid_argument("build_map_index MANIFEST MAPPING NEW_INDEX [--evidence NEW_FILE]");
  if(extra && std::filesystem::exists(argv[5])) throw std::invalid_argument("evidence exists");
  const Path dir=argv[2];
  const auto m=manifest(argv[1]);
  verify(dir);
  auto meta=YAML::LoadFile((dir/"offline_summary.yaml").string());
  if(meta["stop_ns"].as<Time>()!=m.stop || meta["calibration_id"].as<std::string>()!=m.calibration)
    throw std::runtime_error("index boundary or calibration mismatch");
  for(const auto& [name,sha]:m.hashes)
    if(meta["input_sha256"][name].as<std::string>()!=sha)
      throw std::runtime_error("wrong source bundle: "+name);
  cv::setNumThreads(2);
  Profile settings;
  if(meta["variant"] && meta["variant"].as<std::string>()!="C0")
    settings={meta["variant"].as<std::string>(),meta["profile_sha256"].as<std::string>()};
  const auto recording=readRecording(m,settings);
  sa_localization::MapEvidence evidence;
  const auto assets=landmarks(recording,dir);
  sa_localization::Config cfg;
  cfg.enabled=true; cfg.multi_hypothesis_en=true;
  cfg.calibration_id=m.calibration;
  cfg.map_path=(dir/"optimized_map.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  auto map=sa_localization::PriorMapManager::load(cfg);
  map->writeIndex(argv[3],assets);
  cfg.map_index_path=argv[3];
  auto check=sa_localization::PriorMapManager::load(cfg);
  if(check->visualLandmarks().size()!=assets.size()) throw std::runtime_error("index reload");
  if(extra) {
    cfg.evidence_path=argv[5];
    rays(recording,dir,evidence);
    verifiedViews(recording,dir,evidence);
    evidence.save(cfg,cfg.evidence_path);
    cfg.evidence_sha256=sha256(cfg.evidence_path);
    const auto loaded=sa_localization::MapEvidence::load(cfg);
    if(loaded->size()!=evidence.size() || loaded->observations()!=evidence.observations() ||
       cv::countNonZero(loaded->visual_mask!=evidence.visual_mask))
      throw std::runtime_error("evidence reload");
    std::cout<<"rays="<<loaded->size()<<" views="<<loaded->landmarks.size()
             <<" evidence_sha256="<<cfg.evidence_sha256<<"\n";
  }
  std::cout<<"visual_landmarks="<<assets.size()<<" tiles="<<check->tiles().size()<<"\n";
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<"\n";
  return 1;
}
