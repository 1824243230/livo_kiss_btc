// SPDX-License-Identifier: GPL-2.0-only
#include "map_evidence.h"
#include <Eigen/Eigenvalues>
#include <openssl/evp.h>
#include <opencv2/features2d.hpp>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <unistd.h>

namespace sa_localization {
namespace {
constexpr double pitch=.25;
using Vec=Eigen::Vector3d;
void require(bool condition,const char* reason) {
  if(!condition) throw std::runtime_error(std::string("map evidence: ")+reason);
}
bool valid(const Vec& p) {return p.allFinite() && p.cwiseAbs().maxCoeff()<100000.;}
uint64_t key(const Eigen::Vector3i& p) {
  constexpr uint64_t mask=(1u<<21)-1;
  return ((p.x()&mask)<<42)|((p.y()&mask)<<21)|(p.z()&mask);
}
Eigen::Vector3i grid(const Vec& p) {return (p/pitch).array().floor().cast<int>();}
std::string binding(const Config& cfg,int version) {
  using namespace std::filesystem;
  auto dir=path(cfg.map_path).parent_path();
  std::ostringstream header;
  header<<"SALIVO/RAY/ORB/"<<version<<" "<<pitch<<" "<<cfg.frame_id<<" "<<cfg.calibration_id;
  // Summary includes the six source digests, rig, clock boundary and export inventory.
  for(const auto& f:std::vector<path>{cfg.map_path,cfg.metadata_path,cfg.map_index_path,
                                      dir/"optimized_trajectory.tum",dir/"offline_summary.yaml"})
    header<<" "<<MapEvidence::digest(f.string());
  return header.str();
}
}
std::string MapEvidence::digest(const std::string& path) {
  std::ifstream f(path,std::ios::binary);
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  require(f.good() && ctx && EVP_DigestInit_ex(ctx.get(),EVP_sha256(),nullptr)==1,"asset unavailable");
  char block[32768];
  while(f.read(block,sizeof block) || f.gcount())
    require(EVP_DigestUpdate(ctx.get(),block,f.gcount())==1,"hash update");
  unsigned char out[EVP_MAX_MD_SIZE];
  unsigned n;
  require(f.eof() && !f.bad() && EVP_DigestFinal_ex(ctx.get(),out,&n)==1,"asset read");
  std::ostringstream result;
  for(unsigned i=0;i<n;++i) result<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(out[i]);
  return result.str();
}
void MapEvidence::addView(uint64_t image,uint64_t landmark,const VisualLandmark& v) {
  require(valid(v.position) && valid(v.camera_position),"invalid view");
  if(!views_.emplace(image,landmark).second) return;
  observations_.emplace_back(image,landmark);
  landmarks.push_back(v);
}
void MapEvidence::addRay(const Vec& o,const Vec& p,uint64_t scan,uint64_t id) {
  const double d=(p-o).norm();
  require(valid(o) && valid(p) && d>0 && d<=200 && rays_.size()<5000000,"invalid ray");
  if(!scan) id=rays_.size();
  if(!sources_.emplace(scan,id).second) return;
  rays_.push_back({o.cast<float>(),p.cast<float>(),{scan,id}});
  auto mark=[&](uint32_t& first,bool& confirmed) {
    if(!first) first=rays_.size();
    else if(!confirmed && first!=rays_.size()) {
      const auto& r=rays_[first-1];
      confirmed=(r.origin.cast<double>()-o).norm()>=.1 || (r.endpoint.cast<double>()-p).norm()>=.1;
    }
  };
  auto& end=cells_[key(grid(p))];
  mark(end.hit,end.solid);
  if(d<30.) {
    rays_.back().next_near=end.near_hit;
    end.near_hit=rays_.size();
  }
  const Vec u=(p-o)/d;
  for(double t=0;t<d-2*pitch;t+=pitch*.75) {
    auto& c=cells_[key(grid(o+t*u))];
    mark(c.free,c.empty);
  }
}
bool MapEvidence::touchesSurface(const Vec& point) const {
  // Keep this proximity check independent from the evaluation holdout.
  // A long ray can traverse a near voxel and alter its free-space vote.
  // Only consult the separate endpoint slot for direct returns <30 m.
  if(!valid(point))return false;
  const auto center=grid(point);
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z) {
    auto it=cells_.find(key(center+Eigen::Vector3i(x,y,z)));
    if(it==cells_.end())continue;
    for(auto index=it->second.near_hit;index;index=rays_[index-1].next_near)
      if((rays_[index-1].endpoint.cast<double>()-point).squaredNorm()<=.20*.20)return true;
  }
  return false;
}

// Two oblique views of the same wall can have opposite optical axes. Check
// which side of a locally observed plane they occupy. This does not imply
// visibility by itself. Both z-buffer and reprojection checks still apply.
bool MapEvidence::sameSurfaceSide(const Vec& p,const Vec& origin,const Vec& observer) const {
  if(!valid(p) || !valid(origin) || !valid(observer))return false;
  const auto cell=grid(p);
  Vec mean=Vec::Zero();
  Eigen::Matrix3d scatter=Eigen::Matrix3d::Zero();
  int count=0;
  for(int x=-2;x<=2;++x)for(int y=-2;y<=2;++y)for(int z=-2;z<=2;++z) {
    const auto it=cells_.find(key(cell+Eigen::Vector3i(x,y,z)));
    if(it==cells_.end())continue;
    // One centroid per occupied cell. Dense duplicate returns, free-space
    // votes and long-range holdouts must not manufacture a local surface.
    Vec sum=Vec::Zero();
    int n=0;
    for(auto k=it->second.near_hit;k;k=rays_[k-1].next_near) {
      const Vec v=rays_[k-1].endpoint.cast<double>()-p;
      if(v.squaredNorm()<=.25) {sum+=v;++n;}
    }
    if(!n)continue;
    const Vec d=sum/n-mean;
    mean+=d/double(++count);
    scatter.noalias()+=d*(sum/n-mean).transpose();
  }
  if(count<8)return false;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> fit(scatter/count);
  if(fit.info()!=Eigen::Success)return false;
  const auto& values=fit.eigenvalues();
  if(values[1]<.01 || values[0]>.08*values[1] || values[0]>.0025)return false;
  const Vec normal=fit.eigenvectors().col(0);
  if(std::abs(normal.dot(mean))>.10)return false;
  const double a=normal.dot(origin-p-mean), b=normal.dot(observer-p-mean);
  return std::min(std::abs(a),std::abs(b))>.15 && a*b>0.;
}

RayVote MapEvidence::probe(const Vec& o,const Vec& p,double tolerance,double* residual) const {
  if(residual) *residual=std::numeric_limits<double>::infinity();
  const double d=(p-o).norm();
  if(!valid(o) || !valid(p) || !(d>0 && d<=200 && tolerance>0 && tolerance<=2)) return RayVote::Unknown;
  const Vec u=(p-o)/d;
  // A single early return occludes the endpoint but cannot by itself veto a pose.

  for(double s=0;s<d-tolerance;s+=pitch*.75) {
    auto it=cells_.find(key(grid(o+s*u)));
    if(it==cells_.end() || !it->second.hit || it->second.empty) continue;
    const auto& r=rays_[it->second.hit-1];
    const Vec v=r.endpoint.cast<double>()-o;
    if(v.dot(u)<=0 || v.dot(u)>=d-tolerance || v.cross(u).norm()>pitch) continue;
    if(it->second.solid) {
      if(residual) *residual=d-v.dot(u);
      return RayVote::Conflict;
    }
    return RayVote::Unknown;
  }
  const auto center=grid(p);
  const int n=int(std::ceil(tolerance/pitch));
  double best=std::numeric_limits<double>::infinity();
  for(int i=-n;i<=n;++i) for(int j=-n;j<=n;++j) for(int k=-n;k<=n;++k) {
    auto it=cells_.find(key(center+Eigen::Vector3i(i,j,k)));
    if(it!=cells_.end() && it->second.hit && !it->second.empty)
      best=std::min(best,(rays_[it->second.hit-1].endpoint.cast<double>()-p).norm());
  }
  if(residual) *residual=best;
  if(best<=tolerance) return RayVote::Support;
  auto cell=cells_.find(key(center));
  if(cell!=cells_.end() && cell->second.empty && !cell->second.hit && best>tolerance)
    return RayVote::Conflict;
  return RayVote::Unknown;
}

namespace {
// A word match only shortlists a neighbourhood. The full ORB ratio and
// reciprocal test, PnP, visibility and two-image checks still run afterwards.
uint32_t word(const uint8_t* p,unsigned k) {
  return (k<<16) | (unsigned(p[k])<<8) | p[k+16];
}
int distance(const uint8_t* a,const uint8_t* b) {
  int value=0;
  for(size_t i=0;i<32;i+=8) {
    uint64_t x,y;
    std::memcpy(&x,a+i,8);
    std::memcpy(&y,b+i,8);
    value+=__builtin_popcountll(x^y);
  }
  return value;
}
}

void MapEvidence::indexViews() {
  require(landmarks.size()%2==0,"missing stereo observation");
  for(size_t i=0;i<landmarks.size();i+=2) {
    const auto& a=landmarks[i];
    const auto& b=landmarks[i+1];
    require(observations_[i].first!=observations_[i+1].first &&
            observations_[i].second==i/2 && observations_[i+1].second==i/2 &&
            (a.position-b.position).norm()<=1.e-8 &&
            (a.camera_position-b.camera_position).norm()>=.10 &&
            distance(a.descriptor.data(),b.descriptor.data())<=64,"inconsistent stereo pair");
    for(size_t j=i;j<i+2;++j)for(unsigned k=0;k<16;++k)
      words_[word(landmarks[j].descriptor.data(),k)].push_back(j);
  }
}

std::vector<VisualLandmark> MapEvidence::retrieve(const cv::Mat& descriptors) const {
  if(descriptors.cols!=32 || descriptors.type()!=CV_8UC1 || words_.empty())return {};
  // One vote per query pixel. Ignore common words so a repetitive image
  // cannot force a linear scan through the complete map.
  std::map<uint64_t,std::pair<size_t,size_t>> votes;
  std::vector<bool> cross_place_tie(descriptors.rows,false);
  for(int i=0;i<descriptors.rows;++i) {
    const uint8_t* d=descriptors.ptr<uint8_t>(i);
    int best=65;
    size_t winner=0;
    bool ambiguous=false;
    for(unsigned k=0;k<16;++k) {
      auto it=words_.find(word(d,k));
      if(it==words_.end() || it->second.size()>64)continue;
      for(auto j:it->second) {
        int h=distance(d,landmarks[j].descriptor.data());
        if(h<best) {best=h;winner=j;ambiguous=false;}
        else if(h==best && best<=64 && j/2!=winner/2 &&
                (landmarks[j].camera_position-landmarks[winner].camera_position).squaredNorm()>4.*4.)
          ambiguous=true;
      }
    }
    if(ambiguous)cross_place_tie[i]=true;
    if(best>64 || ambiguous)continue;
    auto& vote=votes[observations_[winner].first];
    ++vote.first;
    vote.second=winner;
  }
  const auto top=std::max_element(votes.begin(),votes.end(),[](const auto& x,const auto& y) {
    return x.second.first<y.second.first;
  });
  if(top==votes.end() || top->second.first<3)return {};
  const Vec center=landmarks[top->second.second].camera_position;
  for(const auto& [id,other]:votes)
    if(other.first==top->second.first &&
       (landmarks[other.second].camera_position-center).squaredNorm()>4.*4.)return {};
  // Shortlist at most 320 tracks, ordered by the nearer source camera.
  std::vector<std::pair<double,size_t>> local;
  for(size_t i=0;i<landmarks.size();i+=2) {
    const double d=std::min((landmarks[i].camera_position-center).squaredNorm(),
                            (landmarks[i+1].camera_position-center).squaredNorm());
    if(d<=4.*4.)local.emplace_back(d,i);
  }
  const auto count=std::min<size_t>(local.size(),320);
  if(count<18)return {};
  std::partial_sort(local.begin(),local.begin()+count,local.end());
  cv::Mat selected(2*count,32,CV_8UC1);
  for(size_t i=0;i<2*count;++i)
    std::memcpy(selected.ptr(i),landmarks[local[i/2].second+i%2].descriptor.data(),32);
  std::vector<cv::DMatch> matches;
  cv::BFMatcher(cv::NORM_HAMMING).match(selected,descriptors,matches);
  std::vector<VisualLandmark> result;
  for(size_t i=0;i<count;++i) {
    const size_t which=matches[2*i].distance>matches[2*i+1].distance;
    // A reciprocal PnP match must use this same nearest query feature.
    // Localizing the search must not turn a cross-place tie into an inlier.
    if(cross_place_tie[matches[2*i+which].trainIdx])continue;
    result.push_back(landmarks[local[i].second+which]);
  }
  return result;
}

void MapEvidence::save(const Config& cfg,const std::string& path) const {
  require(!rays_.empty() && observations_.size()==landmarks.size(),"missing source");
  const bool verified=!visual_mask.empty();
  if(verified)require(visual_mask.type()==CV_8UC1 && visual_mask.isContinuous() &&
                      visual_mask.cols<=8192 && visual_mask.rows<=8192,"invalid visual mask");
  require(!canonical_views || verified,"missing canonical mask");
  const auto header=binding(cfg,canonical_views?3:(verified?2:1));
  const auto tmp=path+".staging-"+std::to_string(getpid());
  require(!std::filesystem::exists(tmp),"staging exists");
  try {
    std::ofstream out(tmp,std::ios::binary);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<header<<"\n";
    auto put=[&](const auto* v,size_t n=1){out.write(reinterpret_cast<const char*>(v),n*sizeof(*v));};
    const uint64_t counts[]={rays_.size(),landmarks.size()};
    put(counts,2);
    if(verified) {
      const uint32_t shape[]={uint32_t(visual_mask.rows),uint32_t(visual_mask.cols)};
      put(shape,2);
      put(visual_mask.data,visual_mask.total());
    }
    for(const auto& r:rays_) {
      put(&r.source.first);put(&r.source.second);
      put(r.origin.data(),3);put(r.endpoint.data(),3);
    }
    for(size_t i=0;i<landmarks.size();++i) {
      const auto& l=landmarks[i];
      put(&observations_[i].first);put(&observations_[i].second);
      put(l.position.data(),3);put(l.camera_position.data(),3);put(l.descriptor.data(),32);
    }
    out.close();
    std::filesystem::create_hard_link(tmp,path);
    std::filesystem::remove(tmp);
  } catch(...) {std::filesystem::remove(tmp);throw;}
}
std::shared_ptr<const MapEvidence> MapEvidence::load(const Config& cfg) {
  require(!cfg.evidence_path.empty() && !cfg.map_index_path.empty() &&
          digest(cfg.evidence_path)==cfg.evidence_sha256,"missing or mismatched SHA-256");
  std::ifstream in(cfg.evidence_path,std::ios::binary);
  in.exceptions(std::ios::badbit|std::ios::failbit);
  std::string line;
  std::getline(in,line);
  const bool canonical=line.rfind("SALIVO/RAY/ORB/3 ",0)==0;
  const bool verified=canonical || line.rfind("SALIVO/RAY/ORB/2 ",0)==0;
  require(line==binding(cfg,canonical?3:(verified?2:1)),"wrong map, trajectory, calibration, source or index");
  auto get=[&](auto* v,size_t n=1){in.read(reinterpret_cast<char*>(v),n*sizeof(*v));};
  uint64_t nr,nv,source,id;
  get(&nr);get(&nv);
  uint32_t shape[2]={};
  if(verified) {
    get(shape,2);
    require(shape[0] && shape[0]<=8192 && shape[1] && shape[1]<=8192,"invalid visual mask");
  }
  const size_t mask_bytes=verified?8+size_t(shape[0])*shape[1]:0;
  require(nr && nr<=5000000 && nv<=1000000 &&
          std::filesystem::file_size(cfg.evidence_path)==line.size()+1+16+40*nr+96*nv+mask_bytes,"invalid length");
  auto map=std::make_shared<MapEvidence>();
  map->canonical_views=canonical;
  if(verified) {
    map->visual_mask.create(shape[0],shape[1],CV_8UC1);
    get(map->visual_mask.data,map->visual_mask.total());
  }
  map->rays_.reserve(nr);
  for(uint64_t i=0;i<nr;++i) {
    Eigen::Vector3f o,p;
    get(&source);get(&id);get(o.data(),3);get(p.data(),3);
    require(source>0,"missing scan id");
    map->addRay(o.cast<double>(),p.cast<double>(),source,id);
  }
  for(uint64_t i=0;i<nv;++i) {
    VisualLandmark l;
    get(&source);get(&id);
    get(l.position.data(),3);get(l.camera_position.data(),3);get(l.descriptor.data(),32);
    map->addView(source,id,l);
  }
  require(nr==map->size() && nv==map->landmarks.size(),"duplicate source");
  if(verified)map->indexViews();
  return map;
}
} // namespace sa_localization
