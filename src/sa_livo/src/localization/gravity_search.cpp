// SPDX-License-Identifier: GPL-2.0-only
#include "ncd_search_trace.h"
#include <kiss_matcher/KISSMatcher.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigenvalues>
#include <tbb/global_control.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>

namespace sa_localization {
namespace {
using Vec = Eigen::Vector3d;
using XY = Eigen::Vector2d;
using LevelCloud = std::vector<Vec>;
// Two-degree yaw bins and a conservative cap on the number of distinct
// hypotheses. Exceeding the cap invalidates the search, even if a seed fits.
constexpr int kAngles = 180;
constexpr int kPeaks = 12;
constexpr double kKeep = .91;

struct Peak {
  double score, yaw;
  XY xy;
  bool regional=false;
};

struct Column {
  XY point, normal;
  double weight=1.;
};

// Cluster vertical planes in horizontal cells. Do not confuse a cell containing
// both floor and ceiling returns with a wall. Keep normals for orientation voting.
struct Projection {
  double step;
  XY origin;
  int width,height;
  std::vector<Column> walls;
  cv::Mat1f low;
  // The optional directional search counts each projected cell at most once.
  // Keep heights from horizontal patches separate from sampled wall edges.
  cv::Mat1i wall_index;
  cv::Mat1f horizontal;
  std::vector<cv::Point> horizontal_cells;
  Projection(const LevelCloud& pts,double resolution,XY start,int w,int h,bool query,bool directional,int threads)
      :step(resolution),origin(start),width(w),height(h),low(h,w,std::numeric_limits<float>::infinity()) {
    if(directional) {
      wall_index=cv::Mat1i(h,w,-1);
      horizontal=cv::Mat1f(h,w,std::numeric_limits<float>::infinity());
    }
    Cloud::Ptr cloud(new Cloud);
    cloud->reserve(pts.size());
    for (const auto& p:pts) {
      cloud->push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
      auto cell=pixel(p.head<2>());
      low(cell)=std::min(low(cell),float(p.z()));
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);
    cv::Mat1b used(h,w,uchar(0));
    Eigen::Matrix2d moment=Eigen::Matrix2d::Zero();
    XY mean=XY::Zero();
    auto estimate=[&](size_t i,std::vector<int>& indices,std::vector<float>& distances)->Vec {
      if(tree.nearestKSearch((*cloud)[i],12,indices,distances)!=12)return Vec::Zero();
      Vec center=Vec::Zero();
      for (int j:indices) center+=pts[j];
      center/=indices.size();
      Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
      for (int j:indices) {
        const Vec d=pts[j]-center;
        cov.noalias()+=d*d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
      if (eig.info()!=Eigen::Success || eig.eigenvalues()[1]<.01 ||
          eig.eigenvalues()[0]>.25*eig.eigenvalues()[1]) return Vec::Zero();
      return eig.eigenvectors().col(0);
    };
    // Every directional map point is used to test both horizontal and
    // vertical support. Fit the independent neighbourhoods in parallel,
    // then reduce in input order to preserve the first wall in each cell.
    std::vector<Vec> normals;
    if(directional && !query && threads>1) {
      normals.resize(pts.size());
#pragma omp parallel num_threads(threads)
      {
        std::vector<int> indices;
        std::vector<float> distances;
#pragma omp for schedule(static)
        for(size_t i=0;i<pts.size();++i)normals[i]=estimate(i,indices,distances);
      }
    }
    std::vector<int> indices;
    std::vector<float> distances;
    for(size_t i=0;i<pts.size();++i) {
      const auto cell=pixel(pts[i].head<2>());
      if(!directional && used(cell))continue;
      const Vec normal=normals.empty()?estimate(i,indices,distances):normals[i];
      if(normal.isZero(0.))continue;
      if(directional && std::abs(normal.z())>.93) {
        if(!std::isfinite(horizontal(cell))) horizontal_cells.push_back(cell);
        horizontal(cell)=std::min(horizontal(cell),float(pts[i].z()));
      }
      if (used(cell) || std::abs(normal.z())>.45) continue;
      used(cell)=1;
      XY point=pts[i].head<2>();
      if(directional)wall_index(cell)=int(walls.size());
      walls.push_back({point,normal.head<2>().normalized()});
      mean+=point;
      moment.noalias()+=point*point.transpose();
    }
    if (!query || walls.empty()) return;
    moment-=mean*mean.transpose()/double(walls.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> axes(moment);
    // In long straight passages, an end wall is more discriminative than
    // additional points on either parallel side. A junction needs no reweighting.
    if (axes.info()==Eigen::Success && axes.eigenvalues()[0]<.1*axes.eigenvalues()[1])
      for (auto& wall:walls) {
        double d=wall.normal.dot(axes.eigenvectors().col(1));
        wall.weight+=30.*d*d*d*d*d*d;
      }
  }
  XY point(cv::Point p) const {return origin + step*XY(p.x,p.y);}
  cv::Point pixel(const XY& p) const {
    return {cvRound((p.x()-origin.x())/step),cvRound((p.y()-origin.y())/step)};
  }
  const Column* nearestWall(const XY& estimate,const XY& normal) const {
    double best=4*step*step;
    const Column* result=nullptr;
    auto consider=[&](const Column& c) {
      const double d=(c.point-estimate).squaredNorm();
      if(d<best && std::abs(normal.dot(c.normal))>.93) {best=d;result=&c;}
    };
    if(wall_index.empty()) {
      for(const auto& c:walls)consider(c);
    } else {
      const auto p=pixel(estimate);
      for(int y=std::max(0,p.y-2);y<=std::min(height-1,p.y+2);++y)
        for(int x=std::max(0,p.x-2);x<=std::min(width-1,p.x+2);++x)
          if(wall_index(y,x)>=0)consider(walls[wall_index(y,x)]);
    }
    return result;
  }
};

// A raw Hough peak can be inflated by many target cells around one observed
// corner. Score the fraction of independently supported query columns too.
// This is a second route to a KISS seed, never an acceptance criterion.
double wallCoverage(const Projection& q,const Projection& m,const Peak& p) {
  const Eigen::Rotation2Dd rot(p.yaw);
  double covered=0.;
  for(const auto& c:q.walls) {
    const XY xy=rot*c.point+p.xy;
    const auto* match=m.nearestWall(xy,rot*c.normal);
    if(match) covered+=1.-(match->point-xy).squaredNorm()/(4*m.step*m.step);
  }
  return covered/q.walls.size();
}

std::vector<Peak> correlate(const Projection& q,const Projection& m,int threads,
                            const XY& lo,const XY& hi,double radius,double overlap,
                            size_t peak_budget,
                            const std::function<bool()>& expired) {
  const bool directional=!m.wall_index.empty();
  std::vector<std::vector<Peak>> bins(kAngles);
#pragma omp parallel for num_threads(threads) schedule(dynamic)
  for (int i=0;i<kAngles;++i) {
    if (expired()) continue;
    const double yaw=i*2*kPi/kAngles;
    const Eigen::Rotation2Dd rotate(yaw);
    cv::Mat1f score(m.height,m.width,0.f);
    for (const auto& local:q.walls) {
      const XY pt=rotate*local.point;
      const XY normal=rotate*local.normal;
      for (const auto& global:m.walls) {
        if (std::abs(normal.dot(global.normal))<.93) continue;
        // Padding includes the full rotation radius, for every translation.
        score(m.pixel(global.point-pt))+=float(local.weight);
      }
    }
    cv::GaussianBlur(score,score,{5,5},.85);
    for (size_t j=0;j<=peak_budget && !expired();++j) {
      double value;
      cv::Point location;
      cv::minMaxLoc(score,nullptr,&value,nullptr,&location);
      if (value<=0. || (j && (!directional || j>kPeaks) && value < kKeep*bins[i][0].score)) break;
      bins[i].push_back({value,yaw,m.point(location)});
      cv::circle(score,location,int(2./m.step),cv::Scalar(0),-1);
    }
  }
  std::vector<Peak> all,peaks;
  for (const auto& bin:bins) all.insert(all.end(),bin.begin(),bin.end());
  const auto stronger=[](const Peak& a,const Peak& b){return a.score>b.score;};
  const auto covered=[&](const Peak& p) {
    return std::any_of(peaks.begin(),peaks.end(),[&](const Peak& other) {
      return (other.xy-p.xy).norm()<2. && std::cos(other.yaw-p.yaw)>.97;
    });
  };
  std::stable_sort(all.begin(),all.end(),stronger);
  for(const auto& p:all) {
    if(p.score<kKeep*all.front().score)break;
    if(covered(p))continue;
    peaks.push_back(p);
    if(peaks.size()>peak_budget || expired())break;
  }
  // Strong peaks remain mandatory, including the overflow sentinel. Use
  // only spare slots for one additional coverage maximum per spatial region.
  // Partition the map before ranking. Additional seeds never replace the
  // complete multiscale spatial search or change its acceptance criteria.
  if(directional && peaks.size()<kPeaks) {
    const int slots=kPeaks-int(peaks.size());
    const XY span=(hi-lo).cwiseMax(m.step);
    Eigen::Vector2i regions(1,1);
    for(;;) {
      Eigen::Index axis;
      const double width=span.cwiseQuotient(regions.cast<double>()).maxCoeff(&axis);
      if(width<=2*radius || (regions[axis]+1)*regions[1-axis]>slots)break;
      ++regions[axis];
    }
#pragma omp parallel for num_threads(threads) schedule(dynamic)
    for(size_t i=0;i<all.size();++i)
      if(!expired())all[i].score=wallCoverage(q,m,all[i]);
    std::stable_sort(all.begin(),all.end(),stronger);
    std::vector<bool> selected(regions.prod(),false);
    for(auto p:all) {
      if(p.score<overlap)break;
      if(covered(p))continue;
      const Eigen::Vector2i cell=((p.xy-lo).cwiseQuotient(span).cwiseProduct(regions.cast<double>()))
          .cast<int>().cwiseMax(0).cwiseMin(regions-Eigen::Vector2i::Ones());
      const int id=cell.x()+regions.x()*cell.y();
      if(selected[id])continue;
      selected[id]=true;
      p.regional=true;
      peaks.push_back(p);
    }
  }
  return peaks;
}

// An extruded corridor has many nearly equivalent wall overlaps. Retain the
// *ordered*, signed deviations of each wall instead of pooling them into one
// vote per column. This descriptor can only nominate KISS correspondences.
struct WallProfile {
  static constexpr int half=120, count=half*2+1;
  static constexpr double pitch=.20;
  XY origin,axis;
  double width=0.;
  struct Bin {double value=0.; bool valid=false;};
  std::array<Bin,count> sides[2];
  XY normal() const {return {-axis.y(),axis.x()};}
  bool build(const LevelCloud& cloud,XY centre,XY direction,double expected) {
    axis=direction;
    origin=centre;
    std::vector<XY> points;
    std::vector<double> values;
    // The coarser estimate from the wall normals may be a few degrees off.
    // Estimate a common yaw and two independent intercepts in a short window.
    for(const auto& v:cloud) {
      const XY p=v.head<2>()-centre;
      const double y=p.dot(normal()),x=p.dot(axis);
      if(std::abs(x)>half*pitch+1 || (expected>0 && std::abs(y)>1.5*expected))continue;
      points.emplace_back(x,y);
      if(std::abs(x)<9.)values.push_back(y);
    }
    if(values.size()<120)return false;
    std::sort(values.begin(),values.end());
    double left=values[values.size()/10],right=values[values.size()*9/10];
    double slope=0.;
    for(int pass=0;pass<4;++pass) {
      const double gate=pass==0?.45:(pass==1?.25:.15);
      struct Fit {double n=0,x=0,y=0,xx=0,xy=0;} side[2];
      for(auto p:points) {
        const double x=p.x(),y=p.y(),h=y-slope*x;
        if(std::abs(x)>(pass?16.:9.))continue;
        const bool positive=h>(left+right)/2.;
        if(std::abs(h-(positive?right:left))>gate)continue;
        auto& a=side[positive];
        a.n++;a.x+=x;a.y+=y;a.xx+=x*x;a.xy+=x*y;
      }
      double xx=0.,xy=0.;
      for(const auto& a:side) {
        if(a.n<30 || a.xx-a.x*a.x/a.n<4.*a.n)return false;
        xx+=a.xx-a.x*a.x/a.n;xy+=a.xy-a.x*a.y/a.n;
      }
      slope=xy/xx;
      left=(side[0].y-slope*side[0].x)/side[0].n;
      right=(side[1].y-slope*side[1].x)/side[1].n;
    }
    const double scale=std::hypot(1.,slope);
    width=(right-left)/scale;
    if(width<1. || width>8. || (expected>0. && std::abs(width-expected)>.35))return false;
    const double mid=(left+right)/2.;
    origin+=normal()*mid;
    axis=(axis+slope*normal())/scale;
    std::vector<double> offsets[2][count];
    for(auto p:points) {
      const double y=(p.y()-mid-slope*p.x())/scale;
      double deviation=std::abs(y)-.5*width;
      if(std::abs(deviation)>.25)continue;
      const int k=half+int(std::round((p.x()+slope*(p.y()-mid))/(scale*pitch)));
      if(k>=0 && k<count)offsets[y>0][k].push_back(deviation);
    }
    for(int side=0;side<2;++side) {
      std::array<Bin,count> raw{};
      for(int k=0;k<count;++k) {
        auto& v=offsets[side][k];
        if(v.size()<3)continue;
        std::sort(v.begin(),v.end());
        raw[k]={v[v.size()/2],true};
      }
      // Remove slow curvature and width drift. Missing wall cells are
      // unknown, including at the ends of a partial observation.
      for(int k=0;k<count;++k)if(raw[k].valid) {
        double sum=0.;int n=0;
        for(int j=std::max(0,k-10);j<=std::min(count-1,k+10);++j)
          if(raw[j].valid) {sum+=raw[j].value;++n;}
        if(n>=6)sides[side][k]={std::clamp(raw[k].value-sum/n,-.12,.12),true};
      }
    }
    return true;
  }

  // Reversing heading reverses station order AND swaps the two walls.
  double similarity(const WallProfile& q,int sign,int shift) const {
    int n=0,available=0;
    double xx=0.,yy=0.,xy=0.;
    for(int side=0;side<2;++side)for(int i=0;i<count;++i) {
      const auto& a=q.sides[side][i];
      if(!a.valid)continue;
      ++available;
      const int j=half+shift+sign*(i-half);
      if(j<0 || j>=count)continue;
      const auto& b=sides[sign>0?side:1-side][j];
      if(!b.valid)continue;
      ++n;
      xx+=a.value*a.value;yy+=b.value*b.value;xy+=a.value*b.value;
    }
    if(n<40 || 2*n<available || std::min(xx,yy)<n*1.e-4)return 0.;
    return (xy/std::sqrt(xx*yy))*std::sqrt(double(n)/available);
  }
};

bool passageAxis(const Projection& walls,const XY& centre,double radius,XY& axis) {
  // Normal orientation has no sign. Accumulate its second moment so a
  // diagonal corridor or a reversed sensor has the same two alternatives.
  Eigen::Matrix2d moment=Eigen::Matrix2d::Zero();
  int n=0;
  for(const auto& w:walls.walls)if((w.point-centre).squaredNorm()<radius*radius) {
    moment.noalias()+=w.normal*w.normal.transpose();
    ++n;
  }
  if(n<20)return false;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> fit(moment);
  if(fit.info()!=Eigen::Success || fit.eigenvalues()[0]>.15*n)return false;
  axis=fit.eigenvectors().col(0);
  return true;
}

std::vector<Peak> axialPeaks(const LevelCloud& source,const LevelCloud& target,
                            const Projection& q,const Projection& m,
                            const std::function<bool()>& expired) {
  XY axis;
  WallProfile reference;
  if(!passageAxis(q,XY::Zero(),16.,axis) || !reference.build(source,XY::Zero(),axis,0.))return {};
  // Local patches overlap and slide along the estimated axis. A tile edge
  // cannot dictate either the phase of the descriptor or the pose.
  std::map<std::pair<int,int>,std::pair<XY,size_t>> cells;
  for(const auto& w:m.walls) {
    const auto key=std::make_pair(int(std::floor(w.point.x()/6.)),int(std::floor(w.point.y()/6.)));
    auto& cell=cells[key];
    if(cell.second++==0)cell.first=w.point;
    else cell.first+=w.point;
  }
  std::vector<Peak> votes,kept;
  for(const auto& item:cells) {
    if(expired())return {};
    if(item.second.second<8)continue;
    const XY centre=item.second.first/double(item.second.second);
    if(!passageAxis(m,centre,8.,axis))continue;
    WallProfile patch;
    if(!patch.build(target,centre,axis,reference.width))continue;
    for(int sign:{1,-1}) {
      const XY direction=sign*patch.axis;
      const double yaw=std::atan2(direction.y(),direction.x())-
                       std::atan2(reference.axis.y(),reference.axis.x());
      const XY origin=patch.origin-Eigen::Rotation2Dd(yaw)*reference.origin;
      for(int step=-24;step<=24;++step) {
        const double score=patch.similarity(reference,sign,step);
        if(score>.20)votes.push_back({score,yaw,origin+step*WallProfile::pitch*patch.axis});
      }
    }
  }
  std::stable_sort(votes.begin(),votes.end(),[](const Peak& a,const Peak& b){return a.score>b.score;});
  for(const auto& p:votes) {
    if(std::none_of(kept.begin(),kept.end(),[&](const auto& other) {
      return (p.xy-other.xy).norm()<.8 && std::cos(other.yaw-p.yaw)>.97;
    }))kept.push_back(p);
    if(kept.size()>=kPeaks)break;
  }
  return kept;
}

// A spinning sensor may only see a band of an otherwise tall wall. Its
// lowest return is not a floor measurement. Use the densest translation
// interval from distinct horizontal cells when there is sufficient support.
bool horizontalOffset(const Projection& q,const Projection& m,const Eigen::Isometry3d& pose,double& dz) {
  std::vector<double> offsets;
  for(auto cell:q.horizontal_cells) {
    const XY xy=pose.linear().topLeftCorner<2,2>()*q.point(cell)+pose.translation().head<2>();
    const auto p=m.pixel(xy);
    double best=4*m.step*m.step;
    float z=0.;
    for(int y=std::max(0,p.y-2);y<=std::min(m.height-1,p.y+2);++y)
      for(int x=std::max(0,p.x-2);x<=std::min(m.width-1,p.x+2);++x) {
        if(!std::isfinite(m.horizontal(y,x)))continue;
        const double d=(m.point({x,y})-xy).squaredNorm();
        if(d<best) {best=d;z=m.horizontal(y,x);}
      }
    if(best<4*m.step*m.step)offsets.push_back(z-q.horizontal(cell));
  }
  if(offsets.size()<8)return false;
  std::sort(offsets.begin(),offsets.end());
  size_t first=0,count=0;
  for(size_t i=0,j=0;j<offsets.size();++j) {
    while(offsets[j]-offsets[i]>2*m.step)++i;
    if(j+1-i>count) {first=i;count=j+1-i;}
  }
  if(count<8 || count*2<=offsets.size())return false;
  dz=offsets[first+count/2];
  return true;
}

// Associate wall columns near a peak, then let KISS-Matcher robustly solve
// the horizontal rigid transform. The z offsets are independent of yaw.
bool solveColumns(const Projection& q,const Projection& m,const Peak& seed,Eigen::Isometry3d& pose,size_t& support) {
  Eigen::Matrix<double,3,Eigen::Dynamic> source(3,q.walls.size()),target(3,q.walls.size());
  std::vector<double> dz;
  const Eigen::Rotation2Dd rotation(seed.yaw);
  for (const auto& local:q.walls) {
    const XY estimate=rotation*local.point+seed.xy;
    const XY normal=rotation*local.normal;
    const auto* match=m.nearestWall(estimate,normal);
    if (!match) continue;
    source.col(dz.size()) << local.point,0.;
    target.col(dz.size()) << match->point,0.;
    dz.push_back(m.low(m.pixel(match->point))-q.low(q.pixel(local.point)));
  }
  support=dz.size();
  if (dz.size()<8) return false;
  source.conservativeResize(3,dz.size());
  target.conservativeResize(3,dz.size());
  kiss_matcher::KISSMatcher matcher(kiss_matcher::KISSMatcherConfig{float(q.step)});
  auto solution=matcher.solve(source,target);
  if (!solution.valid || matcher.getNumFinalInliers()<6 || solution.rotation(2,2)<.99) return false;
  pose.linear()=solution.rotation;
  pose.translation()=solution.translation;
  auto mid=dz.begin()+dz.size()/2;
  std::nth_element(dz.begin(),mid,dz.end());
  pose.translation().z()=*mid;
  return validTransform(pose);
}

LevelCloud level(const Cloud& input,const Eigen::Matrix3d& R) {
  LevelCloud result;
  result.reserve(input.size());
  for (const auto& p:input)
    if(p.getVector3fMap().allFinite()) result.emplace_back(R*p.getVector3fMap().cast<double>());
  return result;
}
}

MatchResult KissRelocalizer::matchGravity(const Cloud& input,const PriorMapManager& map,const Vec& gravity,
    const std::atomic<bool>& cancel,const SearchPlan& plan,SearchTrace* trace,
    std::shared_ptr<const PreparedRefinement>& prepared) const {
  using Clock=std::chrono::steady_clock;
  const auto start=Clock::now();
  const auto elapsed=[&] {return plan.seconds ? plan.seconds() :
    std::chrono::duration<double>(Clock::now()-start).count();};
  const auto expired=[&]{ return cancel.load() || elapsed()>=config_.match_timeout; };
  const auto failure=[](std::string message){MatchResult r;r.reason=std::move(message);return r;};
  const auto timeout=[&]{return failure(cancel.load()?"global search cancelled":"global search timed out");};
  if (expired()) return timeout();
  if (!gravity.allFinite() || gravity.norm()<1e-6) return failure("invalid pose or gravity");
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,config_.threads);
  const auto source_R=Eigen::Quaterniond::FromTwoVectors(gravity,-Vec::UnitZ()).toRotationMatrix();
  const auto target_R=Eigen::Quaterniond::FromTwoVectors(map.metadata().gravity,-Vec::UnitZ()).toRotationMatrix();
  const auto source=level(input,source_R),target=level(map.cloud(),target_R);
  if (source.size()<size_t(config_.min_query_points)) return failure("insufficient query points");
  double radius=0.;
  for (const auto& p:source) radius=std::max(radius,p.head<2>().norm());
  XY lo=target.front().head<2>(),hi=lo;
  for (const auto& p:target) {
    lo=lo.cwiseMin(p.head<2>());
    hi=hi.cwiseMax(p.head<2>());
  }
  const double step=std::max(.35,config_.kiss_resolution);
  const double padding=std::ceil(radius/step)+2;
  const XY size=(hi-lo)/step+XY::Constant(2*padding+1);
  if (!size.allFinite() || size.prod()>4e6 || size.maxCoeff()>8192 || padding>512)
    return failure("gravity projection exceeds capacity");
  const int side=2*int(padding)+1;
  const bool directional=config_.multi_hypothesis_en && config_.direction_check_en;
  Projection q(source,step,XY::Constant(-padding*step),side,side,true,directional,config_.threads);
  Projection m(target,step,lo-XY::Constant(padding*step),int(std::ceil(size.x())),int(std::ceil(size.y())),false,directional,config_.threads);
  if (expired()) return timeout();
  if (q.walls.size()<8 || m.walls.size()<8) {
    // There are no usable proposals. The spatial search still has its full domain.
    if(config_.multi_hypothesis_en && trace) trace->complete=true;
    return failure("insufficient vertical structure");
  }
  // Bound the quadratic solver input and the per-angle voting workload.
  // Fall back to a failed search rather than dropping part of the map.
  if (q.walls.size()>1500 || m.walls.size()>20000000/q.walls.size())
    return failure("gravity voting exceeds capacity");
  // The optional test clock may be stateful. Only sample it on the caller thread.
  const auto stopVoting=[&]{return cancel.load() ||
      std::chrono::duration<double>(Clock::now()-start).count()>=config_.match_timeout;};
  // Only the extra regional proposals share the old 12-slot shortlist.
  // Strong tied peaks use the registered directional budget, including one
  // overflow sentinel. Never commit a prefix of an incomplete search.
  const size_t peak_budget=directional?std::max<size_t>(kPeaks,plan.max_direction_trials):kPeaks;
  auto peaks=correlate(q,m,config_.threads,lo,hi,radius,config_.overlap_min,peak_budget,stopVoting);
  if (stopVoting() || expired()) return timeout();
  if (!directional && peaks.size()>kPeaks) return failure(config_.multi_hypothesis_en?
      "gravity proposals truncated":"ambiguous global candidates");
  const size_t ordinary=peaks.size();
  if(directional && ordinary<peak_budget) {
    for(const auto& p:axialPeaks(source,target,q,m,stopVoting)) {
      if(peaks.size()>=peak_budget)break;
      if(std::none_of(peaks.begin(),peaks.end(),[&](const auto& existing) {
        return (p.xy-existing.xy).norm()<.18 && std::cos(existing.yaw-p.yaw)>.999;
      }))peaks.push_back(p);
    }
    if(stopVoting() || expired())return timeout();
  }
  // Parallel walls dominate ordinary overlap. Require the sparse end walls
  // and openings to agree too, before allowing a globally ambiguous reset.
  Config strict=config_;
  if(!config_.multi_hypothesis_en) {
    strict.correspondence_distance=std::min(config_.correspondence_distance, .25);
    strict.overlap_min=std::max(config_.overlap_min,.99);
  }
  KissRelocalizer verifier(strict);
  std::vector<MatchResult> candidates;
  for (size_t i=0;i<peaks.size();++i) {
    if (expired()) return timeout();
    if (i>=peak_budget) return failure("gravity proposals truncated");
    if(trace && i>=ordinary)
      trace->stages.push_back({int(i),0,"axial profile:"+std::to_string(peaks[i].score),elapsed()});
    if(trace && peaks[i].regional)
      trace->stages.push_back({int(i),0,"regional coverage:"+std::to_string(peaks[i].score),elapsed()});
    if (trace) trace->stages.push_back({int(i),0,"coarse_solve",elapsed()});
    Eigen::Isometry3d seed=Eigen::Isometry3d::Identity();
    size_t support=0;
    if(!solveColumns(q,m,peaks[i],seed,support)) {
      if(trace)trace->stages.push_back({int(i),0,"column solve rejected:"+std::to_string(support),elapsed()});
      continue;
    }
    if(directional) {
      const bool horizontal=horizontalOffset(q,m,seed,seed.translation().z());
      if(trace)trace->stages.push_back({int(i),0,horizontal?"horizontal height":"wall height fallback",elapsed()});
    }
    if(config_.direction_check_en && trace && trace->proposals.size()>=plan.max_direction_trials)
      return failure("gravity proposals truncated");
    Eigen::Isometry3d guess=Eigen::Isometry3d::Identity();
    guess.linear()=target_R.transpose()*seed.linear()*source_R;
    guess.translation()=target_R.transpose()*seed.translation();
    if (!prepared) prepared=prepare(input,map,plan.reuse_refinement,plan.refinement_stats);
    if (expired()) return timeout();
    auto fit=verifier.refine(*prepared,guess,true,plan.refinement_stats);
    if(fit.success && (fit.T_map_lidar.linear()*gravity.normalized()).dot(map.metadata().gravity.normalized()) <
       std::cos(config_.gravity_max_deg*kPi/180.)) {fit.success=false;fit.reason="gravity mismatch";}
    if(trace) {
      trace->stages.push_back({int(i),0,fit.reason,elapsed()});
      trace->proposals.push_back({-1,int(i),support,false,guess,fit});
    }
    if(!fit.success)continue;
    if(config_.multi_hypothesis_en) candidates.push_back(std::move(fit));
    else retainGlobalCandidate(candidates,fit,config_);
  }
  if (expired()) return timeout();
  if (trace) {trace->complete=true; trace->candidates=candidates;}
  return selectGlobalCandidate(std::move(candidates),config_);
}
} // namespace sa_localization
