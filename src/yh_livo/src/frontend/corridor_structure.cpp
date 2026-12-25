// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_laser.h"
#include <Eigen/Eigenvalues>
#include <random>

namespace yh_livo {
namespace {
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix3d;
using Points=std::vector<RecoveryEcho>;
Mat skew(const Vec& p) {
  Mat a;a<<0.,-p.z(),p.y(),p.z(),0.,-p.x(),-p.y(),p.x(),0.;return a;
}
struct Plane {
  Vec center=Vec::Zero(),n=Vec::Zero();
  double error=0.;
  bool fit(const Points& pts) {
    if(pts.size()<8) return false;
    int first=pts.front().ring;
    bool multiple=false;
    Mat sum=Mat::Zero();
    center.setZero();
    for(const auto& e:pts) {
      multiple|=e.ring!=first;
      center+=e.point;sum.noalias()+=e.point*e.point.transpose();
    }
    if(!multiple) return false;
    center/=pts.size();
    Eigen::SelfAdjointEigenSolver<Mat> eig(sum/double(pts.size())-center*center.transpose());
    if(eig.info()!=Eigen::Success || eig.eigenvalues()[1]<.001) return false;
    error=std::max(0.,eig.eigenvalues()[0]);
    n=eig.eigenvectors().col(0);
    return true;
  }
};
// A depth discontinuity alone is not a corner. Fit two faces independently
// and require returns on both up to a common, finite portion of their line.
bool corner(LaserGroup& g) {
  const auto& pts=g.samples;
  std::minstd_rand random(431);
  auto pick=[&]()->Vec{return pts[random()%pts.size()].point;};
  size_t best=0;
  Vec p=Vec::Zero(),n=Vec::Zero();
  for(int k=0;k<36;++k) {
    const Vec a=pick(),b=pick(),c=pick();
    Vec h=(a-b).cross(a-c);
    if(h.norm()<.005) continue;
    h.normalize();
    size_t count=0;
    for(const auto& e:pts) count+=std::abs(h.dot(e.point-a))<.025;
    if(count>best) {best=count;p=a;n=h;}
  }
  if(best<8) return false;
  Points faces[2];Plane fit[2];
  for(const auto& e:pts) faces[std::abs(n.dot(e.point-p))>.025].push_back(e);
  if(!fit[0].fit(faces[0]) || !fit[1].fit(faces[1])) return false;
  for(int k=0;k<3;++k) {
    for(auto& f:faces) f.clear();
    for(const auto& e:pts) {
      auto distance=[&](int i){return std::abs(fit[i].n.dot(e.point-fit[i].center));};
      const int i=distance(0)>distance(1);
      if(distance(i)<.05) faces[i].push_back(e);
    }
    if(!fit[0].fit(faces[0]) || !fit[1].fit(faces[1])) return false;
  }
  const Vec v=fit[0].n.cross(fit[1].n);
  if(v.norm()<.5 || faces[0].size()+faces[1].size()<.9*pts.size()) return false;
  g.line=v.normalized();
  g.anchor=(fit[0].n.dot(fit[0].center)*fit[1].n.cross(v)+
            fit[1].n.dot(fit[1].center)*v.cross(fit[0].n))/v.squaredNorm();
  g.lo=-1e6;g.hi=1e6;
  for(int f=0;f<2;++f) {
    if(fit[f].error>.0009) return false;
    double lo=1e6,hi=-1e6,span=0.;
    std::set<int> near;
    for(const auto& e:faces[f]) {
      const Vec d=e.point-g.anchor;
      const double z=d.dot(g.line),r=d.cross(g.line).norm();
      if(r<.09) near.insert(e.ring);
      span=std::max(span,r);lo=std::min(lo,z);hi=std::max(hi,z);
    }
    if(near.size()<2 || span<.12) return false;
    g.lo=std::max(g.lo,lo);g.hi=std::min(g.hi,hi);
  }
  if(g.hi-g.lo<.07) return false;
  double center=.5*(g.lo+g.hi);
  g.anchor+=center*g.line;g.lo-=center;g.hi-=center;
  g.kind=1;
  g.variance=(fit[0].error+fit[1].error+.0009)/v.squaredNorm();
  return true;
}
}

LaserFrame extractLaser(const Points& echoes,const Mat& extrinsic,const Vec& offset,bool structure,bool intensity) {
  LaserFrame frame;
  std::map<std::array<int,3>,LaserGroup> cells;
  std::set<std::pair<uint64_t,uint64_t>> ids;
  for(size_t i=0;i<std::min<size_t>(echoes.size(),12000);++i) {
    const auto& e=echoes[i];
    if(!e.scan_ns || e.index%3!=1 || e.ring<0 || e.ring>=16 || !e.point.allFinite() ||
       e.distance<.6 || e.distance>25. || !ids.emplace(e.scan_ns,e.index).second) continue;
    const Vec p=extrinsic*e.point+offset;
    if(!p.allFinite() || p.norm()>26.) continue;
    const Eigen::Vector3i k=(p/1.5).array().floor().cast<int>();
    auto& pts=cells[{k.x(),k.y(),k.z()}].samples;
    if(pts.size()>=384) continue;
    pts.push_back(e);pts.back().point=p;pts.back().ray=extrinsic*e.ray;
  }
  int inspected=0;
  for(auto& kv:cells) {
    auto& g=kv.second;
    if(g.samples.size()<16) continue;
    if(++inspected>256 || frame.groups.size()>=128) break;
    Plane surface;
    if(!surface.fit(g.samples)) continue;
    if(surface.error>.0009) {
      if(!structure || !corner(g)) continue;
    } else {
      if(!intensity) continue;
      g.kind=2;g.normal=surface.n;g.anchor=surface.center;g.variance=surface.error+.0004;
      if(std::count_if(g.samples.begin(),g.samples.end(),[](const auto& e){
          return e.intensity_valid && e.intensity>0 && e.intensity<255;})<16) continue;
    }
    frame.groups.push_back(std::move(g));
  }
  return frame;
}

LaserMatches matchLaser(const LaserFrame& cur,const std::map<uint64_t,LaserFrame>& frames,
                        const std::vector<RecoveryClone>& clones,const Mat& R,const Vec& t,
                        const Vec& axis,double radius,bool left) {
  LaserMatches out;
  std::set<size_t> taken;
  for(auto it=clones.rbegin();it!=clones.rend();++it) {
    auto found=frames.find(it->id);
    if(found==frames.end()) continue;
    const auto& ref=found->second.groups;
    const Mat Rt=it->rotation.transpose(),A=Rt*R;
    const Vec b=Rt*(t-it->position),w=Rt*axis;
    auto compatible=[&](const LaserGroup& a,const LaserGroup& r) {
      if(!a.kind || a.kind!=r.kind) return false;
      const Vec d=A*a.anchor+b-r.anchor;
      if(a.kind==1) return std::abs((A*a.line).dot(r.line))>.98 &&
        d.cross(r.line).norm()<=radius && std::abs(d.dot(r.line))<r.hi+a.hi-.04;
      return std::abs((A*a.normal).dot(r.normal))>.99 &&
             std::abs(r.normal.dot(d))<.08 && d.norm()<.65;
    };
    for(size_t i=0;i<cur.groups.size();++i) {
      const auto& a=cur.groups[i];
      if(taken.count(i) || !a.kind || out.attempts[a.kind]>=64) continue;
      size_t j=0,count=0;
      for(size_t k=0;k<ref.size();++k) if(compatible(a,ref[k])) {j=k;++count;}
      if(!count) continue;
      ++out.attempts[a.kind];
      const auto& r=ref[j];
      if(count>1 || std::count_if(cur.groups.begin(),cur.groups.end(),
          [&](const auto& c){return compatible(c,r);})!=1) {++out.ambiguous;continue;}
      RelativeObservation z;
      z.reference=it->id;z.source=it->id+1+j;z.kind=a.kind;
      Vec p=a.anchor;
      Eigen::MatrixXd N;
      double variance=a.variance+r.variance+.0002;
      if(a.kind==1) {
        N.resize(2,3);
        const Vec u=r.line.unitOrthogonal();
        N.row(0)=u.transpose();N.row(1)=r.line.cross(u).transpose();
        z.residual=N*(A*p+b-r.anchor);
      } else {
        const Vec u=w-w.dot(r.normal)*r.normal;
        if(u.norm()<.5) continue;
        N=u.normalized().transpose();
        IntensityFit fit;
        if(!fitIntensity(a,r,A,b,u.normalized(),radius,fit)) {++out.rejected;continue;}
        p=fit.anchor;
        z.residual=Eigen::VectorXd::Constant(1,-fit.shift);
        variance+=fit.variance;
      }
      if((N*w).norm()<.2) continue;
      const Vec y=A*p+b;
      z.noise=variance*Eigen::MatrixXd::Identity(N.rows(),N.rows());
      z.current.resize(N.rows(),6);z.history.resize(N.rows(),6);
      z.current.rightCols(3)=N*Rt;z.history.rightCols(3)=-N*Rt;
      if(left) {
        z.current.leftCols(3)=-N*Rt*skew(R*p);
        z.history.leftCols(3)=N*Rt*skew(it->rotation*y);
      } else {
        z.current.leftCols(3)=-N*A*skew(p);
        z.history.leftCols(3)=N*skew(y);
      }
      taken.insert(i);
      out.links.emplace(z.source,std::make_pair(i,j));
      out.factors.push_back(std::move(z));
    }
  }
  return out;
}
}
