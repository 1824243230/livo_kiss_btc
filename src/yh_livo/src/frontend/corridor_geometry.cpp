// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_geometry.h"
#include <Eigen/Eigenvalues>
#include <cmath>
namespace yh_livo {
namespace {
using G=CorridorGeometry;
using M=G::M; using V=G::V; using Mat=G::Mat; using Vec=G::Vec;
struct Spectrum {
  M sum=M::Zero();
  double dispersion=0.;
  size_t count=0;
  G::Result solve(double length) const {
    G::Result r;
    if(count<6 || !sum.allFinite()) return r;
    const M g=sum/double(count);
    Eigen::SelfAdjointEigenSolver<Mat> rot(g.topLeftCorner<3,3>());
    Eigen::SelfAdjointEigenSolver<M> joint(g,Eigen::EigenvaluesOnly);
    if(rot.info()!=Eigen::Success || joint.info()!=Eigen::Success || joint.eigenvalues()[0]<-1e-9) return r;
    r.normalized=joint.eigenvalues();
    Mat inverse=Mat::Zero();
    M weak=M::Zero();
    for(int i=0;i<3;++i) {
      const Vec v=rot.eigenvectors().col(i);
      if(rot.eigenvalues()[i]>std::max(1e-12,rot.eigenvalues()[2]*1e-9))
        inverse.noalias()+=v*v.transpose()/rot.eigenvalues()[i];
      else {weak.topLeftCorner<3,3>().noalias()+=v*v.transpose();++r.rot_null;}
    }
    const Mat lift=-inverse*g.topRightCorner<3,3>();
    const Mat S=g.bottomRightCorner<3,3>()+g.bottomLeftCorner<3,3>()*lift;
    Eigen::SelfAdjointEigenSolver<Mat> eig(.5*(S+S.transpose()));
    if(eig.info()!=Eigen::Success || !eig.eigenvalues().allFinite() || eig.eigenvalues()[0]<-1e-8) return {};
    r.spectrum=eig.eigenvalues().cwiseMax(0.);
    r.patches=count;
    r.floor=2.*std::max(std::pow(.5*M_PI/180.,2),dispersion/count);
    for(int i=0;i<3;++i)
      if(r.spectrum[i]<=r.floor || (i<2 && r.spectrum[i+1]>r.floor &&
         r.spectrum[i]<=.02 && r.spectrum[i]<=.08*r.spectrum[i+1])) r.dimension=i+1;
    for(int i=0;i<r.dimension;++i) {
      const Vec w=eig.eigenvectors().col(i);
      r.projector.noalias()+=w*w.transpose();
      if(r.dimension==1) r.axis=w;
      V u;u<<lift*w,w;
      u=(u-weak*u).eval();
      if(u.norm()<1e-9) return {};
      u.normalize();
      weak.noalias()+=u*u.transpose();
    }
    r.B=M::Identity()-weak;
    r.B.topRightCorner<3,3>()/=length;
    r.B.bottomLeftCorner<3,3>()*=length;
    r.ok=r.B.allFinite();
    return r;
  }
};
}
void CorridorGeometry::begin(const std::string& mode,bool valid,double length) {
  mode_=mode; length_=length;
  valid_=valid && mode!="off" && mode!="baseline" && length>0. && std::isfinite(length);
  restart();
}
void CorridorGeometry::restart() {
  result={}; fallback=false; trial_exits_=exits_;
  ids_.clear(); patches_.clear(); raw_.setZero();
}
void CorridorGeometry::add(size_t source,const Vec& local,const Vec& normal,const V& h) {
  if(!valid_ || !h.allFinite() || !normal.allFinite() || !local.allFinite() ||
     local.cwiseAbs().maxCoeff()/length_>1e7 || normal.norm()<.5 || !ids_.insert(source).second) return;
  const Vec grid=local*(4./length_);
  Vec n=normal.normalized();
  Eigen::Index axis;n.cwiseAbs().maxCoeff(&axis);
  if(n[axis]<0.) n=-n;
  Patch& p=patches_[{int(std::floor(grid.x())),int(std::floor(grid.y())),int(std::floor(grid.z())),int(axis)}];
  V a=h;a.head<3>()/=length_;
  p.sum.noalias()+=a*a.transpose(); p.normal+=n; ++p.count;
  raw_.noalias()+=h*h.transpose();
}
void CorridorGeometry::analyse() {
  Spectrum all,split[2];
  for(const auto& item:patches_) {
    const auto& p=item.second;
    const auto& k=item.first;
    auto& half=split[(k[0]^k[1]^k[2])&1];
    for(auto* s:{&all,&half}) {
      s->sum+=p.sum/p.count;
      s->dispersion+=std::max(0.,1.-p.normal.norm()/p.count);
      ++s->count;
    }
  }
  result=all.solve(length_);
  trial_exits_=0;
  if(!result.ok) return;
  result.raw=Eigen::SelfAdjointEigenSolver<M>(raw_,Eigen::EigenvaluesOnly).eigenvalues();
  if(result.dimension==1) {
    const auto a=split[0].solve(length_),b=split[1].solve(length_);
    if(a.ok && b.ok && a.dimension==1 && b.dimension==1) {
      if(std::abs(a.axis.dot(b.axis))<std::cos(M_PI/12.)) {result={};return;}
      result.confirmed=true;
    }
  }
  if(prior_.dimension && !result.dimension) {
    const int i=prior_.dimension-1;
    const auto& v=result.spectrum;
    if(v[i]>result.floor && (i==2 || v[i]>.03 || v[i]>=.15*v[i+1])) trial_exits_=exits_+1;
    if(trial_exits_<3) {
      result.B=prior_.B;result.projector=prior_.projector;result.axis=prior_.axis;
      result.dimension=prior_.dimension;result.confirmed=false;
    }
  }
}
void CorridorGeometry::commit() {
  prior_=result;exits_=trial_exits_;
}
void CorridorGeometry::reset() {
  prior_={};exits_=0;valid_=false;restart();
}
}
