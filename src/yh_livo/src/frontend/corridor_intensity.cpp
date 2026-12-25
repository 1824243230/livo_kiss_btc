// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_laser.h"
#include <Eigen/Dense>

namespace yh_livo {
namespace {
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix3d;
struct Sample {double s,I,range,angle; Vec point;};
using Profile=std::vector<Sample>;
double median(std::vector<double> v) {
  const auto mid=v.begin()+v.size()/2;
  std::nth_element(v.begin(),mid,v.end());return *mid;
}
bool prepare(Profile& p) {
  if(p.size()<12) return false;
  std::sort(p.begin(),p.end(),[](const auto& a,const auto& b){return a.s<b.s;});
  std::vector<double> levels;
  for(const auto& x:p) levels.push_back(x.I);
  const double center=median(levels);
  for(double& v:levels) v=std::abs(v-center);
  return median(levels)>=3.;
}
struct Stats {
  int n=0;
  double x=0,y=0,xx=0,xy=0,yy=0,dx=0,xd=0,yd=0,dd=0;
  Vec sum=Vec::Zero();
  double correlation() const {
    if(n<8 || xx-x*x/n<9*n || yy-y*y/n<9*n) return -1.;
    return (xy-x*y/n)/std::sqrt((xx-x*x/n)*(yy-y*y/n));
  }
};
// Compare only same-ring samples within the finite measured profile. Do not
// extrapolate beyond the last return or interpolate through a visibility gap.
Stats compare(const Profile& a,const Profile& r,double shift) {
  Stats s;
  size_t j=1;
  for(const auto& sample:a) {
    const double u=sample.s+shift;
    while(j<r.size() && r[j].s<u) ++j;
    if(j==r.size()) break;
    const auto& lo=r[j-1];const auto& hi=r[j];
    const double gap=hi.s-lo.s;
    if(u<lo.s || gap<.002 || gap>.10 ||
       std::abs(sample.range/lo.range-1.)>.10 || std::abs(sample.angle-lo.angle)>M_PI/36.) continue;
    const double d=(hi.I-lo.I)/gap,x=lo.I+d*(u-lo.s),y=sample.I;
    s.x+=x;s.y+=y;s.xx+=x*x;s.xy+=x*y;s.yy+=y*y;
    s.dx+=d;s.xd+=x*d;s.yd+=y*d;s.dd+=d*d;
    ++s.n;s.sum+=sample.point;
  }
  return s;
}
bool search(const Profile& a,const Profile& r,double radius,double step,IntensityFit& out) {
  const int span=std::min(20,int(radius/step));
  if(span<3) return false;
  double peak=-1.,second=-1.;
  int index=0;
  double scores[41];
  for(int i=-span;i<=span;++i) {
    double c=compare(a,r,i*step).correlation();
    scores[i+span]=c;
    if(c>peak) {peak=c;index=i;}
  }
  if(peak<.8 || std::abs(index)==span) return false;
  for(int i=-span;i<=span;++i)
    if(std::abs(index-i)>2) second=std::max(second,scores[i+span]);
  if(second<-.999 || peak-second<.15) return false;
  // Schur complement of [reference intensity, 1]. A linear brightness
  // ramp has no remaining translational information after eliminating bias.
  double shift=index*step;
  for(int iter=0;iter<3;++iter) {
    const Stats s=compare(a,r,shift);
    if(s.correlation()<.8) return false;
    const double xx=s.xx-s.x*s.x/s.n,xy=s.xy-s.x*s.y/s.n,xd=s.xd-s.x*s.dx/s.n;
    const double gain=xy/xx,dd=s.dd-s.dx*s.dx/s.n-xd*xd/xx;
    if(!(gain>0. && dd>1.e3 && dd>.01*s.dd)) return false;
    const double delta=(s.yd-s.y*s.dx/s.n-gain*xd)/(gain*dd);
    if(!std::isfinite(delta) || std::abs(delta)>step || std::abs(shift+delta)>radius) return false;
    shift+=delta;
    const double scatter=std::max(9.,(s.yy-s.y*s.y/s.n-gain*xy)/(s.n-2));
    out={shift,scatter/(gain*gain*dd)+step*step/12.,s.sum/s.n};
  }
  return true;
}
}
bool fitIntensity(const LaserGroup& a,const LaserGroup& r,const Mat& A,const Vec& b,
                  const Vec& u,double radius,IntensityFit& out) {
  std::array<Profile,16> first,second;
  auto collect=[&](const LaserGroup& g,auto& profiles,bool current) {
    for(const auto& e:g.samples) {
      if(!e.intensity_valid || e.intensity<=0 || e.intensity>=255 || e.ring<0 || e.ring>=16) continue;
      double c=std::abs(e.ray.dot(g.normal));
      if(c<.25 || !(e.distance>0.)) continue;
      Vec p=e.point;
      if(current) p=A*p+b;
      profiles[e.ring].push_back({u.dot(p-r.anchor),e.intensity,e.distance,std::acos(std::min(1.,c)),e.point});
    }
  };
  collect(a,first,true);collect(r,second,false);
  bool seen=false;
  for(size_t i=0;i<16;++i) {
    auto& x=first[i];auto& y=second[i];
    if(!prepare(x) || !prepare(y)) continue;
    std::vector<double> gaps;
    for(size_t j=1;j<y.size();++j) gaps.push_back(y[j].s-y[j-1].s);
    const double spacing=median(gaps);
    const double step=std::clamp(spacing,.0125,.05);
    IntensityFit forward,back;
    if(spacing<.003 || spacing>.10 || !search(x,y,radius,step,forward) ||
       !search(y,x,radius,step,back) || std::abs(forward.shift+back.shift)>spacing) continue;
    if(seen) return std::abs(out.shift-forward.shift)<=spacing;
    // The second ring is a consistency check, never another factor.
    out=forward;seen=true;
  }
  return false;
}
}
