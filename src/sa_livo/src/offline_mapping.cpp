// SPDX-License-Identifier: GPL-2.0-only
#include "offline_mapping.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sa_offline {
bool Support::insert(const std::vector<Source>& keys) {
  if(keys.empty()) throw std::invalid_argument("missing observation identity");
  // Commit a derived factor atomically. A rejected edge must leave every unused
  // constituent available for a subsequent independent observation.
  std::set<Source> batch;
  for(const auto& s:keys) {
    if(used_.count(s) || !batch.insert(s).second) {rejected_.push_back(s); return false;}
  }
  used_.merge(batch);
  return true;
}

std::vector<size_t> Support::independent(const std::vector<Observation>& obs,size_t minimum) {
  Support staged;
  std::set<size_t> states;
  std::vector<size_t> selected;
  for(size_t i=0;i<obs.size();++i) {
    const auto& item=obs[i];
    auto& keys=*item.sources;
    const auto duplicate=std::find_if(keys.begin(),keys.end(),[&](const Source& key){return used_.count(key);});
    if(duplicate!=keys.end()) {rejected_.push_back(*duplicate);continue;}
    if(!staged.insert(keys)) {rejected_.push_back(staged.rejected_.back());continue;}
    states.insert(item.state);
    selected.push_back(i);
  }
  // Orphan measurements from a partially duplicated landmark do not supply
  // inter-frame information. Roll back the complete group in this case.
  if(states.size()<minimum) return {};
  used_.merge(staged.used_);
  return selected;
}

bool Bounds::usable(Time t) const {
  if(t<0 || t>=stop) throw std::runtime_error("observation outside outbound interval: "+std::to_string(t));
  return t>=first && t<=last;
}

void deduplicate(std::vector<Imu>& samples) {
  size_t count=0;
  for(const auto& s:samples) {
    if(!s.gyro.allFinite() || !s.acc.allFinite()) throw std::runtime_error("invalid IMU");
    if(count) {
      auto& prev=samples[count-1];
      if(s.stamp<prev.stamp) throw std::runtime_error("IMU time rollback");
      if(s.stamp==prev.stamp) {
        if(s.gyro!=prev.gyro || s.acc!=prev.acc) throw std::runtime_error("conflicting IMU samples");
        continue;
      }
    }
    samples[count++]=s;
  }
  samples.resize(count);
}

namespace {
Quat exp(const Vec3& w) {
  const double angle=w.norm();
  if(angle<1.e-15) return Quat::Identity();
  return Quat(Eigen::AngleAxisd(angle,w/angle));
}

// Midpoint error dynamics in the preintegration frame. Two positive
// quadrature weights keep the full process covariance PSD, including the
// velocity/position and bias/attitude cross terms. Densities are the
// uncalibrated offline baseline in SI per sqrt Hz, never online variances.
void propagate(Eigen::MatrixXd& P,const Quat& q,const Vec3& rate,const Vec3& f,double dt,bool shared) {
  auto skew=[](const Vec3& a) {
    Eigen::Matrix3d h;
    h<<0,-a.z(),a.y(), a.z(),0,-a.x(), -a.y(),a.x(),0;
    return h;
  };
  Eigen::MatrixXd A=Eigen::MatrixXd::Zero(15,15);
  A.block<3,3>(0,0)=-skew(rate);
  A.block<3,3>(0,9)=-Eigen::Matrix3d::Identity();
  A.block<3,3>(3,0)=-q.toRotationMatrix()*skew(f);
  A.block<3,3>(3,12)=-q.toRotationMatrix();
  A.block<3,3>(6,3).setIdentity();
  const Eigen::MatrixXd halfA2=.5*A*A;
  auto transition=[&](double t)->Eigen::MatrixXd {
    return Eigen::MatrixXd::Identity(15,15)+t*A+t*t*halfA2;
  };
  const auto F=transition(dt);
  P=F*P*F.transpose();
  Eigen::VectorXd density(15);
  density<<Vec3::Constant(.00095),Vec3::Constant(.06),Vec3::Zero(),
           Vec3::Constant(.00004),Vec3::Constant(.003);
  if(shared) density.tail<6>().setZero();
  for(double t:{.5-.5/std::sqrt(3.),.5+.5/std::sqrt(3.)}) {
    const Eigen::MatrixXd G=transition(dt*t)*density.asDiagonal();
    P.noalias()+=.5*dt*G*G.transpose();
  }
}
}

Delta preintegrate(const std::vector<Imu>& imu,Time begin,Time end,const Vec3& bg,const Vec3& ba,
                   bool covariance,bool shared_bias) {
  if(imu.size()<2 || begin<imu.front().stamp || end>imu.back().stamp || begin>=end ||
     !bg.allFinite() || !ba.allFinite()) throw std::runtime_error("invalid inertial interval");
  Delta d;
  if(covariance) d.covariance=Eigen::MatrixXd::Zero(15,15);
  auto r=std::upper_bound(imu.begin(),imu.end(),begin,[](Time t,const Imu& i){return t<i.stamp;});
  for(Time left=begin;left<end;++r) {
    const auto& a=*std::prev(r);
    const auto& b=*r;
    const Time span=b.stamp-a.stamp;
    if(span<=0 || span>maxImuGap)
      throw std::runtime_error("IMU coverage gap "+std::to_string(a.stamp)+".."+std::to_string(b.stamp));
    const Time right=std::min(end,b.stamp);
    const double dt=(right-left)*1.e-9;
    const double w=((left-a.stamp)+(right-left)*.5)/span;
    const Vec3 theta=((1-w)*a.gyro+w*b.gyro-bg)*dt;
    const Quat mid=d.dq*exp(.5*theta);
    const Vec3 force=(1-w)*a.acc+w*b.acc-ba;
    if(covariance) propagate(d.covariance,mid,theta/dt,force,dt,shared_bias);
    const Vec3 specific=mid*force;
    d.dp+=d.dv*dt+.5*specific*dt*dt;
    d.dv+=specific*dt;
    d.dq=(d.dq*exp(theta)).normalized();
    d.dt+=dt;
    left=right;
  }
  if(covariance) d.covariance=(.5*(d.covariance+d.covariance.transpose())).eval();
  if(covariance && shared_bias) d.covariance.conservativeResize(9,9);
  return d;
}
} // namespace sa_offline

namespace sa_offline {
Curve::Curve(const std::vector<State>& states,const std::vector<Imu>& imu,const Vec3& gravity) {
  if(states.size()<2) throw std::runtime_error("incomplete IMU curve");
  const auto& origin=states.front();
  knots_.push_back({origin.stamp,origin.q,origin.p,origin.v});
  for(size_t i=1;i<states.size();i++) {
    const auto& a=states[i-1]; const auto& b=states[i];
    if(b.stamp<=a.stamp || imu.empty() || b.stamp>imu.back().stamp)
      throw std::runtime_error("uncovered keyframe");
    const size_t begin=knots_.size();
    auto next=std::upper_bound(imu.begin(),imu.end(),a.stamp,[](Time t,const Imu& u){return t<u.stamp;});
    for(Time left=a.stamp;left<b.stamp;++next) {
      const Time right=std::min(next->stamp,b.stamp);
      const auto d=preintegrate(imu,left,right,a.bg,a.ba);
      const auto& prev=knots_.back();
      knots_.push_back({right,(prev.q*d.dq).normalized(),
        prev.p+prev.v*d.dt+gravity*(.5*d.dt*d.dt)+prev.q*d.dp,prev.v+gravity*d.dt+prev.q*d.dv});
      left=right;
    }
    const double span=(b.stamp-a.stamp)*1.e-9;
    const Quat change=b.q*knots_.back().q.conjugate();
    const Vec3 dp=b.p-knots_.back().p, dv=b.v-knots_.back().v;
    // Interpolate the endpoint discrepancy on SO(3) and with a cubic
    // Hermite correction so both optimized velocities are continuous.
    for(size_t k=begin;k<knots_.size();k++) {
      auto& p=knots_[k];
      const double u=double(p.stamp-a.stamp)/(b.stamp-a.stamp);
      p.q=(Quat::Identity().slerp(u,change)*p.q).normalized();
      p.p+=u*u*((3-2*u)*dp+(u-1)*span*dv);
      p.v+=(6*u*(1-u)/span)*dp+u*(3*u-2)*dv;
    }
    const auto& last=knots_.back();
    if(!last.p.allFinite() || !last.v.allFinite() || !last.q.coeffs().allFinite() ||
       (last.p-b.p).norm()>1.e-8 || (last.v-b.v).norm()>1.e-8 || last.q.angularDistance(b.q)>1.e-8)
      throw std::runtime_error("discontinuous inertial endpoint");
  }
}
Pose Curve::at(Time stamp) const {
  if(stamp<knots_.front().stamp || stamp>knots_.back().stamp) throw std::out_of_range("curve extrapolation");
  auto it=std::lower_bound(knots_.begin(),knots_.end(),stamp,[](const Pose& p,Time t){return p.stamp<t;});
  if(it->stamp==stamp) return *it;
  const auto& a=*std::prev(it); const auto& b=*it;
  const double u=double(stamp-a.stamp)/(b.stamp-a.stamp), dt=(b.stamp-a.stamp)*1.e-9;
  const Vec3 dp=b.p-a.p;
  return {stamp,a.q.slerp(u,b.q),
      a.p+u*u*(3-2*u)*dp+dt*u*(1-u)*((1-u)*a.v-u*b.v),
      (6*u*(1-u)/dt)*dp+(1-4*u+3*u*u)*a.v+u*(3*u-2)*b.v};
}
} // namespace sa_offline

#include "offline_observability.h"
#include <Eigen/Eigenvalues>

namespace sa_offline {
namespace {
using Mat=Eigen::MatrixXd;
using Vec=Eigen::VectorXd;
using M3=Eigen::Matrix3d;
struct LandmarkBlock {
  M3 h=M3::Zero();
  std::map<int,Mat> cross;
};
void accumulate(Mat& H,const std::vector<const LinearMeasurement*>& factors,size_t start) {
  std::map<const double*,LandmarkBlock> landmarks;
  for(const auto* m:factors) {
    const int off=15*(m->frame-start)+m->offset, n=m->J.cols();
    H.block(off,off,n,n).noalias()+=m->J.transpose()*m->J;
    if(m->landmark) {
      auto& l=landmarks[m->landmark];
      l.h.noalias()+=m->L.transpose()*m->L;
      auto& cross=l.cross[off];
      if(!cross.size()) cross=Mat::Zero(n,3);
      cross.noalias()+=m->J.transpose()*m->L;
    }
  }
  // The pseudoinverse is local to each landmark. No damping, pose
  // priors or measurements outside the window enter the Schur complement.
  for(const auto& [id,l]:landmarks) {
    Eigen::SelfAdjointEigenSolver<M3> eig(l.h);
    if(eig.info()!=Eigen::Success) throw std::runtime_error("landmark decomposition");
    const double threshold=std::max(1.e-12,eig.eigenvalues()[2]*1.e-10);
    M3 inverse=M3::Zero();
    for(int i=0;i<3;i++) if(eig.eigenvalues()[i]>threshold)
      inverse.noalias()+=eig.eigenvectors().col(i)*eig.eigenvectors().col(i).transpose()/eig.eigenvalues()[i];
    for(const auto& [i,A]:l.cross) {
      const Mat left=A*inverse;
      for(const auto& [j,B]:l.cross) H.block(i,j,A.rows(),B.rows()).noalias()-=left*B.transpose();
    }
  }
}

Mat quotient(const std::vector<State>& states,size_t first,size_t count) {
  Mat gauge=Mat::Zero(15*count,4);
  for(size_t i=0;i<count;i++) {
    const auto& s=states[first+i];
    gauge.block<3,3>(15*i+3,0).setIdentity();
    gauge.block<3,1>(15*i,3)=Vec3::UnitZ()/physicalStep[0];
    gauge.block<3,1>(15*i+3,3)=Vec3::UnitZ().cross(s.p-states[first].p)/physicalStep[1];
    gauge.block<3,1>(15*i+6,3)=Vec3::UnitZ().cross(s.v)/physicalStep[2];
  }
  return gauge.householderQr().householderQ()*Mat::Identity(gauge.rows(),gauge.rows()).rightCols(gauge.rows()-4);
}
} // namespace

std::vector<JointWindow> jointSupport(const std::vector<State>& states,
                                     const std::vector<LinearMeasurement>& factors) {
  std::vector<JointWindow> result;
  constexpr size_t width=8,stride=4;
  for(size_t first=0;first<states.size();first+=stride) {
    const size_t count=std::min(width,states.size()-first),end=first+count;
    const int n=15*count;
    const Mat basis=quotient(states,first,count);
    JointWindow w;
    w.first=first; w.last=end-1;
    Mat measured=Mat::Zero(n-4,n-4),prior;
    for(size_t kind=0;kind<4;kind++) {
      std::vector<const LinearMeasurement*> selected;
      for(const auto& m:factors) {
        if(m.kind!=kind || m.frame<first || m.frame>=end || (kind==0 && m.frame+1>=end)) continue;
        selected.push_back(&m);
      }
      Mat H=Mat::Zero(n,n);
      accumulate(H,selected,first);
      Mat reduced=basis.transpose()*H*basis;
      w.trace[kind]=reduced.trace();
      if(kind==3) prior=std::move(reduced);
      else measured+=reduced;
    }
    Eigen::SelfAdjointEigenSolver<Mat> eig(measured),total(measured+prior,Eigen::EigenvaluesOnly);
    if(eig.info()!=Eigen::Success || total.info()!=Eigen::Success)
      throw std::runtime_error("joint observability decomposition");
    w.measured=eig.eigenvalues().cwiseMax(0.);
    w.with_prior=total.eigenvalues().cwiseMax(0.);
    w.nullity=(w.measured.array()<=nullThreshold).count();
    const int low=(w.measured.array()<weakThreshold).count();
    w.modes=basis*eig.eigenvectors().leftCols(low);
    result.push_back(std::move(w));
    if(end==states.size()) break;
  }
  return result;
}

Eigen::VectorXd correction(const std::vector<State>& states,const std::vector<State>& reference) {
  Vec x(15*states.size());
  for(size_t i=0;i<states.size();i++) {
    const auto& a=reference.at(i); const auto& b=states[i];
    const Eigen::AngleAxisd angle(b.q*a.q.conjugate());
    x.segment<15>(15*i)<<angle.axis()*angle.angle(),b.p-a.p,b.v-a.v,b.bg-a.bg,b.ba-a.ba;
    for(int j=0;j<5;j++) x.segment<3>(15*i+3*j)/=physicalStep[j];
  }
  return x;
}

Eigen::VectorXd constrain(const Eigen::VectorXd& input,std::vector<JointWindow>& windows) {
  Vec x=input;
  for(auto& w:windows) w.proposed=w.modes.transpose()*x.segment(15*w.first,w.modes.rows());
  // Alternate orthogonal projections on overlapping windows. The fixed
  // point is feasible for every window, even at a shared endpoint. No
  // window adds a residual to the graph or changes a measurement weight.
  for(int pass=0;pass<256;pass++) {
    double violation=0;
    for(auto& w:windows) {
      if(!w.modes.cols()) continue;
      auto piece=x.segment(15*w.first,w.modes.rows());
      const Vec d=w.modes.transpose()*piece;
      Vec bounded=d;
      bounded.head(w.nullity).setZero();
      auto weak=bounded.tail(d.size()-w.nullity);
      if(weak.norm()>weakLimit) weak*=weakLimit/weak.norm();
      violation=std::max(violation,(bounded-d).norm());
      piece.noalias()+=w.modes*(bounded-d);
    }
    if(violation<1.e-10) return x;
  }
  throw std::runtime_error("overlapping weak-mode constraints did not converge");
}

void retract(const Eigen::VectorXd& x,const std::vector<State>& reference,std::vector<State>& states) {
  for(size_t i=0;i<states.size();i++) {
    const auto& a=reference.at(i);
    auto& b=states[i];
    auto delta=[&](int j)->Vec3 {return physicalStep[j]*x.segment<3>(15*i+3*j);};
    b.q=(exp(delta(0))*a.q).normalized();
    b.p=a.p+delta(1); b.v=a.v+delta(2); b.bg=a.bg+delta(3); b.ba=a.ba+delta(4);
  }
  // Return the trajectory to the original common translation and heading
  // gauge. The transformation leaves all relative inertial states intact.
  auto yaw=[](const State& a) {
    const Vec3 dir=a.q*Vec3::UnitX();
    return std::atan2(dir.y(),dir.x());
  };
  const Quat rot(Eigen::AngleAxisd(yaw(reference.front())-yaw(states.front()),Vec3::UnitZ()));
  const Vec3 center=states.front().p;
  for(auto& b:states) {
    b.q=(rot*b.q).normalized();
    b.v=rot*b.v;
    b.p=reference.front().p+rot*(b.p-center);
  }
}
} // namespace sa_offline
