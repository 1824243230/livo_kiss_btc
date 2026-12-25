// SPDX-License-Identifier: GPL-2.0-only
#include "offline_mapping.h"
#include "offline_observability.h"
#include <ceres/ceres.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>

namespace sa_offline {
namespace {
template<class T> using V=Eigen::Matrix<T,3,1>;
template<class T> using Q=Eigen::Quaternion<T>;
template<class T> using Rotation=Eigen::Map<const Q<T>>;
template<class T> using Vector=Eigen::Map<const V<T>>;
using Matrix=Eigen::Matrix3d;

// Each IMU sample interval is integrated only once in the likelihood. The
// Jacobian is evaluated at the current biases and renewed per outer iteration.
struct Inertial {
  Vec3 bg,ba;
  Delta d;
  Eigen::MatrixXd whitening;
  bool shared=false;
  Matrix Rg,Vg,Va,Pg,Pa;
  Inertial(const State& a,Time end,const std::vector<Imu>& imu,bool calibrated,bool constant):
      bg(a.bg),ba(a.ba),d(preintegrate(imu,a.stamp,end,bg,ba,calibrated,constant)),shared(constant) {
    if(calibrated) {
      Eigen::LLT<Eigen::MatrixXd> factor(d.covariance);
      if(factor.info()!=Eigen::Success) throw std::runtime_error("singular inertial covariance");
      const int n=shared?9:15;
      whitening=factor.matrixL().solve(Eigen::MatrixXd::Identity(n,n));
    }
    constexpr double step=1.e-6;
    for(int j=0;j<3;++j) {
      const Vec3 e=step*Vec3::Unit(j);
      auto g=preintegrate(imu,a.stamp,end,bg+e,ba);
      auto b=preintegrate(imu,a.stamp,end,bg,ba+e);
      Rg.col(j)=2*(d.dq.conjugate()*g.dq).vec()/step;
      Vg.col(j)=(g.dv-d.dv)/step; Va.col(j)=(b.dv-d.dv)/step;
      Pg.col(j)=(g.dp-d.dp)/step; Pa.col(j)=(b.dp-d.dp)/step;
    }
  }
  Vec3 gravity;
  template<class T> bool operator()(T const* const* x,T* out) const {
    const Rotation<T> a(x[0]), b(x[5]);
    const Vector<T> p(x[1]), v(x[2]), g(x[3]), u(x[4]);
    const V<T> dg=g-bg.cast<T>(), da=u-ba.cast<T>();
    const V<T> w=Rg.cast<T>()*dg;
    const Q<T> corr(T(1),w.x()/T(2),w.y()/T(2),w.z()/T(2));
    const Q<T> err=(d.dq.cast<T>()*corr.normalized()).conjugate()*(a.conjugate()*b);
    const T dt(d.dt);
    const V<T> dv=a.conjugate()*(Vector<T>(x[7])-v-gravity.cast<T>()*dt)
                 -d.dv.cast<T>()-Vg.cast<T>()*dg-Va.cast<T>()*da;
    const V<T> dp=a.conjugate()*(Vector<T>(x[6])-p-(v+gravity.cast<T>()*(T(.5)*dt))*dt)
                 -d.dp.cast<T>()-Pg.cast<T>()*dg-Pa.cast<T>()*da;
    // Continuous white noise model (rad/s, m/s² per sqrt Hz). Decorrelate
    // position and velocity before whitening their joint covariance.
    const double root=std::sqrt(d.dt);
    if(whitening.size()) {
      Eigen::Matrix<T,15,1> e;
      e.template head<9>()<<T(2)*err.vec(),dv,dp;
      if(!shared) e.template tail<6>()<<Vector<T>(x[8])-g,Vector<T>(x[9])-u;
      for(int i=0;i<(shared?9:15);i++) {
        out[i]=T(0);
        for(int j=0;j<=i;j++) out[i]+=T(whitening(i,j))*e[j];
      }
      return true;
    }
    Eigen::Map<Eigen::Matrix<T,15,1>> r(out);
    r.template segment<3>(0)=err.vec()*T(2/(.00095*root));
    r.template segment<3>(3)=dv/T(.06*root);
    r.template segment<3>(6)=(dp-T(.5)*dt*dv)/T(.06*root*d.dt/std::sqrt(12.));
    r.template segment<3>(9)=(Vector<T>(x[8])-g)/T(.00004*root);
    r.template segment<3>(12)=(Vector<T>(x[9])-u)/T(.003*root);
    return true;
  }
};

constexpr double normalSigma=.039;
struct PlaneFactor {
  const PlaneObservation* observation;
  double sigma=normalSigma,weight=1.;
};

bool correlated(const PlaneObservation& a,const PlaneObservation& b) {
  // These centres and normals share one sensor frame. The same orientation
  // alone is insufficient: require overlap of finite footprints and check
  // the point-to-plane distances in both directions, independent of sign.
  const Vec3 d=a.center-b.center;
  const double span=a.extent+b.extent;
  return d.squaredNorm()<=span*span && std::abs(a.normal.dot(b.normal))>=.997 &&
         std::abs(a.normal.dot(d))<=.04 && std::abs(b.normal.dot(d))<=.04;
}

void weightNormals(std::vector<std::vector<PlaneFactor>>& selected,Report& report) {
  std::map<size_t,std::vector<PlaneFactor*>> frames;
  for(auto& plane:selected) for(auto& f:plane) frames[f.observation->index].push_back(&f);
  for(auto& [frame,observations]:frames) {
    // Stable source ordering, including after cross-window track merges.
    std::sort(observations.begin(),observations.end(),[](const auto* a,const auto* b) {
      return a->observation->support.front()<b->observation->support.front();
    });
    std::vector<std::vector<PlaneFactor*>> groups;
    for(auto* f:observations) {
      // Complete linkage avoids chaining a row of distant wall patches
      // into one direction observation via intermediate neighbours.
      auto match=std::find_if(groups.begin(),groups.end(),[&](const auto& group) {
        return std::all_of(group.begin(),group.end(),[&](auto* g) {
          return correlated(*f->observation,*g->observation);
        });
      });
      if(match==groups.end()) groups.push_back({f});
      else match->push_back(f);
    }
    report.normal_groups+=groups.size();
    for(const auto& group:groups) {
      if(group.size()>1) report.normal_correlated+=group.size();
      report.normal_max_group=std::max(report.normal_max_group,group.size());
      // Average the angular information within a correlated patch. The
      // original sigma is a noise floor; fitting uncertainty only adds to it.
      for(auto* f:group) {
        const double variance=f->observation->normal_variance;
        if(!std::isfinite(variance) || variance<0) throw std::runtime_error("invalid plane normal variance");
        f->sigma=std::sqrt(normalSigma*normalSigma+variance);
        f->weight=1./group.size();
        report.normal_effective+=f->weight*normalSigma*normalSigma/(f->sigma*f->sigma);
      }
    }
  }
}

template<bool normals,bool distance=true> struct Survey {
  Vec3 center,normal,ref;
  Matrix axes;
  double sigma=normalSigma;
  template<class T> bool operator()(const T* q,const T* p,const T* z,T* r) const {
    const Rotation<T> R(q);
    const V<T> n=(axes.cast<T>()*V<T>(T(1),z[1],z[2])).normalized();
    if constexpr(distance) {
      const V<T> point=R*center.cast<T>()+Vector<T>(p)-ref.cast<T>();
      r[0]=(n.dot(point)-z[0])/T(.022);
    }
    if constexpr(normals) {
      Eigen::Map<V<T>> angle(r+(distance?1:0));
      angle=(R*normal.cast<T>()-n)/T(sigma);
    }
    return true;
  }
};
struct Pixel {
  Eigen::Isometry3d extrinsic;
  double fx,fy,cx,cy,u,v;
  template<class T> bool operator()(const T* q,const T* p,const T* l,T* r) const {
    V<T> c=extrinsic.cast<T>()*(Rotation<T>(q).conjugate()*(Vector<T>(l)-Vector<T>(p)));
    if(c.z()<T(.1)) return false;
    r[0]=(T(fx)*c.x()/c.z()+T(cx-u))/T(1.3);
    r[1]=(T(fy)*c.y()/c.z()+T(cy-v))/T(1.3);
    return true;
  }
};
struct InitialGyro {
  Vec3 mean;
  template<class T> bool operator()(const T* x,T* out) const {
    Eigen::Map<V<T>> r(out);
    r=(Vector<T>(x)-mean.cast<T>())/T(.00012);
    return true;
  }
};
// The static acceleration norm has already set the metric scale. Only
// the two transverse components are independent observations. Use the
// body-frame specific force (including accelerometer bias), not a prior
// on the front-end attitude. Rotating the world about gravity is free.
struct InitialTilt {
  Vec3 gravity,x,y;
  double sigma;
  template<class T> bool operator()(const T* q,const T* ba,T* out) const {
    const V<T> force=Vector<T>(ba)-Rotation<T>(q).conjugate()*gravity.cast<T>();
    out[0]=x.cast<T>().dot(force)/T(sigma);
    out[1]=y.cast<T>().dot(force)/T(sigma);
    return true;
  }
};

// Calibration ends before the first integration bracket. Only transfer
// its static direction if the intervening IMU samples are still quiet.
// The bridge is a gate, not a second preintegration or an observation.
static bool startupTilt(const Recording& r,Time start,InitialTilt& factor) {
  const auto& o=r.origin;
  if(!o.period || o.first>=o.last || o.last>=start || !o.acc.allFinite() || !(o.acc.norm()>0.))
    return false;
  Time last=o.last;
  double angle=0.;
  for(const auto& m:r.imu) {
    if(m.stamp<=o.last)continue;
    if(m.stamp>=start)break;
    const double rate=(m.gyro-o.gyro).norm();
    if(m.stamp<=last || m.stamp-last>maxImuGap || rate>o.max_gyro ||
       (m.acc-o.scale*o.acc).norm()>3.*o.max_std)return false;
    angle+=rate*((m.stamp-last)*1.e-9);
    last=m.stamp;
  }
  if(last==o.last || start-last>maxImuGap)return false;
  angle+=o.max_gyro*((start-last)*1.e-9);
  const double duration=(o.last-o.first)*1.e-9;
  const Vec3 direction=o.acc.normalized(),axis=direction.unitOrthogonal();
  // Match the preintegrator's continuous accelerometer noise density.
  factor={r.rig.gravity,axis,direction.cross(axis),
          std::hypot(.06/std::sqrt(duration),r.rig.gravity.norm()*angle)};
  return true;
}
// Only use quiet samples strictly before the interpolation bracket of the
// first integrated interval. The prior cannot count a preintegration twice.
size_t stationaryBias(const std::vector<Imu>& imu,Time start,const Vec3& gravity,Vec3& mean) {
  Vec3 acc=Vec3::Zero(),aa=Vec3::Zero(),gg=Vec3::Zero();
  mean.setZero();
  size_t n=0;
  Time prev=0;
  for(const auto& m:imu) {
    if(m.stamp>=start-maxImuGap) break;
    if(m.stamp<start-500000000) continue;
    if(n && (m.stamp<=prev || m.stamp-prev>maxImuGap)) return 0;
    prev=m.stamp;
    ++n;
    mean+=m.gyro; gg+=m.gyro.cwiseAbs2();
    acc+=m.acc; aa+=m.acc.cwiseAbs2();
  }
  if(n<40 || start-prev>2*maxImuGap) return 0;
  mean/=n; acc/=n;
  return mean.norm()<.01 && std::abs(acc.norm()-gravity.norm())<.15 &&
      gg.sum()/n-mean.squaredNorm()<.003*.003 && aa.sum()/n-acc.squaredNorm()<.06*.06 ? n : 0;
}
struct Heading {
  Vec3 cross;
  template<class T> bool operator()(const T* q,T* r) const {
    r[0]=cross.cast<T>().dot(Rotation<T>(q)*V<T>::UnitX())*T(1.e5);
    return true;
  }
};
bool valid(const State& a) {
  return std::abs(a.q.norm()-1)<1.e-6 && a.p.allFinite() && a.v.allFinite() &&
      a.bg.allFinite() && a.ba.allFinite();
}
void append(std::string& out,uint64_t n) {
  for(int k=0;k<8;k++) out.push_back(char(n>>(8*k)));
}
void observation(std::string& out,size_t landmark,size_t frame,const std::vector<Source>& ids) {
  append(out,landmark); append(out,frame); append(out,ids.size());
  for(auto& id:ids) {append(out,id.stamp); append(out,id.index);}
}
using Blocks=std::array<std::vector<ceres::ResidualBlockId>,3>;
std::vector<JointWindow> linearize(ceres::Problem& graph,std::vector<State>& states,const Blocks& blocks) {
  // Ceres applies the robust loss and the quaternion manifold. Its tangent
  // uses half angles. The window analysis uses physical radians instead.
  graph.SetParameterBlockVariable(states.front().p.data());
  std::map<const double*,size_t> index;
  for(size_t i=0;i<states.size();i++) index[states[i].q.coeffs().data()]=i;
  std::vector<LinearMeasurement> terms;
  for(size_t type=0;type<blocks.size();type++) for(auto id:blocks[type]) {
    std::vector<double*> parameters;
    graph.GetParameterBlocksForResidualBlock(id,&parameters);
    const int rows=graph.GetCostFunctionForResidualBlock(id)->num_residuals();
    const bool gyro=type==0 && parameters.size()==1;
    const bool tilt=type==0 && parameters.size()==2;
    const bool prior=gyro || tilt;
    LinearMeasurement m;
    m.frame=prior?0:index.at(parameters.front());
    m.kind=prior?3:type;
    m.offset=gyro?9:0;
    const size_t variables=parameters.size()-(type?1:0);
    m.J.setZero(rows,tilt?15:3*variables);
    std::vector<double> data(3*rows*parameters.size());
    std::vector<double*> jacobian;
    for(size_t j=0;j<parameters.size();j++) jacobian.push_back(data.data()+3*j*rows);
    double cost;
    if(!graph.EvaluateResidualBlock(id,true,&cost,nullptr,jacobian.data()) || !std::isfinite(cost))
      throw std::runtime_error("joint factor linearization");
    using Block=Eigen::Map<const Eigen::Matrix<double,Eigen::Dynamic,3,Eigen::RowMajor>>;
    for(size_t j=0;j<variables;j++) {
      // The new prior has two non-contiguous blocks, attitude and ba.
      // Keep the zero columns for position, velocity and gyro bias.
      const size_t col=tilt?4*j:j;
      const size_t field=gyro?3:col%5;
      m.J.middleCols<3>(3*col)=Block(jacobian[j],rows,3)*normalizedStep(field,field==0?.5:1.);
    }
    if(type) {
      m.landmark=parameters.back();
      m.L=Block(jacobian.back(),rows,3);
    }
    terms.push_back(std::move(m));
  }
  graph.SetParameterBlockConstant(states.front().p.data());
  return jointSupport(states,terms);
}

std::vector<State> referenceStates(const std::vector<State>& states,const Recording& r) {
  std::vector<State> ref;
  for(const auto& s:states) {
    auto it=std::lower_bound(r.frames.begin(),r.frames.end(),s.stamp,[](const State& a,Time t){return a.stamp<t;});
    if(it==r.frames.end() || it->stamp!=s.stamp) throw std::runtime_error("missing B reference");
    ref.push_back(*it);
  }
  return ref;
}
} // namespace

bool compatible(const Plane& a,const Vec3& center,const Vec3& normal) {
  const Vec3 shift=center-a.origin;
  return std::abs(a.normal.dot(normal))>.977 && std::abs(a.normal.dot(shift))<.08 &&
         std::abs(normal.dot(shift))<.095 && shift.norm()<1.9;
}

static Report solveGraph(Bundle& bundle,const std::vector<Imu>& imu,const Rig& rig,int maxIterations,
                         const Recording* replay) {
  auto& states=bundle.states;
  if(states.size()<2 || !std::all_of(states.begin(),states.end(),valid) || !rig.gravity.allFinite())
    throw std::runtime_error("incomplete or invalid initial states");
  Report report;
  const std::string variant=replay?replay->profile.variant:"";
  const bool shared=variant=="C2",normals=variant!="C3n";
  const bool guarded=replay && replay->profile.guarded();
  std::string planes,images;
  if(replay) {
    initializeBiases(states,*replay);
    if(variant=="C5") connectSurfaces(bundle,report);
    std::string initial;
    for(const auto& s:states) {
      append(initial,s.stamp);
      for(const auto* bias:{&s.bg,&s.ba}) for(int j=0;j<3;++j) {
        uint64_t bits;
        std::memcpy(&bits,bias->data()+j,sizeof(bits));
        append(initial,bits);
      }
    }
    report.initial_bias_sha256=sha256Bytes(initial);
  }
  ceres::Problem graph;
  Blocks blocks;
  auto order=std::make_shared<ceres::ParameterBlockOrdering>();
  for(auto& a:states) {
    graph.AddParameterBlock(a.q.coeffs().data(),4,new ceres::EigenQuaternionManifold);
    order->AddElementToGroup(a.q.coeffs().data(),1);
    for(auto* x:{&a.p,&a.v,&a.bg,&a.ba}) {
      if(shared && &a!=&states.front() && (x==&a.bg || x==&a.ba)) continue;
      graph.AddParameterBlock(x->data(),3);
      order->AddElementToGroup(x->data(),1);
    }
  }
  auto& root=states.front();
  graph.SetParameterBlockConstant(root.p.data());
  const Vec3 cross=Vec3::UnitZ().cross(root.q*Vec3::UnitX());
  if(cross.norm()<1.e-3) throw std::runtime_error("undefined initial heading");
  graph.AddResidualBlock(new ceres::AutoDiffCostFunction<Heading,1,4>(new Heading{cross.normalized()}),
                         nullptr,root.q.coeffs().data());

  Support support;
  Vec3 mean;
  if(replay) {
    if(!replay->origin.count || replay->origin.last>=root.stamp)
      throw std::runtime_error("invalid IMU initialization prior");
    mean=replay->origin.gyro;
    report.stationary=replay->origin.count;
  } else report.stationary=stationaryBias(imu,root.stamp,rig.gravity,mean);
  if(report.stationary)
    blocks[0].push_back(graph.AddResidualBlock(new ceres::AutoDiffCostFunction<InitialGyro,3,3>(
        new InitialGyro{mean}),nullptr,root.bg.data()));
  InitialTilt tilt;
  // Identical for every calibrated replay, including frozen controls.
  if(replay && startupTilt(*replay,root.stamp,tilt)) {
    report.stationary_tilt_sigma=tilt.sigma;
    blocks[0].push_back(graph.AddResidualBlock(new ceres::AutoDiffCostFunction<InitialTilt,2,4,3>(
        new InitialTilt(tilt)),nullptr,root.q.coeffs().data(),root.ba.data()));
  }
  for(size_t i=1;i<states.size();i++) {
    auto& a=states[i-1]; auto& b=states[i];
    if(!support.insert({{Source::Inertial,a.stamp,b.stamp}}))
      throw std::runtime_error("duplicate inertial interval");
    auto* factor=new Inertial(a,b.stamp,imu,replay!=nullptr,shared);
    factor->gravity=rig.gravity;
    auto* cost=new ceres::DynamicAutoDiffCostFunction<Inertial>(factor);
    std::vector<double*> parameters;
    for(auto* s:{&a,&b}) {
      cost->AddParameterBlock(4); parameters.push_back(s->q.coeffs().data());
      for(auto* x:{&s->p,&s->v}) {cost->AddParameterBlock(3); parameters.push_back(x->data());}
      if(shared && s==&b) continue;
      auto& bias=shared?root:*s;
      for(auto* x:{&bias.bg,&bias.ba}) {cost->AddParameterBlock(3); parameters.push_back(x->data());}
    }
    cost->SetNumResiduals(shared?9:15);
    blocks[0].push_back(graph.AddResidualBlock(cost,nullptr,parameters));
  }
  std::vector<Matrix> info(states.size(),Matrix::Zero());
  std::vector<std::vector<ceres::ResidualBlockId>> local(states.size());
  std::vector<std::vector<double>> angularScale(states.size());
  // Reject repeated raw samples and orphan tracks before computing any
  // group size. A rejected duplicate must never dilute retained weights.
  std::vector<std::vector<PlaneFactor>> selected(bundle.planes.size());
  for(size_t i=0;i<bundle.planes.size();i++) {
    const auto& plane=bundle.planes[i];
    if(plane.measurements.size()<2) continue;
    std::vector<Support::Observation> observations;
    for(const auto& m:plane.measurements) observations.push_back({m.index,&m.support});
    for(auto id:support.independent(observations,2))
      selected[i].push_back({&plane.measurements[id]});
  }
  if(guarded) weightNormals(selected,report);
  for(size_t i=0;i<bundle.planes.size();i++) {
    if(selected[i].empty()) continue;
    auto& plane=bundle.planes[i];
    Matrix axes;
    axes.col(0)=plane.normal;
    axes.col(1)=plane.normal.unitOrthogonal();
    axes.col(2)=axes.col(0).cross(axes.col(1));
    for(const auto& factor:selected[i]) {
      const auto& m=*factor.observation;
      auto& s=states.at(m.index);
      if(replay) observation(planes,i,m.index,m.support);
      if(replay) for(auto& source:m.support) {
        if(source.kind!=Source::Laser || source.index<0) throw std::runtime_error("plane source type");
        auto& mask=report.laser_support[source.stamp];
        if(mask.size()<=size_t(source.index)) mask.resize(source.index+1,false);
        mask[source.index]=true;
      }
      ceres::CostFunction* cost;
      if(normals && !guarded)
        cost=new ceres::AutoDiffCostFunction<Survey<true>,4,4,3,3>(
            new Survey<true>{m.center,m.normal,plane.origin,axes,factor.sigma});
      else
        cost=new ceres::AutoDiffCostFunction<Survey<false>,1,4,3,3>(
            new Survey<false>{m.center,m.normal,plane.origin,axes});
      blocks[1].push_back(graph.AddResidualBlock(cost,new ceres::HuberLoss(2.5),s.q.coeffs().data(),
                                               s.p.data(),plane.correction.data()));
      order->AddElementToGroup(plane.correction.data(),0);
      local[m.index].push_back(blocks[1].back());
      if(guarded) {
        // Average robust costs, not raw residuals: multiplying sigma by
        // sqrt(N) would move the Huber knee and change the range weights.
        auto* angle=new ceres::AutoDiffCostFunction<Survey<true,false>,3,4,3,3>(
            new Survey<true,false>{m.center,m.normal,plane.origin,axes,factor.sigma});
        auto* loss=new ceres::ScaledLoss(new ceres::HuberLoss(2.5),factor.weight,ceres::TAKE_OWNERSHIP);
        blocks[1].push_back(graph.AddResidualBlock(angle,loss,s.q.coeffs().data(),
                                                 s.p.data(),plane.correction.data()));
        local[m.index].push_back(blocks[1].back());
        angularScale[m.index].push_back(factor.sigma/normalSigma);
      }
      ++report.plane;
      info[m.index]+=plane.normal*plane.normal.transpose();
    }
  }
  for(auto& track:bundle.tracks) {
    if(track.measurements.size()<3) continue;
    std::vector<std::vector<Source>> sources(track.measurements.size());
    std::vector<Support::Observation> observations;
    for(size_t j=0;j<track.measurements.size();j++) {
      auto& m=track.measurements[j];
      sources[j].push_back(m.support);
      observations.push_back({m.index,&sources[j]});
    }
    for(auto id:support.independent(observations,3)) {
      auto& m=track.measurements[id];
      if(replay) observation(images,&track-bundle.tracks.data(),m.index,sources[id]);
      if(variant=="C3v") continue;
      auto& s=states.at(m.index);
      auto* cost=new ceres::AutoDiffCostFunction<Pixel,2,4,3,3>(
          new Pixel{rig.camera_imu,rig.fx,rig.fy,rig.cx,rig.cy,m.u,m.v});
      blocks[2].push_back(graph.AddResidualBlock(cost,new ceres::CauchyLoss(2.),s.q.coeffs().data(),
                                               s.p.data(),track.world.data()));
      order->AddElementToGroup(track.world.data(),0);
    }
  }
  report.duplicates.insert(report.duplicates.end(),support.conflicts().begin(),support.conflicts().end());
  report.inertial=states.size()-1; report.vision=blocks[2].size();
  report.normal=normals?report.plane:0;
  if(replay) {
    report.plane_sha256=sha256Bytes(planes);
    report.vision_sha256=sha256Bytes(images);
    report.association_sha256=sha256Bytes(report.plane_sha256+report.vision_sha256);
    std::string{}.swap(planes);
  }
  if(report.plane<4 && report.vision<6) throw std::runtime_error("missing cross-frame observations");
  for(size_t i=0;i<states.size();i++) {
    Eigen::SelfAdjointEigenSolver<Matrix> spectrum(info[i]);
    const auto& lambda=spectrum.eigenvalues();
    for(int j=0;j<3;j++) {
      const double ratio=lambda[j]/std::max(1.,lambda[2]);
      if(ratio<.015) report.weak.push_back({states[i].stamp,spectrum.eigenvectors().col(j),ratio});
    }
  }
  auto cost=[&] {
    Vec3 result=Vec3::Zero();
    for(int k=0;k<3;k++) {
      if(blocks[k].empty()) continue;
      ceres::Problem::EvaluateOptions options;
      options.residual_blocks=blocks[k];
      if(!graph.Evaluate(options,&result[k],nullptr,nullptr,nullptr) || !std::isfinite(result[k]))
        throw std::runtime_error("invalid measurement residual");
    }
    return result;
  };
  report.initial=cost();
  std::vector<State> reference,before;
  std::vector<Vec3> old_planes,old_tracks;
  if(guarded) {
    reference=referenceStates(states,*replay);
    before=states;
    report.windows=linearize(graph,states,blocks);
    for(auto& p:bundle.planes) old_planes.push_back(p.correction);
    for(auto& v:bundle.tracks) old_tracks.push_back(v.world);
  }
  ceres::Solver::Options options;
  options.num_threads=2;
  options.max_num_iterations=maxIterations;
  options.linear_solver_type=ceres::SPARSE_SCHUR;
  options.sparse_linear_algebra_library_type=ceres::EIGEN_SPARSE;
  options.linear_solver_ordering=order;
  options.function_tolerance=1.e-6;
  ceres::Solver::Summary summary;
  ceres::Solve(options,&graph,&summary);
  if(shared) for(auto& s:states) {s.bg=root.bg; s.ba=root.ba;}
  report.termination=summary.BriefReport();
  if(guarded && summary.IsSolutionUsable()) {
    // Interpolate the joint solution before imposing the weak-mode bounds.
    // Scaling an already clipped end point also shrinks admissible motion
    // at short steps and leaves landmarks on a different trajectory.
    const Eigen::VectorXd proposal=correction(states,reference);
    for(auto& w:report.windows)
      w.proposed=w.modes.transpose()*proposal.segment(15*w.first,w.modes.rows());
    const Eigen::VectorXd start=correction(before,reference);
    std::vector<Vec3> planes,tracks;
    for(auto& p:bundle.planes) planes.push_back(p.correction);
    for(auto& v:bundle.tracks) tracks.push_back(v.world);
    // Each outer solve relinearizes against its own associations. Limit
    // the entire update from B, including the preceding outer correction.
    bool accepted=false;
    for(double step=1.;step>=1./4096;step*=.5) {
      auto windows=report.windows;
      Eigen::VectorXd delta=start+step*(proposal-start);
      // Gauge restoration after the SO(3) retraction is nonlinear. Its
      // small second-order displacement can push a saturated mode back
      // outside the ball. Reproject before deciding to halve the step.
      bool feasible=false;
      for(int pass=0;pass<12 && !feasible;pass++) {
        retract(constrain(delta,windows),reference,states);
        delta=correction(states,reference);
        feasible=true;
        for(auto& w:report.windows) {
          w.accepted=w.modes.transpose()*delta.segment(15*w.first,w.modes.rows());
          feasible&=w.accepted.head(w.nullity).norm()<=1.e-7 &&
                    w.accepted.tail(w.accepted.size()-w.nullity).norm()<=weakLimit+1.e-7;
        }
      }
      if(!feasible) continue;
      for(size_t i=0;i<planes.size();i++)
        bundle.planes[i].correction=old_planes[i]+step*(planes[i]-old_planes[i]);
      for(size_t i=0;i<tracks.size();i++)
        bundle.tracks[i].world=old_tracks[i]+step*(tracks[i]-old_tracks[i]);
      double value;
      if(!graph.Evaluate({},&value,nullptr,nullptr,nullptr) || !std::isfinite(value) ||
         value>report.initial.sum()+1.e-7) continue;
      // Compare the same robust factors at this round's fixed associations.
      // A large inertial improvement cannot pay for worse geometry. Never
      // use the withheld echoes to decide whether an update is admissible.
      const Vec3 candidate=cost();
      if(candidate[1]>report.initial[1]+1.e-7 || candidate[2]>report.initial[2]+1.e-7) {
        ++report.geometry_rejected;
        continue;
      }
      report.step=step; accepted=true; break;
    }
    if(!accepted) throw std::runtime_error("no supported descent after cumulative projection; geometry rejected "+
                                          std::to_string(report.geometry_rejected)+" steps");
    Curve checked(states,imu,rig.gravity);
  }
  report.cost=cost();
  report.converged=summary.termination_type==ceres::CONVERGENCE && summary.IsSolutionUsable() &&
      std::all_of(states.begin(),states.end(),valid) && summary.final_cost<=summary.initial_cost+1.e-8;
  if(!report.converged) throw std::runtime_error("rejected solve: "+summary.FullReport());
  // Post-fit acceptance uses unrobustified whitened residuals and an
  // independent full-rank normal matrix. Damping is never counted as support.
  for(size_t i=0;i<states.size();i++) {
    const size_t observations=guarded?angularScale[i].size():local[i].size();
    if(observations<10) continue;
    auto lambda=Eigen::SelfAdjointEigenSolver<Matrix>(info[i]).eigenvalues().eval();
    if(lambda[0]<.015*lambda[2]) continue;
    ceres::Problem::EvaluateOptions opts;
    opts.apply_loss_function=false;
    opts.residual_blocks=local[i];
    double sum;
    std::vector<double> residuals;
    if(!graph.Evaluate(opts,&sum,guarded?&residuals:nullptr,nullptr,nullptr)) continue;
    if(guarded) {
      // Weighting changes optimization only. Test export quality at the
      // original angular noise floor even when the fit discounted a patch.
      if(residuals.size()!=4*angularScale[i].size())
        throw std::runtime_error("plane quality residual count");
      sum=0.;
      for(size_t j=0;j<residuals.size();j++) {
        const double r=j%4?residuals[j]*angularScale[i][j/4]:residuals[j];
        sum+=.5*r*r;
      }
    }
    if(sum<4.*observations) report.trusted.insert(states[i].stamp);
  }
  return report;
}
Report solve(Bundle& b,const std::vector<Imu>& imu,const Rig& rig,int iterations) {
  return solveGraph(b,imu,rig,iterations,nullptr);
}
Report solve(Bundle& b,const Recording& r,int iterations) {
  return solveGraph(b,r.imu,r.rig,iterations,r.profile.enabled()?&r:nullptr);
}
} // namespace sa_offline
