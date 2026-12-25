// SPDX-License-Identifier: GPL-2.0-only
#include "recovery_window.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

namespace yh_livo {
namespace {
using Eigen::Index;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

bool symmetric(const MatrixXd& p) {
  return p.rows()==p.cols() && p.allFinite() && p.isApprox(p.transpose(),1e-9);
}

bool positive(const MatrixXd& p) {
  return symmetric(p) && Eigen::LLT<MatrixXd>(p).info()==Eigen::Success;
}

// Exact cloning can make the joint covariance singular. Only the current
// state block and measurement covariances must admit Cholesky factors.
bool semidefinite(const MatrixXd& p) {
  if (!symmetric(p)) return false;
  Eigen::SelfAdjointEigenSolver<MatrixXd> eig(p,Eigen::EigenvaluesOnly);
  return eig.info()==Eigen::Success && eig.eigenvalues().minCoeff()>=-1e-10*p.norm();
}

struct Factor {
  const RelativeObservation* obs;
  MatrixXd H;
  bool selected = false;
};

// Whiten using the propagated *joint* innovation. Project onto just the
// image-space column span of observable weak translations. Other residual
// components cannot increase either the statistic or its degrees of freedom.
bool incrementStatistic(const Factor& factor, const MatrixXd& prior,
                        const Matrix3d& weak, int& rank, double& nis) {
  const auto& z=*factor.obs;
  Eigen::LLT<MatrixXd> llt(factor.H*prior*factor.H.transpose()+z.noise);
  if (llt.info()!=Eigen::Success) return false;
  const MatrixXd D=llt.matrixL().solve(z.current.rightCols(3)*weak);
  const VectorXd r=llt.matrixL().solve(z.residual);
  const Matrix3d gram=D.transpose()*D;
  if (!gram.allFinite() || !r.allFinite()) return false;
  Eigen::SelfAdjointEigenSolver<Matrix3d> eig(gram);
  if (eig.info()!=Eigen::Success) return false;
  const Vector3d b=eig.eigenvectors().transpose()*D.transpose()*r;
  rank=0;
  nis=0.;
  for (int k=0; k<3; ++k) {
    const double s=eig.eigenvalues()(k);
    if (s<=1e-10*eig.eigenvalues()(2)) continue;
    nis+=b(k)*b(k)/s;
    ++rank;
  }
  return std::isfinite(nis);
}

bool applyFactor(const Factor& factor, MatrixXd& p, VectorXd* mean=nullptr) {
  const auto& z=*factor.obs;
  const MatrixXd cross=p*factor.H.transpose();
  Eigen::LLT<MatrixXd> llt(factor.H*cross+z.noise);
  if (llt.info()!=Eigen::Success) return false;
  const MatrixXd K=llt.solve(cross.transpose()).transpose();
  if (mean) *mean-=K*(z.residual+factor.H*(*mean));
  p-=K*cross.transpose();
  p=.5*(p+p.transpose()).eval();
  return p.allFinite();
}

double weakVariance(const MatrixXd& p,const Matrix3d& weak) {
  return (weak*p.block<3,3>(3,3)).trace();
}

// Rank by normalized marginal gain per residual row. A separate covariance
// is used for ranking so that the estimation pass always starts from base.
bool select(std::vector<Factor>& factors, const MatrixXd& base, const Matrix3d& weak,
            std::size_t limit, std::vector<std::size_t>& order) {
  MatrixXd ranked=base;
  const double variance=weakVariance(base,weak);
  if (variance<=0.) return true;
  size_t used[3]={};
  while (order.size()<limit) {
    std::size_t best=factors.size();
    double best_score=0.;
    for (std::size_t i=0; i<factors.size(); ++i) {
      const auto& f=factors[i];
      if (f.selected || (f.obs->kind && used[f.obs->kind]>=12)) continue;
      const MatrixXd HP=f.H*ranked;
      Eigen::LLT<MatrixXd> llt(HP*f.H.transpose()+f.obs->noise);
      if (llt.info()!=Eigen::Success) return false;
      const MatrixXd d=llt.matrixL().solve(HP.middleCols(3,3)*weak);
      const double score=d.squaredNorm()/(variance*f.H.rows());
      if (!std::isfinite(score)) return false;
      if (score>best_score+1e-12) {
        best=i;
        best_score=score;
      }
    }
    if (best==factors.size()) break;
    if (!applyFactor(factors[best],ranked)) return false;
    ++used[factors[best].obs->kind];
    factors[best].selected=true;
    order.push_back(best);
  }
  return true;
}

// Removing a frame loses only its remaining independent evidence after
// conditioning on other frames. These trial reductions are never committed.
bool remainingGain(const std::vector<Factor>& factors,const MatrixXd& p,
                   const Matrix3d& weak,double variance,RecoveryUpdate& out) {
  if (variance<=0.) return true;
  MatrixXd all=p;
  for (const auto& f : factors) {
    if (f.selected) continue;
    if (f.obs->history.size()) out.remaining_gain.emplace(f.obs->reference,0.);
    if (!applyFactor(f,all)) return false;
  }
  for (auto& entry : out.remaining_gain) {
    MatrixXd without=p;
    for (const auto& f : factors) {
      if (f.selected || f.obs->reference==entry.first) continue;
      if (!applyFactor(f,without)) return false;
    }
    const double gain=(weakVariance(without,weak)-weakVariance(all,weak))/variance;
    if (!std::isfinite(gain)) return false;
    if (gain>1e-12) entry.second=gain;
  }
  return true;
}
} // namespace

void RecoveryWindow::clear() {
  *this=RecoveryWindow{};
}

bool RecoveryWindow::drop(std::uint64_t id) {
  const auto it=std::find_if(clones_.begin(),clones_.end(),[id](const auto& c){return c.id==id;});
  if (it==clones_.end()) return false;
  // Marginalization selects the retained rows and columns, without fixing
  // the discarded pose or conditioning on any additional measurement.
  const Index before=n_+6*(it-clones_.begin()), after=covariance_.rows()-before-6;
  MatrixXd reduced(before+after,before+after);
  reduced << covariance_.topLeftCorner(before,before), covariance_.topRightCorner(before,after),
             covariance_.bottomLeftCorner(after,before), covariance_.bottomRightCorner(after,after);
  covariance_.swap(reduced);
  consumed_.erase(id);
  clones_.erase(it);
  return true;
}

bool RecoveryWindow::propagate(const MatrixXd& prior, const MatrixXd& transition,
                               double stamp, double max_age) {
  const Index n=prior.rows();
  if (pending_ || n<6 || !std::isfinite(stamp) || !std::isfinite(max_age) || max_age<=0. ||
      (n_ && (stamp<=stamp_ || n_!=n)) || transition.rows()!=n || transition.cols()!=n ||
      !transition.allFinite() || !positive(prior)) {
    clear();
    return false;
  }
  while (!clones_.empty() && stamp-clones_.front().stamp>max_age) drop(clones_.front().id);
  if (clones_.empty()) {
    covariance_=prior;
  } else {
    const Index m=covariance_.rows()-n;
    const MatrixXd cross=transition*covariance_.topRightCorner(n,m);
    covariance_.topRightCorner(n,m)=cross;
    covariance_.bottomLeftCorner(m,n)=cross.transpose();
    covariance_.topLeftCorner(n,n)=prior;
    if (!semidefinite(covariance_)) {
      clear();
      return false;
    }
  }
  n_=n;
  stamp_=stamp;
  pending_=true;
  return true;
}

RecoveryUpdate RecoveryWindow::update(const MatrixXd& base_covariance, const VectorXd& base_dx,
    const std::vector<RelativeObservation>& observations,const Matrix3d& weak,bool increment,
    std::size_t max_candidates, std::size_t max_accepted, bool left_multiply) {
  if (!pending_ || base_covariance.rows()!=n_ || !positive(base_covariance) ||
      base_dx.size()!=n_ || !base_dx.allFinite() || !weak.allFinite() ||
      !weak.isApprox(weak.transpose(),1e-8) || !(weak*weak).isApprox(weak,1e-8)) return {};

  // Preserve p(history|current) through the conventional current-only solve.
  // A = P_hx P_xx^-1, so the history mean shifts by A*dx, and its covariance
  // changes by A*(P_base-P_xx)*A^T. No inverse of a singular joint prior.
  const Index total=covariance_.rows(), m=total-n_;
  MatrixXd p=covariance_;
  VectorXd mean(total);
  p.topLeftCorner(n_,n_)=base_covariance;
  mean.head(n_)=base_dx;
  if (m) {
    const auto prior=covariance_.topLeftCorner(n_,n_);
    Eigen::LLT<MatrixXd> llt(prior);
    if (llt.info()!=Eigen::Success) return {};
    const MatrixXd A=llt.solve(covariance_.topRightCorner(n_,m)).transpose();
    mean.tail(m)=A*base_dx;
    p.topRightCorner(n_,m)=base_covariance*A.transpose();
    p.bottomLeftCorner(m,n_)=p.topRightCorner(n_,m).transpose();
    p.bottomRightCorner(m,m)+=A*(base_covariance-prior)*A.transpose();
  }

  RecoveryUpdate result;
  std::vector<Factor> factors;
  std::set<std::uint64_t> seen;
  for (const auto& entry : consumed_) seen.insert(entry.second.begin(),entry.second.end());
  size_t proposed[3]={};
  const std::size_t count=std::min(max_candidates,observations.size());
  for (std::size_t i=0; i<count && !weak.isZero(); ++i) {
    const auto& z=observations[i];
    if(z.kind<0 || z.kind>2 || (z.kind && ++proposed[z.kind]>64)) continue;
    const bool current_only=z.reference==0 && z.history.rows()==0 && z.history.cols()==0;
    const auto it=std::find_if(clones_.begin(),clones_.end(),[&](const auto& c){return c.id==z.reference;});
    if ((!current_only && it==clones_.end()) || !z.source || !seen.insert(z.source).second) continue;
    const Index rows=z.residual.size();
    if (rows<=0 || z.current.rows()!=rows || z.noise.rows()!=rows || z.current.cols()!=6 ||
        (!current_only && (z.history.rows()!=rows || z.history.cols()!=6)) || !z.residual.allFinite() ||
        !z.current.allFinite() || !z.history.allFinite() || !positive(z.noise)) return {};
    Factor f{&z,MatrixXd::Zero(rows,total)};
    f.H.leftCols(6)=z.current;
    if (!current_only) f.H.middleCols(n_+6*(it-clones_.begin()),6)=z.history;
    if(z.kind) {
      if(current_only || rows>3 || (z.current.rightCols(3)*weak).norm()<.15) continue;
      constexpr double threshold[]={0.,6.6348966010,9.2103403720,11.3448667301};
      const MatrixXd S=f.H*covariance_*f.H.transpose()+z.noise;
      Eigen::LLT<MatrixXd> factor(S);
      if(factor.info()!=Eigen::Success) return {};
      if(z.residual.dot(factor.solve(z.residual))>threshold[rows]) {++result.conflicts;continue;}
    }
    if (increment && !current_only) {
      // 99th percentiles of chi-square with 1, 2 and 3 degrees of freedom.
      constexpr double thresholds[]={0.,6.6348966010,9.2103403720,11.3448667301};
      int rank;
      double nis;
      if (!incrementStatistic(f,covariance_,weak,rank,nis)) return {};
      if (!rank) continue;
      result.innovation=std::max(result.innovation,nis);
      if (nis>thresholds[rank]) {
        ++result.conflicts;
        continue;
      }
    }
    factors.push_back(std::move(f));
  }
  std::sort(factors.begin(),factors.end(),[](const auto& a,const auto& b){
    return a.obs->source<b.obs->source;
  });
  const double variance=weakVariance(p,weak);
  std::vector<std::size_t> order;
  if (!select(factors,p,weak,max_accepted,order)) return {};
  for (const auto index : order) {
    const double before=weakVariance(p,weak);
    if (!applyFactor(factors[index],p,&mean)) return {};
    const double decrease=before-weakVariance(p,weak);
    const auto& obs=*factors[index].obs;
    if(obs.kind) result.contribution[obs.source]=decrease;
    if(obs.kind==1) result.structure_gain+=decrease;
    if(obs.kind==2) result.intensity_gain+=decrease;
    if (!obs.kind && obs.reference) result.visual_gain+=decrease;
    else result.laser_gain+=decrease;
    result.accepted.push_back(factors[index].obs->source);
  }
  if (!mean.allFinite() || !semidefinite(p) || !positive(p.topLeftCorner(n_,n_)) ||
      !remainingGain(factors,p,weak,variance,result)) return {};
  if (variance>0.) result.gain=(variance-weakVariance(p,weak))/variance;
  result.dx=mean.head(n_);
  result.covariance=p.topLeftCorner(n_,n_);

  auto updated=clones_;
  for (std::size_t i=0; i<updated.size(); ++i) {
    const Index offset=n_+6*i;
    auto& clone=updated[i];
    const Vector3d angle=mean.segment<3>(offset);
    if (angle.norm()>0.) {
      const Matrix3d delta=Eigen::AngleAxisd(angle.norm(),angle.normalized()).toRotationMatrix();
      clone.rotation=left_multiply ? delta*clone.rotation : clone.rotation*delta;
    }
    clone.position+=mean.segment<3>(offset+3);
    if (!clone.rotation.allFinite() || !clone.position.allFinite()) return {};
  }
  for (const auto index : order) {
    const auto& z=*factors[index].obs;
    if (z.history.size()) consumed_[z.reference].insert(z.source);
  }
  covariance_.swap(p);
  clones_.swap(updated);
  pending_=false;
  result.ok=true;
  return result;
}

bool RecoveryWindow::setGain(std::uint64_t id,double gain) {
  if (!std::isfinite(gain) || gain<0.) return false;
  for (auto& clone : clones_) {
    if (clone.id!=id) continue;
    clone.gain=gain;
    return true;
  }
  return false;
}

bool RecoveryWindow::retain(std::uint64_t id,const Matrix3d& rotation,const Vector3d& position,
                            double gain,std::size_t capacity,bool joint) {
  if (!n_ || pending_ || !capacity || !std::isfinite(gain) || gain<0. ||
      !position.allFinite() || !rotation.allFinite() ||
      !(rotation.transpose()*rotation).isApprox(Matrix3d::Identity(),1e-6) ||
      rotation.determinant()<=0.) return false;
  for (const auto& c : clones_) if (c.id==id || c.stamp==stamp_) return false;
  while (clones_.size()>=capacity) {
    auto remove=clones_.begin();
    if (joint) {
      // Stable acquisition order breaks equal-gain ties in favor of the
      // newest reference, which may seed a new track on the next event.
      remove=std::min_element(clones_.begin(),clones_.end(),
          [](const auto& a,const auto& b){return a.gain<b.gain;});
      if (remove->gain>gain) return false;
    }
    drop(remove->id);
  }
  const Index n=covariance_.rows();
  MatrixXd augmented(n+6,n+6);
  augmented << covariance_, covariance_.leftCols(6),
               covariance_.topRows(6), covariance_.topLeftCorner(6,6);
  covariance_.swap(augmented);
  clones_.push_back({id,stamp_,gain,rotation,position});
  return true;
}
} // namespace yh_livo
