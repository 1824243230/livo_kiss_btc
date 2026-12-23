/*
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * saif.cpp — Subspace-Aware Information Fusion (SAIF) implementation.
 * See saif.h for the algorithm description and conventions.
 */

#include "saif.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

FusedInfo6 saifFuse(const InfoForm6 &LambdaL, const InfoForm6 &LambdaV, const double q, const double sigma_min,
                    const Eigen::Matrix<double, 6, 6> *prior_pose_info)
{
  FusedInfo6 out;
  out.eigenvals.resize(6);
  out.gate_weights.resize(6);
  out.Lambda_f.setZero();
  out.b_f.setZero();
  if (!LambdaL.Lambda.allFinite() || !LambdaL.b.allFinite() ||
      !LambdaV.Lambda.allFinite() || !LambdaV.b.allFinite() ||
      !std::isfinite(q) || !std::isfinite(sigma_min)) return out;

  // Joint information matrix / vector (Eq. 33–34)
  InfoForm6 sum = LambdaL;
  sum.addScaled(LambdaV, q);

  // SelfAdjointEig of the 6×6 joint information matrix (ascending λk)
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(sum.Lambda);
  if (es.info() != Eigen::Success) return out;
  const Eigen::Matrix<double, 6, 6> U = es.eigenvectors();
  const Eigen::Matrix<double, 6, 1> lambda = es.eigenvalues();

  // Project the information vector into the joint eigenbasis (Eq. 34)
  Eigen::Matrix<double, 6, 1> b_prime = U.transpose() * sum.b;

  const double sigma_min_safe = std::max(sigma_min, 1e-6);
  Eigen::Matrix<double, 6, 1> lambda_tilde;
  Eigen::Matrix<double, 6, 1> b_tilde_prime;

  for (int k = 0; k < 6; k++)
  {
    // Clamp tiny negative eigenvalues from numerical noise
    const double lam = std::max(lambda(k), 0.0);
    const double sqrt_lam = std::sqrt(lam);

    // Linear-clamp soft gate (Eq. 35).  Diagnostic: relative-prior gate —
    // attenuate the measurement where its information is weaker than the IMU
    // prior's in the same direction (the prior supplies the natural scale).
    double g = std::min(sqrt_lam / sigma_min_safe, 1.0);
    if (prior_pose_info != nullptr)
    {
      const double lam_prior = std::max((U.transpose() * (*prior_pose_info) * U)(k, k), 0.0);
      const double rel = (lam_prior > 1e-12) ? std::sqrt(lam / lam_prior) : 1.0;
      g = std::min(rel, 1.0);
    }

    // Gate the eigenvalue and the projected information vector (Eq. 36)
    lambda_tilde(k) = g * lam;
    b_tilde_prime(k) = g * b_prime(k);

    out.eigenvals[k] = lam;
    out.gate_weights[k] = g;
  }

  // Rotate back to the pose error basis (Eq. 37) — PSD by construction
  out.Lambda_f = U * lambda_tilde.asDiagonal() * U.transpose();
  out.b_f = U * b_tilde_prime;
  out.ok = out.Lambda_f.allFinite() && out.b_f.allFinite();

  return out;
}

namespace {
using M6 = Eigen::Matrix<double,6,6>;
using V6 = Eigen::Matrix<double,6,1>;

bool positiveSpectrum(const Eigen::SelfAdjointEigenSolver<M6>& eig) {
  return eig.info()==Eigen::Success && eig.eigenvalues().allFinite() &&
         eig.eigenvalues()[0]>=-1e-10*std::max(1.,eig.eigenvalues()[5]);
}
}

bool PlaneSupport6::add(size_t source, const Eigen::Vector3d& position_m,
                        const V6& h, double residual, double variance,
                        const M6& marginal, double chi2) {
  if (!(variance>0.) || !std::isfinite(variance) || !h.allFinite() ||
      !position_m.allFinite() || position_m.cwiseAbs().maxCoeff()>1e8) return false;
  const double predicted = variance+h.dot(marginal*h);
  const double nis = residual*residual/predicted;
  if (!(predicted>0.) || !std::isfinite(predicted) || !(nis<=chi2) ||
      !sources_.insert(source).second) return false;
  // A sign flip of the plane normal must not create an independent patch.
  Eigen::Index axis;
  Eigen::Vector3d n = h.tail<3>();
  n.cwiseAbs().maxCoeff(&axis);
  if (n[axis]<0.) n=-n;
  auto& patch = patches_[{int(std::floor(position_m.x()*2)),int(std::floor(position_m.y()*2)),
                          int(std::floor(position_m.z()*2)),int(axis)}];
  ++patch.count;
  patch.normals+=n;
  innovations_+=nis;
  // The prior is used for the innovation test only. Huber weighting keeps
  // a large residual from becoming overly influential under a loose prior.
  const double robust = std::min(1.,1.5/std::sqrt(std::max(nis,1e-12)));
  patch.info.accumulate(h,robust/variance,residual);
  return true;
}

InfoForm6 PlaneSupport6::combined(double& normal_variance) const {
  InfoForm6 sum;
  double variance=0., weights=0.;
  for(const auto& entry:patches_) {
    const Patch& p=entry.second;
    const double effective=std::min(p.count,8);
    sum.addScaled(p.info,effective/p.count);
    // The mean resultant length estimates within-patch angular dispersion.
    // Limit the effect of a single cell containing a corner.
    if(p.count>1) {
      variance+=effective*std::min(.01,std::max(0.,1.-(p.normals/p.count).squaredNorm()));
      weights+=effective;
    }
  }
  const double nominal=.5*M_PI/180.;
  normal_variance=std::max(nominal*nominal,variance/std::max(1.,2.*weights));
  return sum;
}

double FusedInfo6::minimumLidarGate(double tau) const {
  // Only recovery candidates need this spectrum, after the final iteration.
  if(!ok || geometric_rank!=6 || !(tau>0.) || !std::isfinite(tau) ||
     !whitened_lidar.allFinite()) return 0.;
  const Eigen::SelfAdjointEigenSolver<M6> eig(whitened_lidar,Eigen::EigenvaluesOnly);
  if(!positiveSpectrum(eig)) return 0.;
  const auto& values=eig.eigenvalues();
  if(values[0]<=1e-12*std::max(1.,values[5])) return 0.;
  return std::min(1.,std::sqrt(values[0]/tau));
}

FusedInfo6 saifObservable(const PlaneSupport6& geometry, const InfoForm6& visual,
                          double q, const M6& marginal, double tau,
                          double reference_length, double lidar_scale) {
  FusedInfo6 out;
  out.Lambda_f.setZero();
  out.b_f.setZero();
  out.supports=geometry.supports();
  out.mean_innovation=geometry.meanInnovation();
  if(!marginal.allFinite() || !marginal.isApprox(marginal.transpose(),1e-9) ||
     !(q>=0.) || !std::isfinite(q) || !(tau>0.) || !std::isfinite(tau) ||
     !(reference_length>0.) || !std::isfinite(reference_length) ||
     !(lidar_scale>=0.) || !std::isfinite(lidar_scale)) return out;
  Eigen::LLT<M6> factor(marginal);
  if(factor.info()!=Eigen::Success) return out;
  const M6 L=factor.matrixL();
  if(q>0. && (!visual.Lambda.allFinite() || !visual.b.allFinite() ||
              !visual.Lambda.isApprox(visual.Lambda.transpose(),1e-9) ||
              !positiveSpectrum(Eigen::SelfAdjointEigenSolver<M6>(visual.Lambda)))) return out;

  // Filter geometry in physical units before combining independent visual
  // evidence. D maps unitless pose coordinates into the estimator tangent.
  double normal_variance;
  const InfoForm6 raw=geometry.combined(normal_variance);
  if(!raw.Lambda.allFinite() || !raw.b.allFinite()) return out;
  M6 D=M6::Identity(), Di=M6::Identity();
  D.bottomRightCorner<3,3>()*=reference_length;
  Di.bottomRightCorner<3,3>()/=reference_length;
  Eigen::SelfAdjointEigenSolver<M6> planes(D*raw.Lambda*D);
  if(!positiveSpectrum(planes)) return out;
  // Propagate angular dispersion along each physical mode. Long-range
  // returns amplify rotation sensitivity, not the uncertainty of pure
  // translation. The factor two bounds the mixed term for coupled modes.
  const double rotation_energy=raw.Lambda.topLeftCorner<3,3>().trace();
  const double translation_energy=reference_length*reference_length*
                                  raw.Lambda.bottomRightCorner<3,3>().trace();
  V6 confidence;
  for(int k=0;k<6;++k) {
    const auto u=planes.eigenvectors().col(k);
    const double floor=2.*normal_variance*(rotation_energy*u.head<3>().squaredNorm()+
                                           translation_energy*u.tail<3>().squaredNorm());
    const double value=planes.eigenvalues()[k];
    confidence[k]=(value>floor)?std::min(1.,(value-floor)/std::max(floor,1e-30)):0.;
    if(confidence[k]>0.) ++out.geometric_rank;
  }
  const M6 basis=Di*planes.eigenvectors();
  const M6 H=lidar_scale*basis*(confidence.cwiseProduct(planes.eigenvalues())).asDiagonal()*basis.transpose();
  const V6 b=lidar_scale*basis*confidence.asDiagonal()*planes.eigenvectors().transpose()*D*raw.b;
  out.whitened_lidar=L.transpose()*H*L;
  const M6& laser=out.whitened_lidar;
  M6 camera=M6::Zero();
  V6 rhs=b;
  if(q>0.) {
    camera=q*L.transpose()*visual.Lambda*L;
    rhs+=q*visual.b;
  }
  Eigen::SelfAdjointEigenSolver<M6> joint(laser+camera);
  if(!positiveSpectrum(joint)) return out;
  const M6 U=joint.eigenvectors();
  out.directions=L*U;
  out.lidar_gain=(U.transpose()*laser*U).diagonal().cwiseMax(0.);
  out.visual_gain=(U.transpose()*camera*U).diagonal().cwiseMax(0.);
  V6 values=joint.eigenvalues().cwiseMax(0.), gate;
  const double tolerance=1e-12*std::max(values[5],1.);
  for(int i=0;i<6;) {
    int end=i+1;
    while(end<6 && values[end]-values[i]<=std::max(tolerance,1e-6*values[i])) ++end;
    const double representative=values.segment(i,end-i).mean();
    const double weight=representative<=tolerance?0.:std::min(1.,std::sqrt(representative/tau));
    for(;i<end;++i) {
      gate[i]=weight;
      if(weight>0.) ++out.observable_rank;
      out.eigenvals.push_back(values[i]);
      out.gate_weights.push_back(weight);
    }
  }
  const M6 W=factor.matrixU().solve(U);
  out.Lambda_f=W*gate.cwiseProduct(values).asDiagonal()*W.transpose();
  out.b_f=W*gate.asDiagonal()*U.transpose()*L.transpose()*rhs;
  out.ok=out.Lambda_f.allFinite() && out.b_f.allFinite() &&
         positiveSpectrum(Eigen::SelfAdjointEigenSolver<M6>(out.Lambda_f));
  return out;
}
