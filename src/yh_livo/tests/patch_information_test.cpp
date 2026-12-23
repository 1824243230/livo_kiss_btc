// SPDX-License-Identifier: GPL-2.0-only
#include "patch_information.h"
#include <Eigen/Cholesky>
#include <iostream>

#define CHECK(x) do { if (!(x)) { std::cerr << "Failed: " #x << '\n'; return 1; } } while (0)

int main() {
  using yh_livo::PatchInformation;
  // A thin stripe has opposite gradients. Averaging them would erase all
  // evidence for a shift across it. It must still give no along-edge vote.
  PatchInformation stripe;
  stripe.add(3.,0.,1.5);
  stripe.add(-3.,0.,-1.5);
  Eigen::Matrix2d covariance=Eigen::Matrix2d::Identity()*.25;
  CHECK(stripe.marginalize(2.,covariance));
  CHECK(std::abs(stripe.H(0,0)-18./6.5)<1.e-10);
  CHECK(stripe.H(1,1)==0. && stripe.H(1,0)==0.);
  CHECK(std::abs(stripe.g.x()-.5*stripe.H(0,0))<1.e-10);
  // With equal gradients this must reproduce the old patch mean,
  // including the unaveraged registration error.
  PatchInformation edge;
  for (int i=0;i<9;++i) edge.add(2.,0.,i-3.);
  CHECK(edge.marginalize(9.,covariance));
  CHECK(std::abs(edge.H(0,0)-2.)<1.e-10);
  CHECK(std::abs(edge.g.x()-1.)<1.e-10);
  // Independent intensities, but the same uncertain projection for all
  // nine samples. Compare the reduced form to a dense measurement solve.
  Eigen::Matrix<double,9,2> gradients;
  gradients << 1,2, -1,3, -1,-1, 3,-3, 2,3, 0,0, 1,1, 2,-2, -2,0;
  Eigen::Matrix<double,9,1> errors;
  errors << 3,1,0,-2,5,-1,0,1,1;
  covariance << 1.,.2,.2,.5;
  PatchInformation patch;
  for(int i=0;i<9;++i) patch.add(gradients(i,0),gradients(i,1),errors[i]);
  CHECK(patch.marginalize(1.7,covariance));
  Eigen::MatrixXd R=gradients*covariance*gradients.transpose();
  R.diagonal().array()+=1.7;
  const Eigen::MatrixXd W=R.ldlt().solve(gradients);
  CHECK(patch.H.isApprox(W.transpose()*gradients,1.e-10));
  CHECK(patch.g.isApprox(W.transpose()*errors,1.e-10));
  PatchInformation flat;
  CHECK(!flat.marginalize(1.,covariance));
  flat.add(1.,1.,1.);
  CHECK(!flat.marginalize(0.,covariance));
  CHECK(!flat.marginalize(1.,-covariance));
  return 0;
}
