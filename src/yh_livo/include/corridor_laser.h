// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "recovery_inputs.h"
#include "recovery_window.h"

namespace yh_livo {
struct LaserGroup {
  using Vec=Eigen::Vector3d;
  int kind=0;
  Vec anchor=Vec::Zero(),normal=Vec::Zero(),line=Vec::Zero();
  double lo=0.,hi=0.,variance=0.;
  std::vector<RecoveryEcho> samples;
};
struct LaserFrame { std::vector<LaserGroup> groups; };
struct LaserMatches {
  std::vector<RelativeObservation> factors;
  std::map<uint64_t,std::pair<size_t,size_t>> links;
  size_t ambiguous=0, rejected=0, attempts[3]={};
};
LaserFrame extractLaser(const std::vector<RecoveryEcho>& echoes,const Eigen::Matrix3d& extrinsic,
                        const Eigen::Vector3d& offset,bool structure,bool intensity);
LaserMatches matchLaser(const LaserFrame&,const std::map<uint64_t,LaserFrame>&,
                        const std::vector<RecoveryClone>&,const Eigen::Matrix3d& rotation,
                        const Eigen::Vector3d& position,const Eigen::Vector3d& axis,
                        double radius,bool left);
struct IntensityFit { double shift=0.,variance=0.; Eigen::Vector3d anchor=Eigen::Vector3d::Zero(); };
bool fitIntensity(const LaserGroup&,const LaserGroup&,const Eigen::Matrix3d&,const Eigen::Vector3d&,
                  const Eigen::Vector3d&,double radius,IntensityFit&);
}
