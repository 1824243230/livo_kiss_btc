// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "offline_mapping.h"

namespace sa_offline {
inline double normalizedStep(size_t field,double units_per_si) {
  return physicalStep[field]*units_per_si;
}
// One accepted, whitened residual block. Columns of J are consecutive
// state tangents. L contains only the local three-parameter landmark.
struct LinearMeasurement {
  size_t kind=0,frame=0,offset=0;
  const double* landmark=nullptr;
  Eigen::MatrixXd J,L;
};
std::vector<JointWindow> jointSupport(const std::vector<State>& states,
                                     const std::vector<LinearMeasurement>& factors);
Eigen::VectorXd correction(const std::vector<State>& states,const std::vector<State>& reference);
Eigen::VectorXd constrain(const Eigen::VectorXd& input,std::vector<JointWindow>& windows);
void retract(const Eigen::VectorXd& delta,const std::vector<State>& reference,std::vector<State>& states);
} // namespace sa_offline
