// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace yh_livo {
// A grazing beam illuminates a stretched footprint and is easily affected
// by surface relief. Use tan(incidence) to model excess standard deviation
// at oblique incidence. Cap the footprint near parallel incidence.
// Both vectors must be in the same frame, with a unit plane normal.
inline double surfaceWeight(const Eigen::Vector3d& ray, const Eigen::Vector3d& normal,
                            double variance, double noise_m, bool joint=false) {
  if (noise_m==0.) return 1.;
  if (!(variance>0.) || !std::isfinite(variance) || !(noise_m>0.) ||
      !std::isfinite(noise_m) || !(std::abs(normal.squaredNorm()-1.)<1.e-5)) return 0.;
  const double range2=ray.squaredNorm();
  if (!(range2>1.e-12) || !std::isfinite(range2)) return 0.;
  const double projection=normal.dot(ray);
  const double cos2=std::min(1.,projection*projection/range2);
  const double extra=noise_m*noise_m*(1.-cos2)/std::max(.01,cos2);
  // Preserve a minimum contribution from side walls. In a joint update
  // excessive attenuation also changes the balance against the visual term.
  return std::max(joint ? .60 : .04,variance/(variance+extra));
}
}
