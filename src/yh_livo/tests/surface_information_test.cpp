// SPDX-License-Identifier: GPL-2.0-only
#include "surface_information.h"
#include <Eigen/Geometry>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(false)
int main() {
  using V=Eigen::Vector3d;
  using yh_livo::surfaceWeight;
  const V ray(40,0,0), normal=V(1,1,0).normalized();
  CHECK(surfaceWeight(ray,V::UnitX(),.0004,.02)==1.);
  CHECK(surfaceWeight(ray,V::UnitY(),.0004,0.)==1.);
  const double w=surfaceWeight(ray,normal,.0004,.02);
  CHECK(std::abs(w-.5)<1.e-12);
  CHECK(surfaceWeight(ray,V::UnitY(),.0004,.02)==.04);
  CHECK(surfaceWeight(ray,V::UnitY(),.0004,.02,true)==.60);
  CHECK(surfaceWeight(ray,V::UnitX(),.0004,.02,true)==1.);
  CHECK(surfaceWeight(ray,V::UnitY(),.0004,.02)<w);
  const auto r=Eigen::AngleAxisd(.6,V(1.,2.,3.).normalized());
  CHECK(std::abs(surfaceWeight(r*ray,r*(-normal),.0004,.02)-w)<1.e-12);
  CHECK(surfaceWeight(V::Zero(),normal,.0004,.02)==0.);
  CHECK(surfaceWeight(ray,V::Zero(),.0004,.02)==0.);
  CHECK(surfaceWeight(ray,V::Constant(NAN),.0004,.02)==0.);
  CHECK(surfaceWeight(ray,normal,0.,.02)==0.);
  CHECK(surfaceWeight(ray,normal,.0004,-.01)==0.);
}
