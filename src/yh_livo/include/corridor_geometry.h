// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <Eigen/Core>
#include <array>
#include <map>
#include <set>
#include <string>
namespace yh_livo {
// The direction estimator intentionally has no interface to the filter prior.
class CorridorGeometry {
public:
  using M=Eigen::Matrix<double,6,6>;
  using V=Eigen::Matrix<double,6,1>;
  using Vec=Eigen::Vector3d;
  using Mat=Eigen::Matrix3d;
  struct Result {
    bool ok=false,confirmed=false;
    int dimension=0,rot_null=0;
    size_t patches=0;
    Vec spectrum=Vec::Zero(),axis=Vec::Zero();
    V raw=V::Zero(),normalized=V::Zero();
    Mat projector=Mat::Zero();
    M B=M::Identity();
    double floor=0.;
  } result;
  void begin(const std::string& mode,bool valid,double length=2.);
  void restart();
  void add(size_t source,const Vec& local,const Vec& normal,const V& h);
  void analyse();
  void commit();
  void reset();
  bool enabled() const {return valid_;}
  bool project() const {return result.ok && (result.dimension || result.rot_null) && mode_!="shadow";}
  bool control() const {return mode_=="control";}
  bool fallback=false;
private:
  struct Patch { M sum=M::Zero(); Vec normal=Vec::Zero(); int count=0; };
  std::map<std::array<int,4>,Patch> patches_;
  std::set<size_t> ids_;
  Result prior_;
  int exits_=0,trial_exits_=0;
  bool valid_=false;
  double length_=2.;
  M raw_=M::Zero();
  std::string mode_;
};
}
