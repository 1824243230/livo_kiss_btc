// SPDX-License-Identifier: GPL-2.0-only
// Diagnostic only. No ROS master, map, prior trajectory or ground truth.
// Receives real scan points and single-scan normals estimated by a separate PCA.
#include "corridor_geometry.h"
#include "corridor_laser.h"
#include <Eigen/Geometry>
using namespace yh_livo;
using namespace Eigen;

struct Probe {
  LaserFrame previous;
  uint64_t stamp=0;
  CorridorGeometry geometry;
};

extern "C" Probe* newProbe() {return new Probe();}
extern "C" void deleteProbe(Probe* probe) {delete probe;}
extern "C" void probeScan(Probe* probe,uint64_t ns,int n,const double* rows,
                          int m,const double* aux,double* stats) {
  auto& g=probe->geometry;
  g.begin("shadow",true);
  for(int i=0;i<n;++i) {
    Vector3d p=Map<const Vector3d>(rows+6*i),normal=Map<const Vector3d>(rows+6*i+3);
    CorridorGeometry::V h;h<<p.cross(normal),normal;
    g.add(i,p,normal,h);
  }
  g.analyse();
  g.commit();
  const auto& result=g.result;
  stats[0]=result.ok;
  stats[1]=result.dimension;
  stats[2]=result.confirmed;
  for(int i=0;i<3;++i) stats[3+i]=result.axis[i];
  std::vector<RecoveryEcho> points;
  for(int j=0;j<m;++j) {
    const double* p=aux+7*j;
    RecoveryEcho e{ns,uint64_t(p[3]),int(p[4]),int64_t(ns)+std::llround(p[5]*1e9),Map<const Vector3d>(p)};
    e.intensity=p[6];e.distance=e.point.norm();e.intensity_valid=std::isfinite(e.intensity);
    e.ray=e.point.normalized();
    points.push_back(e);
  }
  auto frame=extractLaser(points,Matrix3d::Identity(),Vector3d::Zero(),true,true);
  for(const auto& item:frame.groups) ++stats[5+item.kind];
  if(result.confirmed && probe->stamp) {
    RecoveryClone prev{probe->stamp,0.,0.,Matrix3d::Identity(),Vector3d::Zero()};
    auto links=matchLaser(frame,{{probe->stamp,std::move(probe->previous)}},{prev},
                          Matrix3d::Identity(),Vector3d::Zero(),result.axis,.3,true);
    for(const auto& z:links.factors) ++stats[7+z.kind];
    stats[10]=links.ambiguous;stats[11]=links.rejected;
  }
  probe->previous=std::move(frame);
  probe->stamp=ns;
}
