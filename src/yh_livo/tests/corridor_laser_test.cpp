#include "corridor_laser.h"
#include "test_support.h"
#include <Eigen/Geometry>
namespace {
using namespace yh_livo;
using namespace Eigen;
LaserFrame fixture(double offset,bool corner,int defect=0) {
  std::vector<RecoveryEcho> pts;
  // Two orthogonal faces or a continuous, textured, single plane.
  for(int ring=1;ring<=4;++ring) for(int j=0;j<42;++j) {
    double s=.12+.025*j;
    Vector3d p(s-offset,2.,.08*ring);
    if(corner && j>20) p=Vector3d(.62-offset,2.+.025*(j-20),.08*ring);
    if(defect==4 && j>20) continue;
    double I=55+20*std::sin(j*.46+.007*j*j)+8*std::cos(j*.3);
    if(defect==1) I=80;
    if(defect==2) I=50+20*std::sin(j*M_PI/2.);
    if(defect==3) I=255;
    if(defect==5) I=10+j;
    if(defect==6) I=45+17*std::sin(2*j);
    RecoveryEcho e{uint64_t(offset==0?100:200),1+3*pts.size(),ring,1000,p};
    e.distance=p.norm();e.ray=p.normalized();e.intensity_valid=defect!=7;
    e.intensity=offset && !defect ? 1.15*I+7 : I;
    pts.push_back(e);
  }
  return extractLaser(pts,Matrix3d::Identity(),Vector3d::Zero(),true,true);
}
LaserMatches match(const LaserFrame& cur,const LaserFrame& ref,double x) {
  RecoveryClone past{100,1.,0.,Matrix3d::Identity(),Vector3d::Zero()};
  return matchLaser(cur,{{100,ref}},{past},Matrix3d::Identity(),{x,0.,0.},Vector3d::UnitX(),.15,true);
}
}
void MetricStructure() {
  // Perturb both poses on the left and the right. A common rotation and
  // translation must give zero residual, even away from the origin.
  const auto corner=fixture(0.,true);
  for(bool left:{false,true}) {
    const Matrix3d R=AngleAxisd(.36,Vector3d(.3,-.1,.7).normalized()).toRotationMatrix();
    const Vector3d t(.6,.9,.3);
    auto at=[&](int coordinate,double sign) {
      RecoveryClone past{100,1.,0.,R,t};
      Matrix3d current=R;
      Vector3d position=t;
      if(coordinate>=0) {
        int axis=coordinate%6;
        if(axis<3) {
          Matrix3d d=AngleAxisd(sign*1e-6,Vector3d::Unit(axis)).toRotationMatrix();
          Matrix3d& rot=coordinate<6?current:past.rotation;
          rot=left?d*R:R*d;
        } else (coordinate<6?position:past.position)[axis-3]+=sign*1e-6;
      }
      return matchLaser(corner,{{100,corner}},{past},current,position,R.col(0),.15,left).factors.at(0);
    };
    const auto z=at(-1,0.);
    REQUIRE(z.residual.norm()<1e-9);
    for(int i=0;i<12;++i) {
      const VectorXd derivative=(at(i,1.).residual-at(i,-1.).residual)/2.e-6;
      const auto& J=i<6?z.current:z.history;
      REQUIRE((derivative-J.col(i%6)).norm()<1.e-7);
    }
  }
  for(double dx:{-.02,0.,.02}) {
    auto ref=fixture(0.,true),cur=fixture(dx,true);
    auto z=match(cur,ref,0.);
    REQUIRE(z.factors.size()==1 && z.factors[0].kind==1);
    auto& f=z.factors[0];
    REQUIRE((f.residual+dx*f.current.col(3)).norm()<1e-6);
    REQUIRE((f.history.rightCols(3)+f.current.rightCols(3)).norm()<1e-10);
    auto step=match(cur,ref,1e-6);
    REQUIRE(((step.factors.at(0).residual-f.residual)*1e6-f.current.col(3)).norm()<1e-6);
  }
}
void AmbiguousStructure() {
  auto ref=fixture(0.,true),cur=fixture(.02,true);
  REQUIRE(!ref.groups.empty());
  RecoveryClone past{100,1.,0.,Matrix3d::Identity(),Vector3d::Zero()};
  REQUIRE(matchLaser(cur,{{100,ref}},{past},Matrix3d::Identity(),Vector3d::Zero(),
                     ref.groups.front().line,.15,false).factors.empty());
  ref.groups.push_back(ref.groups[0]);
  REQUIRE(match(cur,ref,0.).factors.empty());
  REQUIRE(match(fixture(0.,true,4),fixture(0.,true),0.).factors.empty());
}
void RepeatableIntensity() {
  auto ref=fixture(0.,false);
  for(double dx:{-.017,.017}) {
    auto cur=fixture(dx,false);
    auto m=match(cur,ref,0.);
    REQUIRE(m.factors.size()==1 && m.factors[0].kind==2);
    const auto& z=m.factors.front();
    REQUIRE(z.noise(0,0)>0 && std::abs(z.residual[0]+dx*z.current(0,3))<.006);
    REQUIRE((z.current.rightCols(3)+z.history.rightCols(3)).norm()<1e-8);
  }
}
void IntensityNullControls() {
  for(int d:{1,2,3,5,6,7}) {
    auto a=fixture(.02,false,d),b=fixture(0.,false,d==6?0:d);
    REQUIRE(match(a,b,0.).factors.empty());
    auto corner=match(fixture(.02,true,d),fixture(0.,true),0.);
    REQUIRE(corner.factors.size()==1 && corner.factors.front().kind==1);
  }
}
