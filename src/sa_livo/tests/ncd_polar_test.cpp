#include "../tools/ncd_polar.h"
#include <iostream>
int main() {
  using namespace ncd_polar;
  if(decision(true,false,4,1)!="unique" || decision(true,false,4,2)!="ambiguous" ||
     decision(true,false,4,0)!="rejected" || decision(true,false,3,0)!="insufficient" ||
     decision(true,true,4,1)!="insufficient" || decision(false,false,4,1)!="incomplete") return 1;
  Cloud q, rotated;
  for(int i=0;i<50;++i) {
    double phi=(i%7+.3)*.1, r=3+i*.4;
    q.push_back({float(r*std::cos(phi)),float(r*std::sin(phi)),float(i%3)});
    rotated.push_back({-q.back().y,q.back().x,q.back().z});
  }
  auto g=Eigen::Vector3d::UnitZ();
  auto d=describe(rotated,g);
  auto pose=Eigen::Isometry3d::Identity();
  std::vector<Entry> entries{{0,pose,d}};
  pose.translation().x()=1.;entries.push_back({1,pose,d});
  pose.translation().x()=25.;entries.push_back({2,pose,d});
  auto result=rank(entries,describe(q,g),2,8.);
  if(result.places.size()!=2 || result.places[0].id!=0 || result.places[1].id!=2 ||
     (result.places[0].seed.linear()*Eigen::Vector3d::UnitX()-Eigen::Vector3d::UnitY()).norm()>1e-6 ||
     !rank(entries,describe(q,g),1,8.).truncated || !rank(entries,describe(Cloud{},g),2,8.).places.empty()) {
    std::cerr<<"lost spatial competitor or incorrect yaw/empty handling\n";return 1;
  }
}
