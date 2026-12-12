#include "offline_contract.h"
using namespace offline_test;
int main() {
 for(const char* p:{"C1","C4","C5"}) {
  Motion m(false);
  auto r=motionRecording(m);
  r.profile.variant=p;
  auto report=solve(m.b,r,120);
  const auto& s=m.b.states.back();
  std::cout<<p<<" step "<<report.step<<" final "<<report.cost.transpose()<<" initial "<<report.initial.transpose()<<" p "<<s.p.transpose()<<" q err "<<s.q.angularDistance(Quat(Eigen::AngleAxisd(.16*2.8,Vec3::UnitZ())))<<" bg "<<s.bg.transpose()<<"\n";
  for(auto &w:report.windows) {
    std::cout<<"eigen "<<w.measured.head(12).transpose()<<"\nproposed "<<w.proposed.transpose()<<"\napplied "<<w.accepted.transpose()<<"\n";
  }
 }
}
