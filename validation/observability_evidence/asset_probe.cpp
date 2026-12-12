#include "localization_fixture.h"
using namespace sa_localization;
int main(int argc,char**argv){
  auto cfg=fixture::config(); cfg.multi_hypothesis_en=true;
  const auto cloud=fixture::cloud(argv[2]);
  auto map=fixture::map(argv[1]);
  std::atomic<bool> cancel{false};
  auto result=KissRelocalizer(cfg).match(cloud,*map,{0.,0.,-1.},cancel);
  std::cout<<result.reason<<" success "<<result.success<<" multi "<<result.candidates.size()<<" cov "<<result.covariance.trace()<<std::endl;
  for(auto& c:result.candidates)std::cout<<c.T_map_lidar.translation().transpose()<<" rms "<<c.rmse<<" overlap "<<c.overlap<<std::endl;
  RelocalizationManager m(cfg,map,Eigen::Matrix3d::Identity());
  fixture::launch(m,cloud);
  fixture::await([&]{m.poll(); return !m.workerBusy();},35.);
  std::cout<<m.reason()<<" state "<<stateName(m.state())<<std::endl;
  for(double t:{14.,14.25,14.5}) std::cout<<m.ingest(fixture::packet(t,cloud))<<" "<<m.reason()<<" "<<stateName(m.state())<<std::endl;
}
