#include "localization_fixture.h"
#include <fstream>
using namespace sa_localization;
int main(int argc,char** argv) {
  std::ifstream stream(argv[1],std::ios::binary);
  auto cfg=fixture::config();cfg.multi_hypothesis_en=cfg.motion_query=cfg.direction_check_en=true;
  cfg.reset_acc_bias_std=.02;cfg.threads=2;
  Eigen::Matrix3d R;
  R<<.999991859723,-.000516138108,.004001760674,.000519624185,.999999486419,-.000870145088,-.004001309504,.000872217416,.999991614344;
  RelocalizationManager m(cfg,fixture::map(),R,[](auto&,auto&,const std::atomic<bool>& stop) {
    while(!stop.load())std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return MatchResult{};
  });
  auto read=[&](auto& t) {stream.read(reinterpret_cast<char*>(&t),sizeof(t));};
  const double first=std::stod(argv[2]);
  std::cout<<std::setprecision(15);
  for(int frame=0;frame<atoi(argv[3]);) {
    Packet p;p.imu_to_lidar={.08,.029,.03};
    uint32_t ns,n;read(p.scan_id);if(!stream)break;read(p.stamp);read(ns);read(n);
    for(size_t i=0;i<ns;++i) {
      ImuSample s;read(s.stamp);
      for(int j=0;j<3;++j)read(s.acceleration[j]);
      for(int j=0;j<3;++j)read(s.gyro[j]);
      p.imu.push_back(s);
    }
    for(size_t i=0;i<n;++i) {
      pcl::PointXYZ pt;float offset;
      read(pt.x);read(pt.y);read(pt.z);read(offset);
      p.cloud.push_back(pt);p.point_time_from_end.push_back(offset);
    }
    if(p.stamp+1e-5<first)continue;
    m.ingest(p);const auto& l=m.localMotion();
    if(l.stamp<0){std::cerr<<m.reason()<<" "<<frame<<std::endl;break;}
    std::cout<<frame++<<' '<<l.stamp-first<<' '<<l.pose.translation().transpose()<<' '<<l.velocity.transpose()<<' '<<Eigen::Quaterniond(l.pose.linear()).coeffs().transpose()<<' '<<l.gravity.transpose()<<' '<<l.gravity_variance<<std::endl;
  }
}
