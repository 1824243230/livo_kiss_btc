#include "rest_gate.h"
#include "test_support.h"

using namespace sa_offline;
enum Scene { Quiet, MovingCloud, MovingView, Turning, ObservedOnly, Reserved, Blank, KeyImages, NoAccel, Gaps, TooShort, Planar };

void test(Scene scene) {
  Recording r;
  constexpr Time t0=1'000'000'000;
  r.rig.blind=2;
  r.rig.width=320; r.rig.height=240;
  r.rig.fx=r.rig.fy=250;
  cv::Mat base(r.rig.height,r.rig.width,CV_8UC1);
  cv::RNG(9991).fill(base,cv::RNG::UNIFORM,0,256);
  if(scene==Blank)base.setTo(0);
  r.mask.resize(base.total(),255);
  std::vector<State> keys;
  for(int i=0;i<=30;i++) {
    if(scene==KeyImages && i%5)continue;
    State s;s.header=s.stamp=t0+i*100000000LL;
    r.frames.push_back(s);
    if(i%5==0)keys.push_back(s);
    cv::Mat image=base.clone();
    if(scene==MovingView)cv::RNG(i+182).fill(image,cv::RNG::UNIFORM,0,256);
    r.gray.emplace_back(image.data,image.data+image.total());
  }
  for(int i=0;i<=600;++i) {
    if(scene==Gaps && i%100>=61 && i%100<80)continue;
    r.imu.push_back({t0+i*5000000LL,scene==Turning?Vec3(.12,0,0):Vec3::Zero(),
                     scene==NoAccel?Vec3::Zero():Vec3(0,0,9.81)});
  }
  for(int gap=1;gap<=6;++gap) {
    if(scene==TooShort && gap>2)continue;
    Scan s;
    s.stamp=t0+(gap-1)*500000000LL+(scene==ObservedOnly?20000000:200000000);
    for(int a=0;a<3;++a)for(int sign:{-1,1}) {
      if(scene==Planar && a!=2)continue;
      for(int i=-18;i<19;++i)for(int j=-18;j<19;++j) {
        Eigen::Vector3f p;
        p[a]=sign*(scene==Reserved?35.f:5.f);
        p[(a+1)%3]=float(i)*.15f;
        p[(a+2)%3]=float(j)*.15f;
        if(scene==MovingCloud)p[a]+=float(gap);
        s.points.push_back({p,1.f,0,uint16_t((i+18)%16)});
      }
    }
    r.scans.push_back(std::move(s));
  }
  const auto runs=stop::detect(r,keys);
  if(scene==Quiet) {
    REQUIRE(runs.size()==1);
    REQUIRE(runs.front().first==1 && runs.front().second==5);
  } else REQUIRE(runs.empty());
}

int main() {
  cv::setNumThreads(1);
  try {
    for(auto scene:{Quiet,MovingCloud,MovingView,Turning,ObservedOnly,Reserved,Blank,KeyImages,NoAccel,Gaps,TooShort,Planar}) {
      test(scene);
      std::cout<<"PASS scene "<<scene<<'\n';
    }
  } catch(const std::exception& ex){std::cerr<<ex.what()<<'\n';return 1;}
}
