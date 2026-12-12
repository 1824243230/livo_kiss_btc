#include "offline_association.cpp"
#include <iomanip>
#include <fstream>
// Mirror the original outer iteration. Only writes diagnostics, never a map.
int main(int argc,char** argv) {
  using namespace sa_offline;
  if(argc!=4)return 2;
  const auto r=readRecording(manifest(argv[1]),profile(argv[2]));
  cv::setNumThreads(1);
  std::vector<State> states;
  auto candidates=visual(r,states);
  initializeBiases(states,r);
  std::ofstream planes(Path(argv[3])/"planes.csv"),stateslog(Path(argv[3])/"states.csv"),images(Path(argv[3])/"views.csv");
  planes<<std::setprecision(17)<<"round,plane,frame,stamp,nx,ny,nz,X,Y,Z,variance,count\n";
  stateslog<<std::setprecision(17)<<"round,frame,stamp,x,y,z,qx,qy,qz,qw\n";
  images<<"round,track,frame,stamp\n";
  for(int outer=1;outer<=2;++outer) {
    Bundle b;
    b.states=states;
    const Curve curve(b.states,r.imu,r.rig.gravity);
    surfaces(r,b,curve);
    for(auto& candidate:candidates)if(triangulate(candidate,r.rig,b.states))b.tracks.push_back(candidate);
    std::cerr<<"start round "<<outer<<" states "<<b.states.size()<<" planes "<<b.planes.size()<<" tracks "<<b.tracks.size()<<"\n";
    const auto report=solve(b,r,160);
    std::cout<<outer<<" "<<report.association_sha256<<" "<<report.plane_sha256<<" "<<report.vision_sha256
             <<" "<<report.plane<<" "<<report.vision<<" "<<report.cross_accepted<<" "<<report.step<<std::endl;
    size_t count=0,pixels=0;
    for(size_t i=0;i<b.states.size();++i) {
      const auto& s=b.states[i];
      stateslog<<outer<<","<<i<<","<<s.stamp<<","<<s.p.x()<<","<<s.p.y()<<","<<s.p.z()<<","<<s.q.x()<<","<<s.q.y()<<","<<s.q.z()<<","<<s.q.w()<<"\n";
    }
    for(size_t i=0;i<b.planes.size();++i) {
      const auto& p=b.planes[i];
      if(p.measurements.size()<2)continue;
      for(const auto& m:p.measurements) {
        const auto& state=states[m.index];
        const Vec3 n=state.q*m.normal,c=state.p+state.q*m.center;
        planes<<outer<<","<<i<<","<<m.index<<","<<state.stamp<<","<<n.x()<<","<<n.y()<<","<<n.z()<<","<<c.x()<<","<<c.y()<<","<<c.z()<<","<<m.normal_variance<<","<<m.support.size()<<"\n";
        ++count;
      }
    }
    for(size_t i=0;i<b.tracks.size();++i)for(const auto& m:b.tracks[i].measurements) {
      images<<outer<<","<<i<<","<<m.index<<","<<states[m.index].stamp<<"\n";
      ++pixels;
    }
    if(count!=report.plane || pixels!=report.vision)return 3;
    states=std::move(b.states);
  }
}
