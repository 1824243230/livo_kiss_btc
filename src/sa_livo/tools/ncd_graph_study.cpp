// Re-solve a frozen SA-LIVO graph. This scoring tool produces trajectories only.
#include "loop_geometry.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>

namespace fs = std::filesystem;
using namespace sa_loop;
using EdgeId = std::pair<int,int>;
namespace {
Pose readPose(std::istream& in) {
  Pose p=Pose::Identity();
  Eigen::Quaterniond q;
  in >> p.translation().x() >> p.translation().y() >> p.translation().z()
     >> q.x() >> q.y() >> q.z() >> q.w();
  if(!in || !q.coeffs().allFinite() || std::abs(q.norm()-1.)>1e-5)
    throw std::runtime_error("invalid input pose");
  p.linear()=q.normalized().toRotationMatrix();
  if(!validPose(p)) throw std::runtime_error("invalid transform");
  return p;
}
void run(const fs::path& folder,const fs::path& refs,const fs::path& output) {
  std::ifstream in(folder/"graph_snapshot.txt"), track(folder/"raw_trajectory.tum"), oracle(refs);
  if(!in || !track || !oracle || !fs::create_directory(output)) throw std::runtime_error("invalid input/output");
  int n=0,m=0;
  if(!(in>>n>>m) || n<1 || m<0) throw std::runtime_error("invalid graph size");
  PoseGraph base;
  for(int i=0;i<n;++i) {
    double stamp; in>>stamp; const auto pose=readPose(in);
    base.nodes.push_back({stamp,pose,pose});
  }
  std::vector<EdgeId> loops;
  for(int i=0;i<m;++i) {
    GraphEdge e;
    in>>e.a>>e.b>>e.loop; e.measurement=readPose(in);
    for(int r=0;r<6;++r) for(int j=0;j<6;++j) in>>e.information(r,j);
    if(!in || e.a<0 || e.b<0 || e.a>=n || e.b>=n) throw std::runtime_error("invalid edge");
    base.edges.push_back(e);
    if(e.loop) loops.emplace_back(e.a,e.b);
  }
  std::vector<std::pair<double,Pose>> frames;
  double stamp;
  while(track>>stamp) frames.emplace_back(stamp,readPose(track));
  std::map<EdgeId,Pose> truth;
  int a,b;
  while(oracle>>a>>b) truth[{a,b}]=readPose(oracle);
  auto solve=[&](const std::string& key,const EdgeId* only,bool keep,bool replace,double weight) {
    PoseGraph trial;trial.nodes=base.nodes;
    std::ofstream used(output/(key+".edges"));
    for(auto e:base.edges) {
      if(e.loop) {
        EdgeId id(e.a,e.b);
        if(!keep || (only && id!=*only)) continue;
        if(replace && !truth.count(id)) return;
        if(replace) e.measurement=truth.at(id);
        e.information*=weight;
        used<<e.a<<' '<<e.b<<' '<<std::setprecision(17);
        for(int r=0;r<3;++r) for(int j=0;j<4;++j) used << ' ' << e.measurement.matrix()(r,j);
        for(int r=0;r<6;++r) for(int j=0;j<6;++j) used<<' '<<e.information(r,j);
        used<<'\n';
      }
      trial.edges.push_back(e);
    }
    if(!trial.optimize()) throw std::runtime_error("graph optimization failed: "+key);
    std::ofstream out(output/(key+".tum"));
    for(const auto& frame:frames) writePose(out,frame.first,trial.correctionAt(frame.first)*frame.second);
    out.close();used.close();if(!out || !used) throw std::runtime_error("graph output failed");
  };
  solve("none",nullptr,false,false,1.);
  auto variants=[&](const std::string& key,const EdgeId* id) {
    solve(key+"_original",id,true,false,1.);
    solve(key+"_quarter",id,true,false,.25);
    solve(key+"_reference",id,true,true,1.);
  };
  for(const auto& id:loops) variants("edge_"+std::to_string(id.first)+"_"+std::to_string(id.second),&id);
  variants("all",nullptr);
}
}
int main(int argc,char** argv) {
  try {if(argc!=4) throw std::invalid_argument("usage: ncd_graph_study replay reference_edges output");
    run(argv[1],argv[2],argv[3]);return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
