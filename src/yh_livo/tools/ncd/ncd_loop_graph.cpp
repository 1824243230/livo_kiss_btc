// Replay sensor-measured loop candidates through SA-LIVO's original graph solver.
#include "loop_geometry.h"
#include "sparse_voxel_filter.h"
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>

namespace fs=std::filesystem;
using namespace sa_loop;
namespace {
Pose readPose(std::istream& f) {
  Pose p=Pose::Identity(); Eigen::Quaterniond q;
  f>>p.translation().x()>>p.translation().y()>>p.translation().z()>>q.x()>>q.y()>>q.z()>>q.w();
  if (!f || !q.coeffs().allFinite() || std::abs(q.norm()-1)>1e-5) throw std::runtime_error("invalid pose");
  p.linear()=q.normalized().toRotationMatrix();
  if (!validPose(p)) throw std::runtime_error("nonfinite pose");
  return p;
}
void writePoseValues(std::ostream& s,const Pose& p) {
  Eigen::Quaterniond q(p.linear());
  s << p.translation().transpose() << ' ' << q.coeffs().transpose();
}
void readMatrix(std::istream& f,Matrix6& m) {
  for (int r=0;r<6;++r) for (int c=0;c<6;++c) f>>m(r,c);
  if (!f || !m.allFinite()) throw std::runtime_error("invalid information or covariance");
}
struct Proposed {GraphEdge edge; Pose correction;};
void run(const fs::path& sensor,const fs::path& proposal,const fs::path& out,const std::string& weighting) {
  if (!fs::create_directory(out)) throw std::runtime_error("output exists");
  std::ifstream graph_file(sensor/"graph_snapshot.txt"), covariance_file(proposal/"marginals.txt"),
                candidates_file(proposal/"proposals.txt"), raw(sensor/"raw_trajectory.tum");
  int n,m;
  if (!(graph_file>>n>>m) || n<=0 || m<n-1 || !covariance_file || !candidates_file || !raw)
    throw std::runtime_error("incomplete sensor inputs");
  std::vector<GraphNode> nodes;
  std::vector<Matrix6> covariances(n);
  for (int i=0;i<n;++i) {
    double stamp,t; int id;
    graph_file>>stamp;auto p=readPose(graph_file); nodes.push_back({stamp,p,p});
    covariance_file>>id>>t;
    if (id!=i || t!=stamp) throw std::runtime_error("marginal timestamp mismatch");
    readMatrix(covariance_file,covariances[i]);
  }
  std::vector<GraphEdge> odometry;
  for (int i=0;i<m;++i) {
    GraphEdge e;graph_file>>e.a>>e.b>>e.loop;e.measurement=readPose(graph_file);readMatrix(graph_file,e.information);
    if (e.loop) continue;
    if(e.a!=int(odometry.size()) || e.b!=e.a+1) throw std::runtime_error("invalid odometry chain");
    odometry.push_back(e);
  }
  if (odometry.size()!=size_t(n-1)) throw std::runtime_error("missing odometry edges");
  struct Entry {
    GraphEdge edge;
    LoopSource source=LoopSource::Btc;
    int rank=0;
    bool geometry=true;
    std::string reason;
  };
  std::map<int,std::vector<Entry>> proposals;
  candidates_file>>std::ws;
  const bool ranked=candidates_file.peek()=='r';
  if (ranked) {
    std::string version;candidates_file>>version;
    if(version!="ranked-v2") throw std::runtime_error("unknown candidate protocol");
  }
  double weight,distance,angle_deg,exclusion,voxel;
  if (!(candidates_file>>weight>>distance>>angle_deg>>exclusion>>voxel) || !(weight>0&&weight<=1&&distance>0&&angle_deg>0&&exclusion>0&&voxel>0))
    throw std::runtime_error("invalid gates");
  int a,b;
  while (candidates_file>>a>>b) {
    if (a<0||b>=n||a>=b||nodes[b].stamp-nodes[a].stamp<exclusion) throw std::runtime_error("invalid candidate");
    Entry entry;
    if(ranked) {
      std::string source;
      if(!(candidates_file>>source>>entry.rank>>entry.geometry>>entry.reason) || entry.rank<=0 ||
         (source!="btc" && source!="nearest")) throw std::runtime_error("invalid ranked proposal");
      entry.source=source=="btc"?LoopSource::Btc:LoopSource::Nearest;
    }
    auto& e=entry.edge;e.a=a;e.b=b;e.loop=true;e.measurement=readPose(candidates_file);readMatrix(candidates_file,e.information);
    e.information*=weight;proposals[b].push_back(entry);
  }
  if (!candidates_file.eof()) throw std::runtime_error("invalid candidate row");
  PoseGraph graph; std::vector<Proposed> previous;
  std::set<std::pair<int,int>> accepted;
  std::ofstream stages(out/"confirmation.csv");
  stages<<"source,target,innovation,adjacent,optimized\n";
  std::ofstream selections(out/"selections.csv");
  selections<<"source,target,proposal,rank,decision\n";
  for(int i=0;i<n;++i) {
    auto node=nodes[i];
    if(i) {
      node.optimized=graph.nodes.back().optimized*graph.nodes.back().raw.inverse()*node.raw;
      graph.edges.push_back(odometry.at(i-1));
    }
    graph.nodes.push_back(node);
    std::vector<Proposed> current;
    auto& entries=proposals[i];
    if(ranked) std::stable_sort(entries.begin(),entries.end(),[](const auto& a,const auto& b){
      return std::tie(a.source,a.rank)<std::tie(b.source,b.rank);
    });
    LoopSelection selection;
    for (const auto& entry:entries) {
      const auto& e=entry.edge;
      bool stopped=ranked && selection.done(entry.source);
      bool innovation=!stopped && entry.geometry && consistentOdometry(nodes[e.a].raw,node.raw,covariances[e.a],covariances[i],e.measurement);
      bool adjacent=false, optimized=false;
      const bool chosen=ranked?selection.consider(entry.source,e.a,entry.geometry,innovation):innovation;
      selections<<i<<','<<e.a<<','<<(entry.source==LoopSource::Btc?"btc":"nearest")<<','<<entry.rank<<','
                <<(stopped?"after_selection":!entry.geometry?entry.reason:!innovation?"odometry_innovation":
                   chosen?"selected":"duplicate_endpoint")<<'\n';
      if (chosen) {
        Proposed item{e,nodes[e.a].raw*e.measurement*node.raw.inverse()};
        std::map<std::pair<int,int>,GraphEdge> additions;
        for (const auto& p:previous) {
          if (!consistentCorrections(p.correction,item.correction,node.raw.translation(),distance,angle_deg))
            continue;
          adjacent=true;
          for (auto* edge:{&p.edge,&e})
            if (!accepted.count({edge->a,edge->b})) additions.emplace(std::make_pair(edge->a,edge->b),*edge);
        }
        if (adjacent) {
          size_t old=graph.edges.size();
          for (const auto& addition:additions) graph.edges.push_back(addition.second);
          optimized=graph.optimize();
          if (optimized) for (const auto& addition:additions) accepted.insert(addition.first);
          else graph.edges.resize(old);
        }
        current.push_back(item);
      }
      stages<<i<<','<<e.a<<','<<innovation<<','<<adjacent<<','<<optimized<<'\n';
    }
    previous=std::move(current);
  }
  if(!weighting.empty()) {
    VerificationConfig gates;
    std::ifstream settings(proposal/"weight_gates.txt");
    if(!(settings>>gates.radius>>gates.min_overlap>>gates.max_rmse>>gates.min_eigen_ratio) ||
       !(gates.radius>0 && gates.min_overlap>0 && gates.min_overlap<=1 && gates.max_rmse>0 && gates.min_eigen_ratio>0))
      throw std::runtime_error("missing frozen point-cloud gates");
    std::vector<bool> complete(n,false);
    std::ifstream roster(proposal/"cloud_integrity.txt");
    if(roster.is_open()) {
      for(int i=0;i<n;++i) {
        int id,flag;
        if(!(roster>>id>>flag) || id!=i || (flag!=0 && flag!=1))
          throw std::runtime_error("invalid support integrity roster");
        complete[i]=flag==1;
      }
      std::string extra;
      if(roster>>extra) throw std::runtime_error("unexpected support identity");
    }
    std::ofstream audit(out/"edge_support.csv");
    weightFrozenLoops(graph,[&](int id) {
      if(!complete.at(id)) return Cloud::Ptr{};
      Cloud::Ptr cloud(new Cloud);
      if(pcl::io::loadPCDFile((sensor/"submaps"/(std::to_string(id)+".pcd")).string(),*cloud)<0)
        throw std::runtime_error("missing experimental support");
      return cloud;
    },gates,weighting,weight,audit);
    accepted.clear();
    for(const auto& edge:graph.edges) if(edge.loop) accepted.insert({edge.a,edge.b});
  }
  std::ofstream edges(out/"graph_edges.csv"),snapshot(out/"graph_snapshot.txt"),track(out/"optimized_trajectory.tum");
  std::ofstream anchors(out/"map_anchors.txt");
  edges<<"a,b,loop,tx,ty,tz,qx,qy,qz,qw\n"<<std::setprecision(17);
  snapshot<<std::setprecision(17)<<n<<' '<<graph.edges.size()<<'\n';
  anchors<<std::setprecision(17);
  Cloud world;
  for (int i=0;i<n;++i) {
    const auto& node=graph.nodes[i];
    snapshot<<node.stamp<<' ';writePoseValues(snapshot,node.raw);snapshot<<'\n';
    anchors<<node.stamp<<' ';writePoseValues(anchors,node.optimized);anchors<<'\n';
    Cloud points;
    if(pcl::io::loadPCDFile((sensor/"submaps"/(std::to_string(i)+".pcd")).string(),points)<0)
      throw std::runtime_error("missing submap");
    for (auto p:points) {p.getVector3fMap()=(node.optimized*p.getVector3fMap().cast<double>()).cast<float>();world.push_back(p);}
  }
  for (const auto& e:graph.edges) {
    edges<<e.a<<','<<e.b<<','<<e.loop;
    Eigen::Quaterniond q(e.measurement.linear());
    for (double x:{e.measurement.translation().x(),e.measurement.translation().y(),e.measurement.translation().z(),q.x(),q.y(),q.z(),q.w()}) edges<<','<<x;
    edges<<'\n';snapshot<<e.a<<' '<<e.b<<' '<<e.loop<<' ';writePoseValues(snapshot,e.measurement);
    for(int r=0;r<6;++r) for(int c=0;c<6;++c) snapshot<<' '<<e.information(r,c);
    snapshot<<'\n';
  }
  double stamp;int frames=0;
  while(raw>>stamp) {auto pose=readPose(raw);writePose(track,stamp,graph.correctionAt(stamp)*pose);++frames;}
  if (!raw.eof() || !frames) throw std::runtime_error("invalid trajectory");
  auto map=yh_livo::sparseVoxelFilter(world,voxel);
  if(map.empty() || pcl::io::savePCDFileBinary((out/"optimized_map.pcd").string(),map)<0)
    throw std::runtime_error("cannot export map");
  std::ofstream summary(out/"backend_summary.json");
  summary<<"{\"submaps\":"<<n<<",\"loop_edges\":"<<accepted.size()<<",\"skipped_frames\":0,\"finished\":true,\"frames\":"<<frames<<"}\n";
  if (!selections||!stages||!edges||!snapshot||!track||!anchors||!summary) throw std::runtime_error("incomplete graph output");
}
}
int main(int argc,char** argv) {
  try {if(argc!=4 && argc!=5) throw std::invalid_argument("usage: ncd_loop_graph sensor-capture candidate-directory new-output");
    run(argv[1],argv[2],argv[3],argc==5?argv[4]:"");return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
