#include "loop_geometry.h"
#include <Eigen/Eigenvalues>
#include <map>
#include <set>
#include <numeric>
#include <ostream>

namespace sa_loop {
namespace {
Eigen::Matrix3d crossMatrix(const Eigen::Vector3d& v) {
  Eigen::Matrix3d s;s<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return s;
}
using Cells=std::map<SupportBlock,Cloud>;
Cells partition(const Cloud& cloud,const Pose& pose) {
  Cells cells;
  for(const auto& p:cloud) {
    const Eigen::Vector3d v=pose*p.getVector3fMap().cast<double>();
    if(!v.allFinite() || v.cwiseAbs().maxCoeff()>1e9) continue;
    SupportBlock key;
    // Registration roundoff on a boundary must not send an entire wall
    // into another block (particularly points on the coordinate planes).
    for(int i=0;i<3;++i) key[i]=static_cast<int64_t>(std::floor((v[i]+1e-6)/2.));
    cells[key].push_back(p);
  }
  return cells;
}
}

bool independentClosure(const Pose& forward,const Pose& reverse,double meters,double degrees) {
  const Pose delta=forward*reverse;
  return validPose(delta) && delta.translation().norm()<=meters &&
         Eigen::AngleAxisd(delta.linear()).angle()<=degrees*M_PI/180.;
}

static std::vector<Matrix6> boundComponents(const std::vector<GraphEdge>& edges,
    const std::vector<GraphNode>& nodes,const std::vector<std::vector<SupportBlock>>& blocks,
    double rotation_length,double cap,const std::vector<LoopSupport>* support) {
  if(blocks.size()!=edges.size() || !(rotation_length>0 && cap>0)) throw std::invalid_argument("invalid support weighting");
  std::vector<size_t> parent(edges.size());
  std::iota(parent.begin(),parent.end(),0);
  auto root=[&](size_t i){while(parent[i]!=i) i=parent[i];return i;};
  std::map<SupportBlock,size_t> used;
  std::map<int64_t,size_t> scans;
  std::map<int,size_t> endpoints;
  auto connect=[&](auto& registry,auto key,size_t edge) {
    auto owner=registry.emplace(key,edge);
    if(!owner.second) parent[root(edge)]=root(owner.first->second);
  };
  for(size_t i=0;i<edges.size();++i) {
    if(blocks[i].empty()) throw std::invalid_argument("missing shared support provenance");
    for(const auto& cell:blocks[i]) connect(used,cell,i);
    if(support) {
      connect(endpoints,edges[i].a,i);
      connect(endpoints,edges[i].b,i);
      for(int64_t id:support->at(i).scan_ids) connect(scans,id,i);
    }
  }
  std::map<size_t,std::vector<size_t>> groups;
  for(size_t i=0;i<edges.size();++i) groups[root(i)].push_back(i);
  std::vector<Matrix6> result(edges.size());
  for(const auto& item:groups) {
    const auto& ids=item.second;
    if(ids.size()==1) {result[ids[0]]=edges[ids[0]].information;continue;}
    auto anchor=*std::min_element(ids.begin(),ids.end(),[&](size_t a,size_t b) {
      return std::tie(edges[a].b,edges[a].a)<std::tie(edges[b].b,edges[b].a);
    });
    Eigen::Vector3d origin=nodes.at(edges[anchor].b).raw.translation();
    std::vector<Matrix6> jacobians;
    Matrix6 sum=Matrix6::Zero();
    for(auto i:ids) {
      const auto& edge=edges[i];
      auto& target=nodes.at(edge.a).raw;
      const Eigen::Matrix3d R=target.linear().transpose();
      Eigen::Vector3d lever=target*edge.measurement.translation()-origin;
      Matrix6 J=Matrix6::Zero();
      J.topLeftCorner<3,3>()=R/rotation_length;
      J.bottomLeftCorner<3,3>()=-R*crossMatrix(lever)/rotation_length;
      J.bottomRightCorner<3,3>()=R;
      jacobians.push_back(J);sum+=J.transpose()*edge.information*J;
    }
    Eigen::SelfAdjointEigenSolver<Matrix6> eigen((sum+sum.transpose())*.5);
    if(eigen.info()!=Eigen::Success || !eigen.eigenvalues().allFinite()) throw std::runtime_error("invalid common information");
    Matrix6 shrink=eigen.eigenvectors()*(cap/eigen.eigenvalues().array().max(cap)).sqrt().matrix().asDiagonal()*eigen.eigenvectors().transpose();
    for(size_t j=0;j<ids.size();++j) {
      auto i=ids[j];const Matrix6& J=jacobians[j];
      Matrix6 change=J*shrink*J.inverse();
      Matrix6 adjusted=change.transpose()*edges[i].information*change;
      result[i]=.5*(adjusted+adjusted.transpose());
    }
  }
  return result;
}

std::vector<Matrix6> limitSharedInformation(const std::vector<GraphEdge>& edges,
    const std::vector<GraphNode>& nodes,const std::vector<std::vector<SupportBlock>>& blocks,
    double rotation_length,double cap) {
  return boundComponents(edges,nodes,blocks,rotation_length,cap,nullptr);
}

std::vector<Matrix6> limitLoopInformation(const std::vector<GraphEdge>& edges,
    const std::vector<GraphNode>& nodes,const std::vector<LoopSupport>& support,
    double rotation_length,double cap) {
  std::vector<std::vector<SupportBlock>> blocks;
  blocks.reserve(support.size());
  for(const auto& item:support) blocks.push_back(item.cells);
  return boundComponents(edges,nodes,blocks,rotation_length,cap,&support);
}

IndependentCheck verifyDisjointSupport(const Cloud& src_cloud,const Cloud& tgt_cloud,
    const Pose& world_from_source,const Pose& world_from_target,
    const Pose& measurement,const VerificationConfig& config) {
  IndependentCheck result;
  auto source=partition(src_cloud,world_from_source);
  auto target=partition(tgt_cloud,world_from_target);
  std::array<Cloud,2> src,tgt;
  auto& count=result.count;
  auto& support=result.cells;
  for(const auto& entry:source) {
    auto found=target.find(entry.first);if(found==target.end()) continue;
    const auto& key=entry.first;
    auto half=size_t((key[0]^key[1]^key[2])&1);
    ++count[half];support.push_back(key);src[half]+=entry.second;tgt[half]+=found->second;
  }
  Pose f=measurement,r=f.inverse();
  const Pose fs=f,rs=r;
  const auto a=measureCloudEdge(src[0],tgt[0],true,true,fs,config,f);
  const auto b=measureCloudEdge(tgt[1],src[1],true,true,rs,config,r);
  result.closure=f*r;
  result.measured=a.accepted && b.accepted;
  auto& reason=result.reason;
  reason="verified";
  if(!count[0] || !count[1]) reason="missing_disjoint_support";
  else if(!a.accepted) reason="forward_"+a.reason;
  else if(!b.accepted) reason="reverse_"+b.reason;
  else if(!independentClosure(f,r,.2,3.) || !independentClosure(f,rs,.2,3.) ||
          !independentClosure(fs,r,.2,3.)) reason="closure_or_fixed_measurement";
  if(reason=="verified") {
    // Invert left rotation / additive translation residuals into the reverse measurement frame.
    const Eigen::Matrix3d Rt=fs.linear().transpose();
    Matrix6 J=Matrix6::Zero();J.topLeftCorner<3,3>()=-Rt;J.bottomRightCorner<3,3>()=-Rt;
    J.bottomLeftCorner<3,3>()=-Rt*crossMatrix(fs.translation());
    result.information=.5*(a.information+J.transpose()*b.information*J);
  }
  return result;
}

void weightFrozenLoops(PoseGraph& graph,const std::function<Cloud::Ptr(int)>& load,
    const VerificationConfig& config,const std::string& mode,double weight,std::ostream& audit) {
  if(mode!="mask" && mode!="directional" && mode!="limited") throw std::invalid_argument("unknown experimental edge weighting");
  PoseGraph trial;trial.nodes=graph.nodes;
  std::vector<GraphEdge> measured;
  std::vector<std::vector<SupportBlock>> blocks;
  audit<<"target,source,decision,forward_cells,reverse_cells,closure_m,closure_deg,support_blocks\n";
  const Pose base=graph.nodes.at(0).raw.inverse();
  for(auto edge:graph.edges) {
    if(!edge.loop) {trial.edges.push_back(edge);continue;}
    const auto src_cloud=load(edge.b),tgt_cloud=load(edge.a);
    if(!src_cloud || !tgt_cloud) {
      audit<<edge.a<<','<<edge.b<<",incomplete_support,0,0,,,\n";
      continue;
    }
    auto check=verifyDisjointSupport(*src_cloud,*tgt_cloud,base*graph.nodes.at(edge.b).raw,
                                     base*graph.nodes.at(edge.a).raw,edge.measurement,config);
    const auto& reason=check.reason;
    const auto& count=check.count;
    const auto& closure=check.closure;
    auto& support=check.cells;
    audit<<edge.a<<','<<edge.b<<','<<reason<<','<<count[0]<<','<<count[1]<<',';
    if(check.measured) audit<<closure.translation().norm()<<','<<Eigen::AngleAxisd(closure.linear()).angle()*180/M_PI;
    else audit<<',';
    audit<<',';
    for(const auto& cell:support) audit<<cell[0]<<':'<<cell[1]<<':'<<cell[2]<<' ';
    audit<<'\n';
    if(reason!="verified") continue;
    if(mode!="mask") edge.information=weight*check.information;
    blocks.push_back(std::move(support));measured.push_back(edge);
  }
  if(mode=="limited") {
    auto info=limitSharedInformation(measured,trial.nodes,blocks,config.rotation_length,1e4*weight);
    for(size_t i=0;i<measured.size();++i) measured[i].information=info[i];
  }
  trial.edges.insert(trial.edges.end(),measured.begin(),measured.end());
  for(auto& n:trial.nodes) n.optimized=n.raw;
  if(!audit || !trial.optimize()) throw std::runtime_error("experimental frozen graph did not complete");
  graph=std::move(trial);
}
}
