#include "offline_contract.h"
#include "localization_fixture.h"
#include "loop_closure.h"
#include <btc.h>
#include <fstream>
#include <sstream>

using namespace sa_loop;
namespace {
void auxiliary_imu_refinement() {
  const Eigen::Vector3d up=Eigen::Vector3d(1.,0.,4.).normalized();
  const Eigen::Vector3d forward=Eigen::Vector3d::UnitY();
  std::vector<TimedPose> poses;
  std::vector<AccelerationSample> samples;
  std::vector<GraphNode> nodes;
  // Turning under constant acceleration. Subtracting odometric Δv should
  // leave gravity alone, even at coincident IMU and trajectory timestamps.
  for(int i=0;i<=2000;++i) {
    const double t=.01*i;
    Pose p=Pose::Identity();
    p.linear()=Eigen::AngleAxisd(.4*t,up).toRotationMatrix();
    p.translation()=.125*t*t*forward;
    if(i%5==0) poses.push_back({t,p});
    if(i%500==0) nodes.push_back({t,p,p});
    samples.push_back({t,p.linear().transpose()*(9.81*up+.25*forward)});
  }
  auto result=refineInertialAnchors(poses,samples,nodes);
  REQUIRE(result.reason.empty() && result.anchors.size()==nodes.size());
  REQUIRE((result.gravity+9.81*up).norm()<1.e-8);
  for(size_t i=0;i<nodes.size();++i)
    REQUIRE(result.anchors[i].matrix().isApprox(nodes[i].optimized.matrix(),1.e-8));
  // If only the estimated trajectory oscillates, its second derivative must
  // not feed back into an even larger height error.
  auto drifting=poses;
  for(auto& p:drifting) p.pose.translation()+=.15*std::sin(p.stamp)*up;
  result=refineInertialAnchors(drifting,samples,nodes);
  REQUIRE(result.reason.empty() && result.anchors.size()==nodes.size());
  for(size_t i=0;i<nodes.size();++i)
    REQUIRE((result.anchors[i].translation()-nodes[i].optimized.translation()).norm()<1.e-8);
  for(int i=0;i<=2000;++i) {
    const double t=.01*i;
    const Eigen::AngleAxisd R(.4*t,up);
    samples[i].force+=R.inverse()*(std::sin(M_PI*t/10.)*(.3*up+.15*forward));
  }
  result=refineInertialAnchors(poses,samples,nodes);
  REQUIRE(result.reason.empty() && result.anchors.size()==nodes.size());
  for(int i:{1,3}) {
    REQUIRE(validPose(result.anchors[i]));
    const Eigen::Vector3d delta=result.anchors[i].translation()-nodes[i].optimized.translation();
    REQUIRE((delta-(i==1?.1:-.1)*up).norm()<1.e-8);
    const auto change=result.anchors[i].linear()*nodes[i].optimized.linear().transpose();
    REQUIRE((i==1?1.:-1.)*(change*up).dot(forward)<-.001);
  }
  auto broken=samples;
  broken.erase(broken.begin()+750,broken.begin()+810);
  REQUIRE(refineInertialAnchors(poses,broken,nodes).anchors.empty());
  samples[1000].force.x()=std::numeric_limits<double>::quiet_NaN();
  REQUIRE(refineInertialAnchors(poses,samples,nodes).anchors.empty());
  REQUIRE(refineInertialAnchors(poses,{},nodes).anchors.empty());
}

Pose translated(double x) {Pose p=Pose::Identity();p.translation().x()=x;return p;}
bool poseClose(const Pose& a,const Pose& b,double translation=.2,double rotation=3.*M_PI/180) {
  return validPose(a) && validPose(b) && (a.translation()-b.translation()).norm()<=translation &&
    Eigen::AngleAxisd(a.linear().transpose()*b.linear()).angle()<=rotation;
}
std::vector<std::vector<std::string>> csv(const std::filesystem::path& path) {
  std::ifstream stream(path);REQUIRE(stream.good());std::string line;std::getline(stream,line);
  std::vector<std::vector<std::string>> result;
  while(std::getline(stream,line)) {std::vector<std::string> row;std::stringstream in(line);std::string field;
    while(std::getline(in,field,','))row.push_back(field);result.push_back(row);}
  return result;
}
void btc_bucket_matches_oracle() {
  ConfigSetting settings;
  settings.skip_near_num_=0;
  settings.similarity_threshold_=.7;
  settings.rough_dis_threshold_=.025;
  auto descriptor=[](Eigen::Vector3d edges,int frame) {
    BTC d;
    d.triangle_=edges; d.frame_number_=frame;
    d.binary_A_.occupy_array_={true,false}; d.binary_A_.summary_=1;
    d.binary_B_=d.binary_C_=d.binary_A_;
    return d;
  };
  for(const Eigen::Vector3d q:{Eigen::Vector3d(10.51,12.51,15.51),Eigen::Vector3d(10.49,12.49,15.49),
                               Eigen::Vector3d(60,80,100),Eigen::Vector3d(6000,8000,10000)}) {
    const double radius=q.norm()*settings.rough_dis_threshold_;
    for(double offset:{0.,.02,2.,radius,radius+.01}) {
      for(double age:{29.,30.}) {
        auto historic=descriptor(q+Eigen::Vector3d(offset,0,0),0);
        auto query=descriptor(q,1);
        BtcDescManager btc(settings);
        btc.frame_times_={0.,age};btc.min_time_separation_=30.;btc.plane_cloud_vec_.resize(2);
        btc.AddBtcDescs({historic});
        BtcSearchTrace trace;
        std::pair<int,double> best;
        std::pair<Eigen::Vector3d,Eigen::Matrix3d> transform;
        std::vector<std::pair<BTC,BTC>> matches;
        btc.SearchLoopWithTrace({query},best,transform,matches,&trace);
        // Singleton histories make the identity of every vote observable.
        const size_t exhaustive=age>=30. && (historic.triangle_-q).norm()<radius;
        REQUIRE(trace.max_votes==exhaustive);
      }
    }
  }
  // Select each (query, historic frame) separately on the same mixed database.
  const Eigen::Vector3d edges(10.49,12.49,15.49);
  BtcDescManager mixed(settings);
  mixed.frame_times_={0.,1.,39.,40.};mixed.min_time_separation_=30.;mixed.plane_cloud_vec_.resize(4);
  std::vector<BTC> history;
  for(int frame=0;frame<3;++frame) {
    for(int bit=0;bit<2;++bit) {
      auto h=descriptor(edges+Eigen::Vector3d(.02,0,0),frame);
      for(auto* vertex:{&h.binary_A_,&h.binary_B_,&h.binary_C_})
        vertex->occupy_array_={bit==0,bit==1};
      history.push_back(h);
    }
  }
  mixed.AddBtcDescs(history);
  for(const auto& pattern:history) {
    auto q=pattern;q.frame_number_=3;q.triangle_=edges;
    for(int frame=0;frame<3;++frame) {
      size_t expected=0;
      for(const auto& h:history)
        if(h.frame_number_==frame && mixed.frame_times_[3]-mixed.frame_times_[frame]>=30. &&
           (h.triangle_-q.triangle_).norm()<q.triangle_.norm()*settings.rough_dis_threshold_ &&
           binary_similarity(h.binary_A_,q.binary_A_)>settings.similarity_threshold_) ++expected;
      BtcSearchTrace trace;mixed.RankedCandidates({q},6,&trace,frame);
      REQUIRE(trace.max_votes==expected);
    }
  }
  auto invalid=descriptor(Eigen::Vector3d::Constant(1e30),0);
  bool rejected=false;
  const auto before=mixed.data_base_.begin()->second.size();
  try { mixed.AddBtcDescs({history[0],invalid}); } catch(const std::invalid_argument&) {rejected=true;}
  REQUIRE(rejected);
  REQUIRE(mixed.data_base_.begin()->second.size()==before);
}
void eligible_btc_hypothesis_reaches_backend() {
  ConfigSetting cfg; cfg.skip_near_num_=0; cfg.rough_dis_threshold_=.0001; cfg.icp_threshold_=.4;
  BtcDescManager btc(cfg);
  std::vector<BTC> historical,query,other;
  for(int i=0;i<14;++i) {
    BTC q; q.frame_number_=2; q.triangle_=Eigen::Vector3d(10+i,20+i,25+i);
    q.binary_A_.occupy_array_={true};q.binary_A_.summary_=1;
    q.binary_B_=q.binary_C_=q.binary_A_;
    q.binary_A_.location_=Eigen::Vector3d(i,0,0);
    q.binary_B_.location_=Eigen::Vector3d(i,1,0);
    q.binary_C_.location_=Eigen::Vector3d(i,0,1);
    q.center_=(q.binary_A_.location_+q.binary_B_.location_+q.binary_C_.location_)/3.;
    query.push_back(q);
    BTC h=q;h.frame_number_=0;
    if(i>=5) {
      for(auto* b:{&h.binary_A_,&h.binary_B_,&h.binary_C_}) b->location_.x()+=10.;
      h.center_.x()+=10.;
    } else { auto alternate=h;alternate.frame_number_=1;other.push_back(alternate); }
    historical.push_back(h);
  }
  for(int frame=0;frame<3;++frame) {
    Planes::Ptr planes(new Planes);
    for(float x:{0.f,1.f}) {
      pcl::PointXYZINormal p{};p.x=x;p.normal_x=1;planes->push_back(p);
      if(frame==0 && x==0.f){p.x+=10;planes->push_back(p);}
    }
    btc.plane_cloud_vec_.push_back(planes);
  }
  btc.AddBtcDescs(historical);btc.AddBtcDescs(other);
  const auto ranked=btc.RankedCandidates(query,6);
  REQUIRE(ranked.size()==1);REQUIRE(ranked.front().target==0);
  REQUIRE(ranked.front().triangles.size()==9);
  REQUIRE(std::abs(ranked.front().transform.first.x()-10.)<1e-8);
  // Extra nonmatching patches reduce the coarse fraction; real local
  // support and distinct corners still provide a seed for independent ICP.
  for(int i=0;i<8;++i) {
    pcl::PointXYZINormal p{};p.x=100.f+i;p.normal_x=1.f;
    btc.plane_cloud_vec_.back()->push_back(p);
  }
  REQUIRE(btc.RankedCandidates(query,6,nullptr,-1,2,true).empty());
  const auto weak=btc.RankedCandidates(query,6,nullptr,-1,2,true,true);
  REQUIRE(weak.size()==1 && weak.front().weak && weak.front().seed_method=="corner_consensus");
  // A coplanar patch 20 m away along the wall has the same normal and residual.
  for(auto& p:*btc.plane_cloud_vec_[0]) p.y+=20.f;
  REQUIRE(btc.RankedCandidates(query,6).empty());
  REQUIRE(btc.RankedCandidates(query,6,nullptr,-1,2,true,true).empty());
}
void btc_local_support_before_budget() {
  ConfigSetting cfg;
  cfg.skip_near_num_=0;
  cfg.icp_threshold_=1.; // All three geometric seeds exercise the weak-candidate budget.
  cfg.rough_dis_threshold_=.0001;
  BtcDescManager btc(cfg);
  std::vector<BTC> query;
  for(int i=0;i<6;++i) {
    BTC triangle;
    triangle.frame_number_=3;
    triangle.triangle_=Eigen::Vector3d(10+i,20+i,25+i);
    triangle.binary_A_.occupy_array_={true};
    triangle.binary_A_.summary_=1;
    triangle.binary_B_=triangle.binary_C_=triangle.binary_A_;
    triangle.binary_A_.location_={double(i),0.,0.};
    triangle.binary_B_.location_={double(i),1.,0.};
    triangle.binary_C_.location_={double(i),0.,1.};
    triangle.center_=(triangle.binary_A_.location_+triangle.binary_B_.location_+triangle.binary_C_.location_)/3.;
    query.push_back(triangle);
    for(int historical=0;historical<3;++historical) {
      triangle.frame_number_=historical;
      btc.AddBtcDescs({triangle});
    }
  }
  // The distant extensions of one/two patches agree with the entire wall.
  // Target two actually observes six out of eight patches from the query.
  for(int frame=0;frame<=3;++frame) {
    Planes::Ptr planes(new Planes);
    for(int i=0;i<(frame<2?frame+1:8);++i) {
      pcl::PointXYZINormal patch{};
      patch.y=10.f*i;
      if(frame==2 && i>=6) patch.normal_y=1.f;
      else patch.normal_x=1.f;
      planes->push_back(patch);
    }
    btc.plane_cloud_vec_.push_back(planes);
  }
  auto verify=[&]() {
    const auto candidates=btc.RankedCandidates(query,6,nullptr,-1,1,true,true);
    REQUIRE(candidates.size()==1);
    REQUIRE(candidates.front().target==2);
    REQUIRE(std::abs(candidates.front().score-.75)<1e-8);
  };
  verify();
  // Later generated frames must not replace the plane cloud belonging to this query.
  btc.plane_cloud_vec_.emplace_back(new Planes);
  verify();
}

void btc_half_open_voxels_and_retry() {
  ConfigSetting cfg;
  std::string file=std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml";
  load_config_setting(file,cfg);
  BtcDescManager btc(cfg);
  auto cloud=Cloud::Ptr(new Cloud);
  for(int x=0;x<3;++x) for(int y=0;y<4;++y) {
    pcl::PointXYZI p{};p.x=-.5f+.01f*x;p.y=.01f*y;p.z=.1f;cloud->push_back(p);
  }
  auto sampled=*cloud;
  down_sampling_voxel(sampled,.5);
  REQUIRE(sampled.size()==1);
  std::vector<BTC> descriptors;
  auto oversized=Cloud::Ptr(new Cloud(*cloud));
  // A projection grid wider than a representable image must leave frame zero available.
  // These spaced points use a horizontal fallback plane with an in-band height.
  oversized->clear();
  for(int i=0;i<8;++i) {
    pcl::PointXYZI p{};p.x=i==7?1.e9f:float(i);p.z=0;oversized->push_back(p);
  }
  bool rejected=false;
  try {btc.GenerateBtcDescs(oversized,0,descriptors);}
  catch(const std::invalid_argument&) {rejected=true;}
  REQUIRE(rejected);
  REQUIRE(btc.plane_cloud_vec_.empty() && btc.history_binary_list_.empty());
  btc.GenerateBtcDescs(cloud,0,descriptors);
  REQUIRE(btc.plane_cloud_vec_.size()==1 && btc.plane_cloud_vec_[0]->size()==1);
}

void consensus_refit_uses_distinct_corners() {
  BtcCandidate seed;
  BTC a{}, b{};
  a.binary_A_.location_={0,0,0};a.binary_B_.location_={1,0,0};a.binary_C_.location_={0,1,0};
  b=a;
  for(auto* corner:{&b.binary_A_,&b.binary_B_,&b.binary_C_}) corner->location_.x()+=.2;
  seed.triangles.assign(6,{a,b});
  REQUIRE(refitConsensus(seed));
  REQUIRE(seed.distinct_corners==3);
  REQUIRE((seed.transform.first-Eigen::Vector3d(.2,0,0)).norm()<1e-9);
  REQUIRE((seed.transform.second-Eigen::Matrix3d::Identity()).norm()<1e-9);
  // An isolated bad corner biases the preliminary robust fit. It lies
  // outside the final consensus and must not bias the returned transform.
  auto contaminated=seed;
  BTC extra=a,observed=b;
  for(auto* p:{&extra.binary_A_,&extra.binary_B_,&extra.binary_C_}) p->location_.z()+=1.;
  for(auto* p:{&observed.binary_A_,&observed.binary_B_,&observed.binary_C_}) p->location_.z()+=1.;
  observed.binary_C_.location_.x()+=1.5;
  contaminated.triangles.emplace_back(extra,observed);
  REQUIRE(refitConsensus(contaminated));
  REQUIRE(contaminated.transform.first.isApprox(Eigen::Vector3d(.2,0,0),1e-8));
  REQUIRE(contaminated.transform.second.isApprox(Eigen::Matrix3d::Identity(),1e-8));
  const auto good=seed;
  auto previous=seed.transform;
  b.binary_C_.location_.x()+=1;
  seed.triangles.emplace_back(a,b);
  REQUIRE(!refitConsensus(seed));REQUIRE(seed.distinct_corners==2);
  REQUIRE(seed.transform.first.isApprox(previous.first));
  a.binary_C_.location_={2,1e-8,0}; seed.triangles.assign(6,{a,a});
  REQUIRE(!refitConsensus(seed));
  BtcCandidate misleading;
  BTC x,y;
  x.binary_A_.location_={0,0,0};x.binary_B_.location_={1,0,0};x.binary_C_.location_={0,1,0};
  y=x;y.binary_C_.location_={0,4,0};
  misleading.triangles.emplace_back(x,y);
  x.binary_A_.location_={2,0,0};x.binary_B_.location_={3,0,0};
  y=x;y.binary_C_.location_={0,4,0};
  misleading.triangles.emplace_back(x,y);
  REQUIRE(!refitConsensus(misleading));
  std::vector<BtcCandidate> weak={seed,good,good,good};
  for(int i=0;i<4;++i) {weak[i].target=i;weak[i].weak=true;weak[i].score=.49-.01*i;}
  for(int budget:{1,2}) {
    BtcSearchTrace trace;
    for(const auto& candidate:weak) trace.candidates.push_back({candidate.target,7,6,candidate.score});
    auto fit=scheduleBtcSeeds({good,good},weak,budget,true,&trace);
    auto old=scheduleBtcSeeds({good,good},weak,budget,false,nullptr);
    REQUIRE(fit.size()==size_t(2+budget) && fit.size()==old.size());
    REQUIRE(trace.candidates.front().rejection=="degenerate_no_qualified_seed");
    REQUIRE(trace.candidates.back().rejection=="weak_budget_exhausted");
    for(int i=0;i<budget;++i) REQUIRE(fit[i+2].target==i+1 && old[i+2].target==i+1);
  }
}
void fallback_after_geometric_rejection() {
  for(bool first_geometry:{false,true}) {
    LoopSelection selected;
    REQUIRE(!selected.consider(LoopSource::Btc,71,first_geometry,false));
    REQUIRE(selected.consider(LoopSource::Btc,70,true,true));
    REQUIRE(!selected.consider(LoopSource::Btc,69,true,true));
    REQUIRE(!selected.consider(LoopSource::Nearest,70,true,true));
    REQUIRE(selected.done(LoopSource::Nearest));
  }
}
void adjacency_is_frame_invariant() {
  Pose previous=Pose::Identity(),current=Pose::Identity(),world=translated(100);
  const Eigen::Vector3d point(2,3,0);
  current.linear()=Eigen::AngleAxisd(.015,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for(double dx:{.1,1.}) {
    current.translation().x()=dx;
    for(double yaw:{0.,1.2}) {
      world.linear()=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
      REQUIRE(consistentCorrections(previous,current,point,.5,5.)==(dx<.5));
      REQUIRE(consistentCorrections(world*previous*world.inverse(),world*current*world.inverse(),
                                    world*point,.5,5.)==(dx<.5));
    }
  }
  REQUIRE(!consistentCorrections(previous,current,point,100.,.2));
}
void nearest_registration_requires_cloud_evidence() {
  Cloud target,source;
  const Pose truth=fixture::truth();
  for(int axis=0;axis<3;++axis) for(int i=1;i<=20;++i) for(int j=1;j<=20;++j) {
    Eigen::Vector3d p=Eigen::Vector3d::Zero();
    p[(axis+1)%3]=i*.1;p[(axis+2)%3]=j*.1;
    pcl::PointXYZI pt{};pt.getVector3fMap()=p.cast<float>();target.push_back(pt);
    pt.getVector3fMap()=(truth.inverse()*p).cast<float>();source.push_back(pt);
  }
  Pose seed=truth;seed.translation()+=Eigen::Vector3d(.08,-.04,.04);
  // The descriptor sees too few sparse patches for its ICP. Its nondegenerate
  // corner consensus still seeds an independently observable dense alignment.
  ConfigSetting config;
  BtcDescManager btc(config);
  btc.plane_cloud_vec_={Planes::Ptr(new Planes),Planes::Ptr(new Planes)};
  BtcCandidate candidate;
  candidate.transform={seed.translation(),seed.linear()};
  candidate.target=0;
  REQUIRE(!btc.PrepareDenseSeed(1,candidate));
  candidate.seed_method="corner_consensus";
  REQUIRE(btc.PrepareDenseSeed(1,candidate));
  REQUIRE(candidate.seed_method=="corner_consensus_dense_fallback");
  Pose initial=Pose::Identity();
  initial.linear()=candidate.transform.second;initial.translation()=candidate.transform.first;
  Pose fit=seed;
  int attempts=0;
  REQUIRE(measureCloudEdge(source,target,true,true,initial,{},fit,attempts,false).accepted);
  REQUIRE(attempts==1);
  REQUIRE(poseClose(fit,truth,.035,.025));
  REQUIRE(!measureCloudEdge(source,target,false,true,seed,{},fit).accepted);
  REQUIRE(!measureCloudEdge(source,target,true,false,seed,{},fit).accepted);
  target.resize(400);source.resize(400);
  REQUIRE(!measureCloudEdge(source,target,true,true,seed,{},fit).accepted);
}
void directional_weight_bounds_correlated_edges() {
  GraphEdge e;e.loop=true;e.a=0;e.b=1;e.information=Matrix6::Identity()*200;
  e.information(5,5)=5.;
  std::vector<GraphEdge> edges={e,e,e};
  std::vector<GraphNode> nodes(4);
  for(int i=0;i<3;++i) edges[i].b=i+1;
  std::vector<std::vector<SupportBlock>> support={{{0,0,0}},{{0,0,0}},{{8,2,1}}};
  auto weights=limitSharedInformation(edges,nodes,support,2.,100.);
  REQUIRE(weights.size()==3 && weights[0](5,5)<weights[0](4,4));
  REQUIRE((weights[0]+weights[1]).diagonal().maxCoeff()<=400.+1e-8);
  REQUIRE(weights[0](4,4)+weights[1](4,4)<=100.+1e-8);
  REQUIRE(weights[2].isApprox(e.information));
  // A global change of coordinates must preserve information in each edge's local basis.
  for(size_t i=0;i<nodes.size();++i) nodes[i].raw=translated(i*1.5);
  edges[1].a=2;edges[1].measurement=translated(2.);
  auto before=limitSharedInformation(edges,nodes,support,2.,100.);
  Pose world=translated(250.);
  world.linear()=Eigen::AngleAxisd(.8,Eigen::Vector3d(.2,.3,.5).normalized()).toRotationMatrix();
  for(auto& node:nodes) node.raw=world*node.raw;
  auto after=limitSharedInformation(edges,nodes,support,2.,100.);
  for(size_t i=0;i<after.size();++i) REQUIRE(after[i].isApprox(before[i],1e-9));
  std::swap(edges[0],edges[1]);
  auto reordered=limitSharedInformation(edges,nodes,support,2.,100.);
  REQUIRE(reordered[0].isApprox(before[1],1e-9) && reordered[1].isApprox(before[0],1e-9));
  auto missing=support;missing[0].clear();
  bool failed=false;
  try { limitSharedInformation(edges,nodes,missing,2.,100.); }
  catch(const std::invalid_argument&) {failed=true;}
  REQUIRE(failed);
  REQUIRE(!independentClosure(Pose::Identity(),translated(.4),.2,3.));
  REQUIRE(independentClosure(translated(1.),translated(-1.),.2,3.));
}
void geometry() {
  Cloud target,source;Planes tp,sp;const Pose truth=fixture::truth();
  for(int axis=0;axis<3;++axis)for(int i=1;i<=20;++i)for(int j=1;j<=20;++j) {
    Eigen::Vector3d p=Eigen::Vector3d::Zero(),n=Eigen::Vector3d::Unit(axis);
    p[(axis+1)%3]=i*.1;p[(axis+2)%3]=j*.1;
    pcl::PointXYZI t;t.getVector3fMap()=p.cast<float>();target.push_back(t);
    t.getVector3fMap()=(truth.inverse()*p).cast<float>();source.push_back(t);
    pcl::PointXYZINormal plane;plane.getVector3fMap()=p.cast<float>();plane.getNormalVector3fMap()=n.cast<float>();tp.push_back(plane);
    plane.getVector3fMap()=(truth.inverse()*p).cast<float>();plane.getNormalVector3fMap()=(truth.linear().transpose()*n).cast<float>();sp.push_back(plane);
  }
  VerificationConfig cfg;
  const auto result=verifyRegistration(source,target,sp,tp,truth,cfg);
  REQUIRE(result.accepted);REQUIRE(result.rmse<1e-5);REQUIRE(result.information.allFinite());
  const Eigen::Matrix3d target_axes=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d source_axes=Eigen::AngleAxisd(-.4,Eigen::Vector3d::UnitY()).toRotationMatrix();
  Pose descriptor=Pose::Identity();
  descriptor.linear()=target_axes*truth.linear()*source_axes.transpose();
  descriptor.translation()=target_axes*truth.translation();
  const auto restored=descriptorToAnchorMeasurement(descriptor,target_axes,source_axes);
  REQUIRE(restored.matrix().isApprox(truth.matrix(),1e-12));
  // These two views share the entire scene. A profile may still require
  // the sensor anchors to describe the same local place.
  const double separation=truth.translation().norm();
  for(double limit:{0.,separation,separation*.5}) {
    auto local=result;
    local.checkAnchorDistance(separation,limit);
    REQUIRE(local.accepted==(limit==0. || limit==separation));
    if(!local.accepted) {
      REQUIRE(local.reason=="anchor_distance");
      LoopSelection selection;
      REQUIRE(!selection.consider(LoopSource::Btc,0,local.accepted,true));
      REQUIRE(selection.consider(LoopSource::Btc,1,true,true));
    }
  }
  REQUIRE(result.information.isApprox(result.information.transpose(),1e-9));
  REQUIRE(!verifyRegistration(source,target,sp,tp,truth.inverse(),cfg).accepted);
  REQUIRE(!verifyRegistration(source,target,sp,tp,translated(20),cfg).accepted);
  Cloud plane_cloud;Planes planes;
  for(size_t i=0;i<400;++i){plane_cloud.push_back(target[i]);planes.push_back(tp[i]);}
  const auto flat=verifyRegistration(plane_cloud,plane_cloud,planes,planes,Pose::Identity(),cfg);
  REQUIRE(!flat.accepted);REQUIRE(flat.reason=="unobservable");
  Matrix6 ca=.04*Matrix6::Identity(),cb=.02*Matrix6::Identity();
  ca(2,4)=ca(4,2)=.03; // Correlated world yaw and y position at the first endpoint.
  const auto info=odometryInformation(translated(0.),translated(3.),ca,cb);
  REQUIRE(std::abs(info(3,3)-1./.06)<1e-10);
  REQUIRE(std::abs(info(4,4)-1./(.06+9.*.04+6.*.03))<1e-10);
  REQUIRE(std::abs(info(5,5)-1./(.06+9.*.04))<1e-10);
  const Pose world=fixture::truth();
  Matrix6 axes=Matrix6::Zero();
  axes.topLeftCorner<3,3>()=axes.bottomRightCorner<3,3>()=world.linear();
  REQUIRE(odometryInformation(world,world*translated(3.),axes*ca*axes.transpose(),
                              axes*cb*axes.transpose()).isApprox(info,1e-10));
  REQUIRE(consistentOdometry(translated(0),translated(.4),Matrix6::Identity(),Matrix6::Identity(),Pose::Identity()));
  REQUIRE(!consistentOdometry(translated(0),translated(30),Matrix6::Identity(),Matrix6::Identity(),Pose::Identity()));
  REQUIRE(consistentOdometry(translated(0),translated(30),100.*Matrix6::Identity(),100.*Matrix6::Identity(),Pose::Identity()));
  Matrix6 uncertain=Matrix6::Identity()*1e-4;uncertain.topLeftCorner<3,3>()*=100.;
  Pose offset=translated(10.);offset.translation().y()=-1.;
  REQUIRE(consistentOdometry(translated(0),translated(10),uncertain,uncertain,offset));
  auto invalid=Matrix6::Identity().eval();invalid(0,0)=-1.;
  REQUIRE(!consistentOdometry(translated(0),translated(0),invalid,uncertain,Pose::Identity()));
  Matrix6 stress=Matrix6::Zero();stress.topLeftCorner<3,3>().diagonal().setConstant(1e-4);
  stress.bottomRightCorner<3,3>().diagonal().setConstant(1e307);
  auto asymmetric=stress;asymmetric(3,4)=1e307;
  REQUIRE(!consistentOdometry(translated(0),translated(1e154),asymmetric,stress,Pose::Identity()));
  auto indefinite=stress;indefinite(0,0)=-1.;
  REQUIRE(!consistentOdometry(translated(0),translated(1e154),indefinite,stress,Pose::Identity()));
}
double graphCost(const PoseGraph& graph) {
  double sum=0;
  for(const auto& edge:graph.edges) {
    const Pose relative=graph.nodes[edge.a].optimized.inverse()*graph.nodes[edge.b].optimized;
    Eigen::Quaterniond rotation(relative.linear()*edge.measurement.linear().transpose());
    if(rotation.w()<0)rotation.coeffs()*=-1;
    Eigen::Matrix<double,6,1> error;error<<2*rotation.vec(),relative.translation()-edge.measurement.translation();
    const double squared=error.dot(edge.information*error);
    sum+=.5*((edge.loop && squared>1.) ? 2*std::sqrt(squared)-1. : squared);
  }return sum;
}
PoseGraph graphFixture() {
  PoseGraph graph;
  for(int i=0;i<3;++i)graph.nodes.push_back({double(i),translated(i*1.2),translated(i*1.2)});
  for(int i=0;i<2;++i)graph.edges.push_back({i,i+1,translated(1.2),Matrix6::Identity()*10,false});
  graph.edges.push_back({0,2,translated(2.),Matrix6::Identity()*1000,true});return graph;
}
bool improves(const PoseGraph& before,const PoseGraph& after) {
  const double before_error=std::abs(before.nodes.back().optimized.translation().x()-2.);
  const double after_error=std::abs(after.nodes.back().optimized.translation().x()-2.);
  return std::isfinite(after_error) && after_error<before_error-1e-9 && graphCost(after)<=graphCost(before)+1e-9;
}
void pgo() {
  auto graph=graphFixture();const auto original=graph;const auto before=graph.nodes;const double cost=graphCost(graph);
  REQUIRE(graph.optimize());REQUIRE(graph.nodes.front().optimized.matrix().isApprox(before.front().optimized.matrix(),1e-12));
  REQUIRE(graphCost(graph)<=cost+1e-9);
  REQUIRE(improves(original,graph));
  const auto optimized=graph.nodes;
  graph.edges.back().information(0,0)=std::numeric_limits<double>::quiet_NaN();
  REQUIRE(!graph.optimize());
  for(size_t i=0;i<graph.nodes.size();++i) REQUIRE(graph.nodes[i].optimized.matrix().isApprox(optimized[i].optimized.matrix(),1e-12));
  // A nonvertical map frame is valid. Constrain tilt in this frame, leaving
  // the rotation about the actual gravity direction free to follow the edge.
  PoseGraph inertial;
  const Eigen::Vector3d gravity_direction=Eigen::Vector3d::UnitX();
  inertial.nodes={{0.,Pose::Identity(),Pose::Identity()},{1.,Pose::Identity(),Pose::Identity()}};
  Pose measurement=Pose::Identity();
  measurement.linear()=(Eigen::AngleAxisd(.12,Eigen::Vector3d::UnitX())*
                        Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitY())).toRotationMatrix();
  inertial.edges.push_back({0,1,measurement,Matrix6::Identity()*100,false});
  REQUIRE(inertial.optimize(gravity_direction,.001));
  const auto rotation=inertial.nodes[1].optimized.linear();
  REQUIRE((rotation*gravity_direction-gravity_direction).norm()<.001);
  REQUIRE(std::abs(rotation(2,1)-std::sin(.12))<.002);
  const auto out=fixture::output("pgo");std::ofstream log(out/"poses.tum");
  for(const auto& node:graph.nodes)writePose(log,node.stamp,node.optimized);
}
void rawAndCorrected() {
  auto graph=graphFixture();const auto before=graph.nodes;REQUIRE(graph.optimize());
  for(size_t i=0;i<graph.nodes.size();++i){
    REQUIRE(graph.nodes[i].raw.matrix().isApprox(before[i].raw.matrix(),1e-12));
    REQUIRE((graph.correctionAt(graph.nodes[i].stamp)*graph.nodes[i].raw).matrix().isApprox(graph.nodes[i].optimized.matrix(),1e-9));
  }
  REQUIRE(validPose(graph.correctionAt(.5)));REQUIRE(validPose(graph.correctionAt(10.)));
}
Cloud::Ptr scene(const std::string& name) {
  Cloud::Ptr result(new Cloud);
  for(const auto& p:fixture::cloud(name)){pcl::PointXYZI q;q.getVector3fMap()=p.getVector3fMap();q.intensity=1.;result->push_back(q);}
  return result;
}
std::filesystem::path backend(const std::string& name,const std::vector<double>& stamps,const std::vector<double>& positions,const std::string& scene_name="btc_observable",const Matrix6& covariance=Matrix6::Identity()) {
  const auto out=fixture::output(name);LoopConfig cfg;cfg.enabled=true;cfg.offline=true;
  cfg.output_dir=out.string();cfg.btc_config=std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml";
  cfg.submap_seconds=.5;cfg.voxel=.1; // fixture spacing is .1 m; retain plane extraction support
  auto cloud=scene(scene_name);const Cloud saved=*cloud;
  // Record actual extraction support even when retrieval returns no candidate.
  ConfigSetting btc_config;std::string btc_path=cfg.btc_config;load_config_setting(btc_path,btc_config);
  BtcDescManager diagnostic(btc_config);std::vector<BTC> descriptors;
  diagnostic.GenerateBtcDescs(voxelFilter(*cloud,cfg.voxel),0,descriptors);
  std::ofstream support(out/"btc_support.json");support<<"{\"planes\":"<<diagnostic.plane_cloud_vec_.front()->size()
    <<",\"binary_descriptors\":"<<diagnostic.history_binary_list_.front().size()<<",\"triangles\":"<<descriptors.size()<<"}\n";support.close();
  ros::NodeHandle node;LoopClosureBackend worker(cfg,node);
  for(size_t i=0;i<stamps.size();++i)for(double offset:{0.,.5}) {
    FrontendSnapshot frame;frame.stamp=stamps[i]+offset;frame.pose=translated(positions[i]);frame.cloud=cloud;
    frame.covariance=covariance;
    const auto original_pose=frame.pose;
    worker.submit(frame);REQUIRE(frame.pose.matrix().isApprox(original_pose.matrix(),1e-12));
  }
  worker.finish();REQUIRE(cloud->size()==saved.size());
  for(size_t i=0;i<cloud->size();++i)REQUIRE((*cloud)[i].getVector3fMap()==saved[i].getVector3fMap());
  return out;
}
int loopCount(const std::filesystem::path& out) {
  int result=0;for(const auto& row:csv(out/"graph_edges.csv")){REQUIRE(row.size()==10);result+=std::stoi(row[2]);}return result;
}
int wrongLoops(const std::filesystem::path& out,const std::vector<Pose>& truth) {
  int wrong=0;
  for(const auto& row:csv(out/"graph_edges.csv"))if(std::stoi(row[2])) {
    const int a=std::stoi(row[0]),b=std::stoi(row[1]);REQUIRE(a>=0 && b>=0 && a<int(truth.size()) && b<int(truth.size()));
    Pose measurement=Pose::Identity();measurement.translation()=Eigen::Vector3d(std::stod(row[3]),std::stod(row[4]),std::stod(row[5]));
    measurement.linear()=Eigen::Quaterniond(std::stod(row[9]),std::stod(row[6]),std::stod(row[7]),std::stod(row[8])).toRotationMatrix();
    wrong+=!poseClose(measurement,truth[a].inverse()*truth[b]);
  }return wrong;
}
void temporal() {
  auto close=backend("excluded",{1.,2.},{0.,0.});
  auto pending=backend("pending",{1.,40.},{0.,.4});
  auto inconsistent=backend("inconsistent",{1.,40.,41.},{0.,.4,2.});
  REQUIRE(loopCount(close)==0 && loopCount(pending)==0 && loopCount(inconsistent)==0);
  for(const auto& row:csv(close/"loops.csv"))REQUIRE(std::stoi(row[1])==-1);
  const auto rows=csv(pending/"loops.csv");REQUIRE(rows.back().back()=="pending_consistency");
  REQUIRE(csv(inconsistent/"loops.csv").back().back()=="pending_consistency");
}
void positive() {
  const auto out=backend("positive",{1.,2.,40.,41.},{0.,0.,.4,.4});
  REQUIRE(loopCount(out)>=2);REQUIRE(wrongLoops(out,std::vector<Pose>(4,Pose::Identity()))==0);
  const auto rows=csv(out/"submaps.csv");REQUIRE(rows.size()==4);
  REQUIRE(std::abs(std::stod(rows.back()[5]))<std::abs(std::stod(rows.back()[2])));
}
void proximity_proposals_require_revisit_evidence() {
  ros::NodeHandle node("~/proximity");
  node.setParam("loop_closure/enabled",true);
  node.setParam("loop_closure/btc_config",std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml");
  // Request a proposal even if the descriptor path has no eligible triangle set.
  node.setParam("loop_closure/min_triangles",100000);
  auto run=[&](const std::string& name,double radius,double first_revisit,double drift,bool planar) {
    auto out=fixture::output(name);
    node.setParam("loop_closure/proximity_radius_m",radius);
    auto cfg=loadLoopConfig(node,out.string(),true);
    auto target=scene(planar?"plane":"observable");
    const auto query=Cloud::Ptr(new Cloud);
    Pose turn=translated(.25);
    turn.linear()=Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for(auto p:*target) {
      p.getVector3fMap()=(turn.inverse()*p.getVector3fMap().cast<double>()).cast<float>();
      query->push_back(p);
    }
    LoopClosureBackend worker(cfg,node);
    for(double stamp:{1.,first_revisit,first_revisit+2.}) for(double offset:{0.,1.}) {
      FrontendSnapshot s;
      s.stamp=stamp+offset;
      s.cloud=stamp==1.?target:query;
      if(stamp!=1.) s.pose=translated(drift)*turn;
      worker.submit(s);
    }
    worker.finish();
    return out;
  };
  const auto detected=run("proximity_return",1.,40.,.10,false);
  REQUIRE(loopCount(detected)==2);
  for(const auto& edge:csv(detected/"graph_edges.csv")) if(edge[2]=="1") {
    REQUIRE(edge[0]=="0");
    // The measurement must come from the two clouds, not the biased seed.
    REQUIRE(std::abs(std::stod(edge[3])-.25)<.035);
    REQUIRE(std::abs(std::stod(edge[8]))>.99);
  }
  REQUIRE(loopCount(run("proximity_disabled",0.,40.,.10,false))==0);
  REQUIRE(loopCount(run("proximity_distant",.2,40.,.10,false))==0);
  REQUIRE(loopCount(run("proximity_recent",1.,4.,.10,false))==0);
  REQUIRE(loopCount(run("proximity_unobservable",1.,40.,.10,true))==0);
  REQUIRE(loopCount(run("proximity_excessive_shift",1.,40.,.35,false))==0);
}
LoopConfig realtimeConfig(const std::string& name) {
  LoopConfig cfg;
  cfg.enabled=true;
  cfg.queue_limit=1;
  cfg.submap_distance=100.;
  cfg.output_dir=fixture::output(name).string();
  cfg.btc_config=std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml";
  return cfg;
}
void realtime_submap_queue_preserves_all_frames() {
  const auto cfg=realtimeConfig("realtime_submap_queue");
  const std::filesystem::path out(cfg.output_dir);
  ros::NodeHandle node;
  Cloud::Ptr cloud(new Cloud);
  pcl::PointXYZI point{};point.intensity=7.;
  for(int i=0;i<128;++i) cloud->push_back(point);
  constexpr int count=257, frames_per_submap=33;
  {
    LoopClosureBackend backend(cfg,node);
    for(int i=0;i<count;++i) {
      FrontendSnapshot frame;
      frame.stamp=1.+i/32.;
      frame.pose=translated(i*.5);
      frame.cloud=cloud;
      backend.submit(frame);
    }
    backend.finish();
    backend.finish();
  }
  const auto anchors=csv(out/"submaps.csv");
  REQUIRE(anchors.size()==(count+frames_per_submap-1)/frames_per_submap);
  for(size_t i=0;i<anchors.size();++i) {
    REQUIRE(anchors[i].back()=="1");
    const int first=int(i)*frames_per_submap;
    REQUIRE(std::stod(anchors[i][1])==1.+first/32.);
    Cloud points;
    REQUIRE(pcl::io::loadPCDFile((out/"submaps"/(std::to_string(i)+".pcd")).string(),points)==0);
    REQUIRE(points.size()==size_t(std::min(frames_per_submap,count-first)));
    for(size_t k=0;k<points.size();++k) REQUIRE(std::abs(points[k].x-.5*k)<1e-5);
  }
  for(const auto* name:{"online_trajectory.tum","optimized_trajectory.tum"}) {
    std::ifstream input(out/name);
    std::string row;int i=0;
    while(std::getline(input,row)) {
      std::istringstream fields(row);double timestamp;
      REQUIRE(fields>>timestamp);
      REQUIRE(timestamp==1.+i/32.);++i;
    }
    REQUIRE(i==count);
  }
  std::ifstream input(out/"backend_summary.json");
  std::string summary;std::getline(input,summary);
  REQUIRE(summary.find("\"skipped_frames\":0")!=std::string::npos);
  REQUIRE(summary.find("\"queue_unit\":\"submaps\"")!=std::string::npos);
  REQUIRE(summary.find("\"max_queue\":1,")!=std::string::npos);
}
void realtime_submap_queue_propagates_failure() {
  ros::NodeHandle node;
  for(bool file_failure:{false,true}) {
    const auto cfg=realtimeConfig(file_failure?"failed_submap_file":"failed_frame_order");
    LoopClosureBackend backend(cfg,node);
    if(file_failure) {
      // Make the first cloud's output path unwritable even when run as root.
      REQUIRE(std::filesystem::create_directory(std::filesystem::path(cfg.output_dir)/"submaps/0.pcd"));
    }
    FrontendSnapshot frame;
    Cloud::Ptr cloud(new Cloud);cloud->push_back(pcl::PointXYZI{});frame.cloud=cloud;
    bool failed=false;
    try {
      for(int i=0;i<12;++i) {
        frame.stamp=file_failure?1.+i:1.;
        backend.submit(frame);
      }
      backend.finish();
    } catch(const std::exception&) {failed=true;}
    REQUIRE(failed);
    bool finish_failed=false;
    try {backend.finish();} catch(const std::exception&) {finish_failed=true;}
    REQUIRE(finish_failed);
    REQUIRE(!std::filesystem::exists(std::filesystem::path(cfg.output_dir)/"backend_summary.json"));
  }
}
void partial_cloud_is_excluded_by_both_sources() {
  const auto cloud=scene("btc_observable");
  ros::NodeHandle node,private_node("~");
  const char* prior=std::getenv("YH_LIVO_ACCURACY_OUTPUT");
  const std::string saved=prior?prior:"";
  for(bool independent:{false,true}) {
    auto out=fixture::output(independent?"partial_independent":"partial_btc_nearest");
    LoopConfig cfg;cfg.enabled=true;cfg.offline=true;cfg.output_dir=out.string();
    cfg.btc_config=std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml";
    cfg.submap_seconds=.5;cfg.voxel=.1;
    setenv("YH_LIVO_ACCURACY_OUTPUT",cfg.output_dir.c_str(),1);
    private_node.setParam("evaluation/accuracy_graph",true);
    private_node.setParam("evaluation/loop_retrieval",std::string("combined"));
    private_node.setParam("evaluation/independent_nearest",independent);
    {
      LoopClosureBackend backend(cfg,node);
      for(int i=0;i<3;++i) for(double offset:{0.,.5}) {
        FrontendSnapshot frame;frame.stamp=1.+40*i+offset;frame.pose=translated(i==0?.05:0.);
        if(i!=1 || offset==0.) frame.cloud=cloud;
        backend.submit(frame);
      }
      backend.finish();
    }
    const auto nodes=csv(out/"submaps.csv");
    REQUIRE(nodes.size()==3 && nodes[0].back()=="1" && nodes[1].back()=="0" && nodes[2].back()=="1");
    bool btc=false,nearest=false;
    for(const auto& row:csv(out/"source_proposals.csv")) {
      REQUIRE(row[0]=="2" && row[1]=="0");
      btc|=row[2]=="btc";nearest|=row[2]=="nearest";
    }
    REQUIRE(btc && nearest);
  }
  if(prior) setenv("YH_LIVO_ACCURACY_OUTPUT",saved.c_str(),1);
  else unsetenv("YH_LIVO_ACCURACY_OUTPUT");
}
void sparsePositive() {
  const auto out=backend("sparse_positive",{1.,2.,40.,41.},{0.,0.,.4,.4},"observable");
  REQUIRE(loopCount(out)>=2);REQUIRE(wrongLoops(out,std::vector<Pose>(4,Pose::Identity()))==0);
}
void repeatedRooms() {
  const auto out=backend("repeated_rooms",{1.,2.,40.,41.},{0.,0.,30.,30.});
  const int wrong=wrongLoops(out,{translated(0),translated(0),translated(30),translated(30)});
  std::ofstream metrics(out/"metrics.json");metrics<<"{\"wrong_acceptances\":"<<wrong<<",\"accepted_edges\":"<<loopCount(out)<<"}\n";metrics.close();
  REQUIRE(wrong==0);
}
void rollbackBackend() {
  const auto out=backend("rollback",{1.,40.,41.},{0.,1e200,1e200});
  REQUIRE(loopCount(out)==0);
  for(const auto& row:csv(out/"submaps.csv")) REQUIRE(std::stod(row[2])==std::stod(row[5]));
  // Preserve the original overflowing-innovation input above. A finite SPD
  // stress covariance legitimately permits the next extreme innovation;
  // its geometrically weighted loop cost overflows inside the real optimizer.
  Matrix6 stress=Matrix6::Zero();stress.topLeftCorner<3,3>().diagonal().setConstant(1e-4);
  stress.bottomRightCorner<3,3>().diagonal().setConstant(1e307);
  REQUIRE(consistentOdometry(translated(0),translated(1e154),stress,stress,Pose::Identity()));
  const auto numerical=backend("optimizer_numeric",{1.,40.,41.},{0.,1e154,1e154},"btc_observable",stress);
  REQUIRE(loopCount(numerical)==0);
  bool rejected=false;
  for(const auto& row:csv(numerical/"loops.csv"))rejected|=row.back()=="optimization_failed";
  REQUIRE(rejected);
  for(const auto& row:csv(numerical/"submaps.csv"))for(int k=0;k<3;++k) REQUIRE(std::stod(row[2+k])==std::stod(row[5+k]));
}
void RespectFrameAdmission() {
  auto cfg=realtimeConfig("respect_frame_admission");
  cfg.offline=true;
  cfg.proximity_radius_m=3.;
  cfg.exclusion_seconds=.5;
  const std::filesystem::path out(cfg.output_dir);
  ros::NodeHandle node;
  {
    LoopClosureBackend backend(cfg,node);
    for(int i=0;i<6;++i) {
      FrontendSnapshot s;
      s.stamp=1.+i;
      s.header_ns=uint64_t(i+1)*1000000000ULL;
      s.admitted=(i==0 || i==5);
      Cloud::Ptr cloud(new Cloud);
      pcl::PointXYZI p{};
      p.x=i+1; p.intensity=i+1;
      cloud->push_back(p);
      s.cloud=cloud;
      backend.submit(s);
    }
    backend.finish();
  }
  REQUIRE(csv(out/"submaps.csv").size()==3);
  for(int i:{0,2}) {
    Cloud points;
    REQUIRE(pcl::io::loadPCDFile((out/"submaps"/(std::to_string(i)+".pcd")).string(),points)==0);
    REQUIRE(points.size()==1 && points.front().x==(i==0?1.:6.));
  }
  std::ifstream empty(out/"submaps/1.pcd");
  std::string contents((std::istreambuf_iterator<char>(empty)),{});
  REQUIRE(contents.find("POINTS 0")!=std::string::npos);
  bool reason=false;
  for(const auto& row:csv(out/"loops.csv")) {
    if(row.at(0)=="1") {
      REQUIRE(row.at(1)=="-1" && row.back()=="no_admitted_points");
      reason=true;
    }
    REQUIRE(row.at(1)!="1");
  }
  REQUIRE(reason);
  std::ifstream file(out/"backend_summary.json");
  std::string summary;
  std::getline(file,summary);
  REQUIRE(summary.find("\"frames\":6")!=std::string::npos);
  REQUIRE(summary.find("\"withheld_frames\":4")!=std::string::npos);
  REQUIRE(summary.find("\"skipped_frames\":0")!=std::string::npos);
}
void MergeProposalsRetainProvenance() {
  ros::NodeHandle node("~/loop_sources");
  const auto defaults=loadLoopConfig(node,"",true);
  REQUIRE(defaults.btc_enabled && !defaults.multi_source_en);
  node.setParam("loop_closure/enabled",true);
  node.setParam("loop_closure/btc_config",std::string(ROOT_DIR)+"../btc_descriptor/config/config_indoor.yaml");
  const auto rich=scene("btc_observable");
  auto run=[&](const std::string& name,bool btc,double radius,bool multi,
               const Cloud::Ptr& points,int returns=2,double shift=0.) {
    auto dir=fixture::output(name);
    node.setParam("loop_closure/btc_enabled",btc);
    node.setParam("loop_closure/proximity_radius_m",radius);
    node.setParam("loop_closure/multi_source_en",multi);
    auto cfg=loadLoopConfig(node,dir.string(),true);
    cfg.voxel=.1;
    LoopClosureBackend worker(cfg,node);
    for(int i=0;i<=returns;++i) for(double t:{0.,1.}) {
      FrontendSnapshot frame;
      frame.stamp=(i?38.+2*i:1.)+t;
      frame.pose=translated(i?shift:0.);
      frame.cloud=points;
      frame.scan_ids={int64_t(frame.stamp*100)};
      worker.submit(frame);
    }
    worker.finish();
    return dir;
  };
  auto merged=run("merged_sources",true,1.,true,rich);
  REQUIRE(loopCount(merged)==2);
  int accepted=0;
  for(const auto& row:csv(merged/"loops.csv")) if(row.at(9)=="1") {
    ++accepted;
    REQUIRE(row.at(1)=="0" && row.at(10)=="1" && row.at(11)=="1" && row.at(12)=="1");
    REQUIRE(row.at(14)=="1" && std::stoi(row.at(15))>0 && std::stoi(row.at(16))>0 && row.at(17)=="1");
  }
  REQUIRE(accepted==2);
  const auto information=csv(merged/"loop_information.csv");
  REQUIRE(information.size()==2);
  for(const auto& row:information) {
    REQUIRE(std::stoi(row.at(2))==4 && std::stoi(row.at(3))>1);
    REQUIRE(std::abs(std::stod(row.at(4))-1200.)<1e-6);
    REQUIRE(std::stod(row.at(5))>std::stod(row.at(6)) && std::stod(row.at(6))>0.);
  }
  auto nearby=run("only_nearby",false,1.,false,rich);
  REQUIRE(loopCount(nearby)==2);
  for(const auto& row:csv(nearby/"loops.csv")) {
    REQUIRE(row.at(10)=="0" && row.at(12)=="0" && row.at(13)=="0" && std::stoi(row.at(4))==0);
    if(row.at(9)=="1") REQUIRE(row.at(11)=="1" && row.at(14)=="1");
  }
  REQUIRE(loopCount(run("all_sources_off",false,0.,false,rich))==0);
  auto spatial=run("only_3d",false,0.,true,rich);
  REQUIRE(loopCount(spatial)==2);
  for(const auto& row:csv(spatial/"loops.csv")) if(row.at(9)=="1")
    REQUIRE(row.at(10)=="0" && row.at(11)=="0" && row.at(12)=="1");
  auto unconfirmed=run("multi_pending",true,1.,true,rich,1);
  REQUIRE(loopCount(unconfirmed)==0 && csv(unconfirmed/"loops.csv").back().back()=="pending_consistency");
  auto repeated=run("multi_alias",true,1.,true,rich,2,30.);
  REQUIRE(loopCount(repeated)==0);
  bool rejected=false;
  for(const auto& row:csv(repeated/"loops.csv")) rejected|=row.back()=="odometry_innovation";
  REQUIRE(rejected);
  // Three orthogonal planes constrain all six directions, but fit in a single support block.
  Cloud::Ptr small(new Cloud);
  for(int axis=0;axis<3;++axis) for(int i=0;i<14;++i) for(int j=0;j<14;++j) {
    pcl::PointXYZI p{};
    p.getVector3fMap().setConstant(.25f);
    p.getVector3fMap()[(axis+1)%3]+=.11f*i;
    p.getVector3fMap()[(axis+2)%3]+=.11f*j;
    small->push_back(p);
  }
  REQUIRE(loopCount(run("single_block_original",false,1.,false,small))==2);
  auto disjoint=run("single_block_extended",false,1.,true,small);
  REQUIRE(loopCount(disjoint)==0);
  REQUIRE(csv(disjoint/"loops.csv").back().back()=="missing_disjoint_support");
  auto original=run("legacy_sources",true,1.,false,rich);
  auto btc_only=run("legacy_btc",true,0.,false,rich);
  REQUIRE(loopCount(original)==2 && csv(original/"graph_edges.csv")==csv(btc_only/"graph_edges.csv"));
}

void BoundSharedLoopInformation() {
  std::vector<GraphNode> nodes(8);
  std::vector<GraphEdge> edges(4);
  std::vector<LoopSupport> evidence(4);
  for(int i=0;i<4;++i) {
    auto& e=edges[i];
    e.loop=true;e.a=2*i;e.b=e.a+1;
    e.information=Matrix6::Identity()*120.;
    e.information(5,5)=2.;
    evidence[i].cells.push_back({i,0,0});
    evidence[i].scan_ids={100+i};
  }
  // A and B share a scan, B and C share only space. D is independent.
  evidence[1].scan_ids.push_back(100);
  evidence[2].cells=evidence[1].cells;
  auto weighted=limitLoopInformation(edges,nodes,evidence,2.,90.);
  REQUIRE(weighted.size()==4 && weighted[3].isApprox(edges[3].information));
  Matrix6 common=Matrix6::Zero();
  Matrix6 jac=Matrix6::Identity();
  jac.topLeftCorner<3,3>()*=.5;
  for(int i=0;i<3;++i) common+=jac.transpose()*weighted[i]*jac;
  REQUIRE(common.allFinite());
  REQUIRE(common.diagonal().maxCoeff()<=90.+1e-8);
  REQUIRE(std::abs(common(5,5)-6.)<1e-8 && common(4,4)>common(5,5));
  evidence[0].cells.clear();
  bool refused=false;
  try {limitLoopInformation(edges,nodes,evidence,2.,90.);}
  catch(const std::invalid_argument&) {refused=true;}
  REQUIRE(refused);
}
void checkers() {
  const auto initial=graphFixture();REQUIRE(!improves(initial,initial));
  auto worse=initial;worse.nodes.back().optimized=translated(3.);REQUIRE(!improves(initial,worse));
  auto better=initial;better.nodes[1].optimized=translated(1.);better.nodes[2].optimized=translated(2.);REQUIRE(improves(initial,better));
  REQUIRE(poseClose(Pose::Identity(),Pose::Identity()));REQUIRE(!poseClose(translated(1),Pose::Identity()));
  const auto out=fixture::output("checker");std::ofstream f(out/"graph_edges.csv");
  f<<"a,b,loop,tx,ty,tz,qx,qy,qz,qw\n0,1,1,0,0,0,0,0,0,1\n";f.close();
  REQUIRE(wrongLoops(out,{translated(0),translated(0)})==0);
  REQUIRE(wrongLoops(out,{translated(0),translated(30)})==1);
}
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"loop_pipeline_test",ros::init_options::AnonymousName);
  return test_support::run(argc,argv,{
    {"ReplayImuConvention",offline_test::ReplayImuConvention},
    {"RejectInvalidImuOrigin",offline_test::RejectInvalidImuOrigin},
    {"FrozenAssociations",offline_test::FrozenAssociations},
    {"CoupledNullMode",offline_test::CoupledNullMode},
    {"ReleaseSupportedMotion",offline_test::ReleaseSupportedMotion},
    {"CrossWindowSupport",offline_test::CrossWindowSupport},
    {"GeometrySafeBacktracking",offline_test::GeometrySafeBacktracking},
    {"IndependentNormals",offline_test::IndependentNormals},
    {"TrustedNormals",offline_test::TrustedNormals},
    {"UniqueObservationSupport",offline_test::UniqueObservationSupport},
    {"RejectBrokenIntervals",offline_test::RejectBrokenIntervals},
    {"NoLoopJointRecovery",offline_test::NoLoopJointRecovery},
    {"PreserveTurnsAndNullspace",offline_test::PreserveTurnsAndNullspace},
    {"btc_bucket_matches_oracle",btc_bucket_matches_oracle},
    {"auxiliary_imu_refinement",auxiliary_imu_refinement},
    {"btc_local_support_before_budget",btc_local_support_before_budget},
    {"btc_half_open_voxels_and_retry",btc_half_open_voxels_and_retry},
    {"eligible_btc_hypothesis_reaches_backend",eligible_btc_hypothesis_reaches_backend},
    {"consensus_refit_uses_distinct_corners",consensus_refit_uses_distinct_corners},
    {"fallback_after_geometric_rejection",fallback_after_geometric_rejection},
    {"adjacency_is_frame_invariant",adjacency_is_frame_invariant},
    {"nearest_registration_requires_cloud_evidence",nearest_registration_requires_cloud_evidence},
    {"directional_weight_bounds_correlated_edges",directional_weight_bounds_correlated_edges},
    {"GeometryDirectionAndDegeneracy",geometry}, {"RealPgoCommitAndRollback",pgo},
    {"RawStateAndCorrectedOutput",rawAndCorrected}, {"TemporalExclusionAndConsistency",temporal},
    {"ObservableCorrectLoop",positive}, {"RepeatedRoomsFalseLoop",repeatedRooms},
    {"proximity_proposals_require_revisit_evidence",proximity_proposals_require_revisit_evidence},
    {"realtime_submap_queue_preserves_all_frames",realtime_submap_queue_preserves_all_frames},
    {"realtime_submap_queue_propagates_failure",realtime_submap_queue_propagates_failure},
    {"partial_cloud_is_excluded_by_both_sources",partial_cloud_is_excluded_by_both_sources},
    {"SparseObservableLoop",sparsePositive},
    {"BackendOptimizationFailureRollback",rollbackBackend}, {"RespectFrameAdmission",RespectFrameAdmission},
    {"MergeProposalsRetainProvenance",MergeProposalsRetainProvenance},
    {"BoundSharedLoopInformation",BoundSharedLoopInformation},
    {"LoopCheckersDetectWrongResults",checkers}
  });
}
