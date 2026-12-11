#include "localization_fixture.h"
#include "ncd_search_trace.h"
#include "../src/residual_feature_cache.h"

using namespace sa_localization;
namespace {
void duplicateSeedsRetainPlaceScore() {
  const auto cfg=fixture::config();
  MatchResult strong,partial,competitor;
  strong.success=partial.success=competitor.success=true;
  strong.overlap=.93;strong.rmse=.09;
  partial.overlap=.70;partial.rmse=.03;
  partial.T_map_lidar.translation().x()=.02;
  competitor.overlap=.92;competitor.rmse=.095;
  competitor.T_map_lidar.translation().x()=20.;
  std::array<MatchResult,3> seeds{strong,partial,competitor};
  std::array<size_t,3> order{0,1,2};
  do {
    std::vector<MatchResult> places;
    for(size_t i:order) retainGlobalCandidate(places,seeds[i],cfg);
    REQUIRE(places.size()==2);
    const auto fit=selectGlobalCandidate(places,cfg);
    REQUIRE(!fit.success && fit.reason=="ambiguous global candidates");
  } while(std::next_permutation(order.begin(),order.end()));
}
void incomplete_search_with_and_without_trace() {
  auto config=fixture::config();
  auto map=fixture::map("btc_observable");
  const auto query=fixture::cloud("rich_query");
  KissRelocalizer matcher(config);
  const Eigen::Vector3d g(0,0,-1);
  for(int cause=0;cause<3;++cause) {
    SearchPlan plan;
    plan.seconds=[&]{return cause==0?config.match_timeout+1.:0.;};
    plan.capacity_truncated=cause==1;
    std::atomic<bool> cancel{cause==2};
    SearchTrace trace;
    auto observed=matcher.matchPlanned(query,*map,g,cancel,nullptr,plan,&trace);
    auto plain=matcher.matchPlanned(query,*map,g,cancel,nullptr,plan,nullptr);
    REQUIRE(!observed.success && !plain.success && !trace.complete);
    REQUIRE(observed.reason==plain.reason);
    if(cause==1) { REQUIRE(!trace.candidates.empty());REQUIRE(plain.reason.find("incomplete")!=std::string::npos); }
  }
  REQUIRE(residualCoverage(120,2,100,30)==ResidualCoverage::Unresolved);
  REQUIRE(residualCoverage(99,2,100,30)==ResidualCoverage::Exhausted);
  REQUIRE(residualCoverage(120,30,100,30)==ResidualCoverage::Search);
}
void residual_cache_preserves_all_logical_jobs() {
  detail::ResidualFeatureCache cache;
  auto cfg0=fixture::config();
  Cloud::Ptr points(new Cloud(fixture::cloud("rich_query")));
  Cloud::Ptr collision(new Cloud(*points));
  std::swap(collision->front(),collision->back());
  uint64_t id=0;bool hit=false;bool expire=false;
  auto get=[&](Cloud::ConstPtr input,size_t level,double scale) {
    return cache.get(input,17,level,scale,cfg0,[&] {return expire;},id,hit);
  };
  REQUIRE(get(points,0,.3) && !hit);
  REQUIRE(get(points,0,.3) && hit);
  REQUIRE(get(collision,0,.3) && !hit);
  REQUIRE(get(points,1,.3) && !hit);
  REQUIRE(get(points,0,.5) && !hit);
  ++cfg0.min_query_points;REQUIRE(get(points,0,.3) && !hit);
  ++cfg0.threads;REQUIRE(get(points,0,.3) && !hit);
  expire=true;REQUIRE(!get(points,2,.6));
  expire=false;REQUIRE(get(points,2,.6) && !hit);
  REQUIRE(cache.entries.size()==7 && cache.retained_points<=3000000);
  auto cfg=fixture::config();auto map=fixture::map("rich_repeated_rooms");
  const auto query=fixture::cloud("rich_query");
  KissRelocalizer matcher(cfg);
  std::atomic<bool> cancel{false};
  SearchTrace baseline,cold,warm;
  for(auto trace:{&baseline,&cold,&warm}) {
    trace->round_robin=true;trace->seconds=[](){return 0.;};
    trace->residual_cache=trace!=&baseline;
    matcher.matchTraced(query,*map,Eigen::Vector3d(0,0,-1),cancel,nullptr,trace);
    REQUIRE(trace->complete && trace->work.size()>1);
    REQUIRE(trace->work.size()==baseline.work.size());
    REQUIRE(trace->candidates.size()==baseline.candidates.size());
    for(size_t i=0;i<trace->candidates.size();++i) {
      const auto delta=baseline.candidates[i].T_map_lidar.inverse()*trace->candidates[i].T_map_lidar;
      const double angle=Eigen::AngleAxisd(delta.linear()).angle()*180/M_PI;
      if(delta.translation().norm()>.001 || angle>.01)
        std::cerr<<"cache comparison candidate "<<i<<" distance "<<delta.translation().norm()<<" angle "<<angle<<'\n';
      REQUIRE(delta.translation().norm()<=.001 && angle<=.01);
    }
  }
  REQUIRE(cold.target_builds>0 && warm.target_hits>0 && warm.target_builds==0);
  cancel=true;
  matcher.matchTraced(query,*map,Eigen::Vector3d(0,0,-1),cancel,nullptr,&warm);
  REQUIRE(!warm.complete && warm.candidates.empty());
}
void bounded_pruning_requires_full_pose_domain() {
  REQUIRE(provenInsufficientTarget(0,10));
  REQUIRE(!provenInsufficientTarget(10,10));
  REQUIRE(!provenInsufficientTarget(42,10));
  auto cfg=fixture::config();
  auto tiny_config=cfg;tiny_config.fine_resolution=.02;
  Cloud tiny;
  for(int i=0;i<cfg.min_query_points+10;++i) {
    pcl::PointXYZ p;p.x=.04*(i%10);p.y=.04*(i/10);p.z=.002;tiny.push_back(p);
  }
  PriorMapManager small(tiny_config,fixture::map()->metadata(),tiny);
  SearchTrace base,proof;
  const auto query=fixture::cloud("rich_query");
  for(auto run:{&base,&proof}) {
    run->prune_impossible=run==&proof;run->seconds=[] {return 0.;};
    KissRelocalizer(tiny_config).matchTraced(query,small,Eigen::Vector3d(0,0,-1),std::atomic<bool>{false},nullptr,run);
    REQUIRE(run->complete && run->candidates.empty() && !run->work.empty());
  }
  REQUIRE(proof.work.front().feature_work.front().find("proof:")==0);
  auto map=fixture::map("rich_repeated_rooms");
  SearchTrace trace;trace.round_robin=true;trace.prune_impossible=true;
  trace.seconds=[](){return 0.;};
  std::atomic<bool> cancel{false};
  KissRelocalizer(cfg).matchTraced(fixture::cloud("rich_query"),*map,Eigen::Vector3d(0,0,-1),cancel,nullptr,&trace);
  REQUIRE(trace.complete && trace.candidates.size()>=2);
  // A seed on the other side of a local spatial boundary can converge through
  // full-map GICP. Only a bound on the complete reachable domain may prune it.
  const auto location=trace.candidates.front().T_map_lidar;
  const double boundary=location.translation().x()+.05;
  auto seed=location;seed.translation().x()+=.10;
  KissRelocalizer full_matcher(cfg);
  const auto crossed=full_matcher.refine(query,map->cloud(),seed);
  REQUIRE(crossed.success && seed.translation().x()>boundary && crossed.T_map_lidar.translation().x()<boundary);
  SearchTrace control;control.seconds=[] {return 0.;};control.round_robin=true;
  full_matcher.matchTraced(query,*map,Eigen::Vector3d(0,0,-1),cancel,nullptr,&control);
  REQUIRE(control.complete && control.candidates.size()==trace.candidates.size());
  for(const auto& h:control.candidates) {
    bool found=false;
    for(const auto& candidate:trace.candidates) {
      auto delta=h.T_map_lidar.inverse()*candidate.T_map_lidar;
      found|=delta.translation().norm()<=.001 && Eigen::AngleAxisd(delta.linear()).angle()<=.01*kPi/180.;
    }
    REQUIRE(found);
  }
  trace.seconds=[&](){return cfg.match_timeout+1.;};
  KissRelocalizer(cfg).matchTraced(fixture::cloud("rich_query"),*map,Eigen::Vector3d(0,0,-1),cancel,nullptr,&trace);
  REQUIRE(!trace.complete);
}
void residualLimits() {
  const auto cfg=fixture::config();
  const auto target=fixture::map("rich_repeated_rooms");
  const auto query=fixture::cloud("rich_query");
  const Eigen::Vector3d gravity(0,0,-1);
  const std::atomic<bool> cancel{false};
  KissRelocalizer matcher(cfg);
  for(bool depth:{false,true}) {
    SearchPlan plan;plan.seconds=[](){return 0.;};
    if(depth) plan.max_residual_depth=0;
    else plan.min_masked_points=std::numeric_limits<size_t>::max();
    SearchTrace trace;
    auto traced=matcher.matchPlanned(query,*target,gravity,cancel,nullptr,plan,&trace);
    auto plain=matcher.matchPlanned(query,*target,gravity,cancel,nullptr,plan,nullptr);
    REQUIRE(!traced.success && !plain.success && !trace.complete && !trace.candidates.empty());
    REQUIRE(plain.reason==traced.reason);
    REQUIRE(trace.work.front().residual==(depth?"depth limit":"footprint not established"));
  }
}
void stageDeadline() {
  const auto cfg=fixture::config();
  auto target=fixture::map("btc_observable");
  SearchTrace trace;
  trace.seconds=[&] {
    for(const auto& stage:trace.stages)
      if(stage.name=="correspondences") return cfg.match_timeout;
    return 0.;
  };
  auto result=KissRelocalizer(cfg).matchTraced(fixture::cloud("rich_query"),*target,Eigen::Vector3d(0,0,-1),
      std::atomic<bool>{false},nullptr,&trace);
  REQUIRE(!trace.complete && !result.success);
  REQUIRE(trace.work.front().levels.front()=="timeout");
  for(const auto& entry:trace.stages) REQUIRE(entry.name!="coarse_solve" && entry.name!="gicp");
}
void cutoffInSecondTile() {
  auto cfg=fixture::config();
  cfg.query_radius=4.;
  cfg.tile_size=20.;
  cfg.tile_stride=10.;
  cfg.map_path=(fixture::directory()/"rich_repeated_rooms.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  auto map=PriorMapManager::load(cfg);
  SearchTrace trace;
  trace.round_robin=true;
  Eigen::Vector3d first,second;
  auto center=[](const Cloud& cloud) {
    Eigen::Vector3d p=Eigen::Vector3d::Zero();
    for(const auto& point:cloud) p+=point.getVector3fMap().cast<double>();
    return Eigen::Vector3d(p/cloud.size());
  };
  REQUIRE(map->tiles().size()>=3);
  first=center(*map->tiles().back());second=center(*map->tiles().front());
  trace.ranked_places={first,second};
  trace.seconds=[&]() {
    for(const auto& s:trace.stages) if(s.job==1) return cfg.match_timeout+1.;
    return 0.;
  };
  auto found=KissRelocalizer(cfg).matchTraced(fixture::cloud("rich_query"),*map,
      Eigen::Vector3d(0,0,-1),std::atomic<bool>{false},nullptr,&trace);
  REQUIRE(trace.work.size()>=3);
  REQUIRE((first-second).norm()>8.);
  REQUIRE((center(*map->tiles()[trace.work[0].tile])-first).norm()<1e-8);
  REQUIRE((center(*map->tiles()[trace.work[1].tile])-second).norm()<1e-8);
  REQUIRE(trace.work[0].levels.front()=="completed");
  REQUIRE(trace.work[1].levels.front()=="timeout");
  REQUIRE(trace.work[2].levels.front()=="unvisited");
  REQUIRE(!found.success && !trace.complete);
}
void hiddenInResidual() {
  auto cfg=fixture::config();
  const auto target=fixture::map("rich_repeated_rooms");
  const auto query=fixture::cloud("rich_query");
  SearchTrace trace;
  trace.round_robin=true;
  trace.seconds=[&](){return trace.work.size()>1?cfg.match_timeout+1.:0.;};
  auto found=KissRelocalizer(cfg).matchTraced(query,*target,Eigen::Vector3d(0,0,-1),
      std::atomic<bool>{false},nullptr,&trace);
  REQUIRE(!found.success && !trace.complete);
  REQUIRE(trace.work.size()>1 && trace.work.back().depth>0);
  REQUIRE(trace.work.back().levels.back()=="unvisited");
  REQUIRE(!trace.candidates.empty());
  SearchTrace full;
  full.round_robin=true;
  full.seconds=[](){return 0.;};
  KissRelocalizer(cfg).matchTraced(query,*target,Eigen::Vector3d(0,0,-1),
      std::atomic<bool>{false},nullptr,&full);
  REQUIRE(full.complete && full.candidates.size()>=2);
}

void sparseWideMapKeepsAllPlaces() {
  auto cfg=fixture::config();
  cfg.tile_size=20.; cfg.tile_stride=10.; cfg.query_radius=4.;
  cfg.map_path=(fixture::directory()/"rich_repeated_rooms.pcd").string();
  cfg.metadata_path=cfg.map_path+".yaml";
  auto tiled=PriorMapManager::load(cfg);
  REQUIRE(tiled->tiles().size()>1);
  const auto coarse=filteredCloud(tiled->cloud(),cfg.kiss_resolution);
  cfg.whole_map_max_voxels=static_cast<int>(coarse.size());
  auto whole=PriorMapManager::load(cfg);
  REQUIRE(whole->tiles().size()==2);
  std::atomic<bool> cancel{false};
  // A gap wider than the query diameter separates the two room searches.
  auto result=KissRelocalizer(cfg).match(fixture::cloud("rich_query"),*whole,
                                         Eigen::Vector3d(0,0,-1),cancel);
  REQUIRE(!result.success && result.reason=="ambiguous global candidates");
  --cfg.whole_map_max_voxels;
  REQUIRE(PriorMapManager::load(cfg)->tiles().size()==tiled->tiles().size());
}

void translatedMapAndCompetingPlaces() {
  auto cfg=fixture::config();
  cfg.whole_map_max_voxels=250000;
  const auto meta=fixture::map("btc_observable")->metadata();
  const auto scene=fixture::cloud("btc_observable");
  const auto query=fixture::cloud("rich_query");
  Cloud shifted=scene;
  const Eigen::Vector3f offset(347.13f,-89.27f,6.51f);
  for(auto& point:shifted) point.getVector3fMap()+=offset;
  const Eigen::Vector3d gravity(0.,0.,-1.);
  std::atomic<bool> cancel{false};
  KissRelocalizer matcher(cfg);
  PriorMapManager unique(cfg,meta,shifted);
  auto fit=matcher.match(query,unique,gravity,cancel);
  REQUIRE(fit.success);
  REQUIRE((fit.T_map_lidar.translation()-offset.cast<double>()-fixture::truth().translation()).norm()<.15);
  Cloud repeated=scene;
  repeated+=shifted;
  PriorMapManager ambiguous(cfg,meta,repeated);
  SearchTrace trace;
  fit=matcher.matchTraced(query,ambiguous,gravity,cancel,nullptr,&trace);
  REQUIRE(!fit.success && fit.reason=="ambiguous global candidates");
  REQUIRE(trace.complete && trace.candidates.size()>=2);
}
}
int main(int argc,char** argv) {
  return test_support::run(argc,argv,{{"DuplicateSeedsRetainPlaceScore",duplicateSeedsRetainPlaceScore},{"residual_cache_preserves_all_logical_jobs",residual_cache_preserves_all_logical_jobs},{"bounded_pruning_requires_full_pose_domain",bounded_pruning_requires_full_pose_domain},{"incomplete_search_with_and_without_trace",incomplete_search_with_and_without_trace},{"StageDeadline",stageDeadline},{"ResidualLimits",residualLimits},{"SecondTileTimeout",cutoffInSecondTile},{"HiddenInResidual",hiddenInResidual},{"SparseWideMapKeepsAllPlaces",sparseWideMapKeepsAllPlaces},{"TranslatedMapAndCompetingPlaces",translatedMapAndCompetingPlaces}});
}
