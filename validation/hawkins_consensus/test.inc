inline void SplitViewExclusions() {
  using namespace directional_test;
  auto cfg=fixture::config();
  cfg.multi_hypothesis_en=cfg.direction_check_en=true;
  cfg.query_record_dir="counterfactual";
  const Pose truth=fixture::truth();
  Pose rival=truth;
  rival.translation().y()+=120.;
  auto point=[](int group,int i)->Vec {
    return Eigen::AngleAxisd(.08*group,Vec::UnitZ())*endpoint(i);
  };
  auto data=std::make_shared<MapEvidence>();
  for(int group:{0,1})for(int i=0;i<12;++i) {
    const auto xyz=point(group,i);
    const int id=group*12+i;
    data->addRay(truth.translation(),truth*xyz,1,id);
    // Only A sees the reverse obstruction. Only B sees the remote one.
    const Pose blocked=group?rival:opposite(truth);
    const Vec hit=blocked*(xyz*.73);
    data->addRay(blocked.translation(),hit,2,id);
    data->addRay(blocked.translation()+Vec(.13,0.,0.),hit,3,id);
  }
  auto map=EvidenceFixture::map(data);
  const std::atomic<bool> cancel{false};
  enum Mode { Split, NoB, UnknownPlace, Duplicate, NoCurrent, NoParallax, NewPlace, Veto };
  for(auto mode:{Split,NoB,UnknownPlace,Duplicate,NoCurrent,NoParallax,NewPlace,Veto}) {
    DirectionalComparison comparison;
    std::vector<MatchResult> places(2);
    places[0].T_map_lidar=rival;
    places[1].T_map_lidar=truth;
    if(mode==UnknownPlace)places[0].T_map_lidar.translation().x()+=120.;
    cfg.motion_query=mode==NoParallax;
    for(int i=0;i<4;++i) {
      Packet p;
      p.scan_id=(mode==Duplicate && i==3)?3:i+1;
      p.stamp=1.+.1*i;
      if(mode==NewPlace && i==3)places.emplace_back();
      if(mode==Veto && i==3)comparison.visual_conflict=true;
      if(!(mode==NoCurrent && i==3))for(int j=0;j<12;++j)
        p.independent.push_back({p.scan_id,uint64_t(j),p.stamp,Vec::Zero(),point(mode==NoB?0:i%2,j)});
      comparison.compare(cfg,*map,p,LocalMotion{},places,{},.5,1,cancel);
      REQUIRE(comparison.winner_without_far==-1);
      if(mode==Split && i==3) {
        REQUIRE(comparison.evidence[1].predicted.support()>=6);
        REQUIRE(comparison.evidence[0].predicted.conflict()>=6);
        REQUIRE(comparison.evidence[1].opposite.conflict()<6);
        REQUIRE(comparison.winner==1);
      } else REQUIRE(comparison.winner==-1);
    }
  }
}
