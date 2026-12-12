using Row=DirectionalComparison::Row;
using Counts=DirectionalComparison::Counts;

// A pair can only vote using the same scan and the same local motion.
// An unknown map cell cannot remove an alternative. In particular, a
// small denominator must not give a weak observation a decisive ratio.
bool excludes(const Counts& live,const Counts& other) {
  return live.support>=6 && live.support>live.conflict &&
      other.conflict>=6 && other.ratio()<=.40 && live.ratio()-other.ratio()>=.25;
}

struct Views {
  const Row* first=nullptr;
  int count=0;
  bool separated=false,stationary=false;
  void add(const Config& cfg,const Row& row,bool deep) {
    ++count;
    if(!first) {first=&row;return;}
    const auto delta=first->pose.inverse()*row.pose;
    const double distance=delta.translation().norm(),angle=Eigen::AngleAxisd(delta.linear()).angle();
    const double rotation=cfg.stationary_rotation_deg*kPi/180.;
    separated|=distance>=cfg.motion_parallax || angle>=rotation;
    stationary|=first->still && row.still && deep &&
        distance<=cfg.stationary_translation && angle<=rotation;
  }
  bool confirmed() const {return separated || stationary;}
};

int evaluateViews(const Config& cfg,const Packet& packet,const LocalMotion& motion,
                  std::vector<DirectionalEvidence>& records,const std::vector<uint8_t>& structure,
                  std::deque<Row>& history) {
  if(records.empty())return -1;
  // Candidate extension starts a new comparison. A second use of the
  // same scan, an empty control or a time rollback cannot certify a place.
  if(!history.empty() && history.back().observations.size()!=records.size())history.clear();
  if(!history.empty() && (packet.scan_id<=history.back().scan || packet.stamp<=history.back().stamp))return -1;
  constexpr size_t max_rows=256;
  while(!history.empty() && (history.size()>=max_rows ||
        packet.stamp-history.front().stamp>cfg.match_timeout))history.pop_front();
  Row current{packet.scan_id,packet.stamp,motion.pose,!cfg.motion_query && motion.velocity.norm()<=.05,{}};
  current.observations.reserve(records.size());
  for(size_t i=0;i<records.size();++i) {
    auto& r=records[i];
    r.scans=r.views=r.strong_scans=r.excluded_places=0;
    r.reverse_excluded=false;r.first_scan=0;
    current.observations.push_back({{r.predicted.support(),r.predicted.conflict()},
        {r.opposite.support(),r.opposite.conflict()},structure[i] && r.predicted.sectors>=3,
        r.predicted.depth_span>=4.});
  }
  history.push_back(std::move(current));
  int selected=-1;
  for(size_t i=0;i<records.size();++i) {
    auto& r=records[i];
    if(r.visual==Vote::Conflict)continue;
    Views strong;
    int balance=0;
    for(const auto& row:history) {
      const auto& a=row.observations[i];
      balance+=a.predicted.support-a.predicted.conflict;
      if(a.structured && a.predicted.support>=6 && a.predicted.ratio()>=.75)
        strong.add(cfg,row,a.deep);
    }
    r.strong_scans=strong.count;
    if(!strong.count)continue;
    // Compare every rival separately, including the virtual reverse at
    // the launch pose. Require repeated, unbalanced counterevidence. A
    // symmetric pair cannot win through ordering or an early lucky scan.
    for(size_t j=0;j<records.size();++j) {
      if(i!=j && records[j].visual==Vote::Support)continue;
      Views against;
      int contrary=0;
      for(const auto& row:history) {
        const auto& a=row.observations[i];
        const auto& b=i==j?a.opposite:row.observations[j].predicted;
        if(excludes(a.predicted,b))against.add(cfg,row,a.deep);
        if(excludes(b,a.predicted))++contrary;
      }
      if(!against.confirmed() || against.count<=contrary)continue;
      if(i==j)r.reverse_excluded=true;
      else ++r.excluded_places;
    }
    // Preserve the first completely decisive scan for corridor re-query
    // suppression. A partial comparison alone must not inhibit a re-query.
    const auto& live=history.back().observations[i];
    bool decisive=live.structured && live.predicted.ratio()>=.75 && excludes(live.predicted,live.opposite);
    for(size_t j=0;j<records.size() && decisive;++j)if(i!=j)
      decisive=records[j].visual!=Vote::Support && excludes(live.predicted,history.back().observations[j].predicted);
    if(decisive) {
      r.first_scan=packet.scan_id;r.first_view=motion.pose;r.scans=r.views=1;
    }
    if(!strong.confirmed() || !r.reverse_excluded || r.excluded_places+1!=int(records.size()) ||
       balance<=0 || live.predicted.support<6 || live.predicted.support<=live.predicted.conflict)continue;
    r.scans=strong.count;r.views=strong.separated?2:1;
    r.first_scan=strong.first->scan;r.first_view=strong.first->pose;
    if(selected!=-1)return -1;
    selected=int(i);
  }
  return selected;
}
