// SPDX-License-Identifier: GPL-2.0-only
#include "adaptive_lidar_batches.h"
#include "test_support.h"
#include <limits>

namespace {
using yh_livo::buildLidarBatches;
using yh_livo::LidarBatchConfig;
using yh_livo::LidarBatchSample;
using Samples = std::vector<LidarBatchSample>;
using Vec = Eigen::Vector3d;

// A planar 3 x 2 grid provides three independent pose constraints.
void grid(Samples& points, double time) {
  for (int i=0; i<6; ++i)
    points.push_back({time,Vec(i%3,i/3,0),Vec::UnitZ()});
}

void MotionAndSourceOrder() {
  Samples points;
  grid(points,10.);
  grid(points,0.);
  grid(points,5.);
  auto still=buildLidarBatches(points,0.,0.);
  REQUIRE(still.valid && still.target_ms==15. && still.batches.size()==1);
  REQUIRE(still.batches.front().strong && still.batches.front().supports==6);
  REQUIRE(still.batches.front().rank==3 && still.batches.front().span_ms==10.);
  // Both 4 m/s and 2 rad/s reach their respective motion budgets at 5 ms.
  auto moving=buildLidarBatches(points,4.,0.);
  auto turning=buildLidarBatches(points,0.,2.);
  REQUIRE(moving.valid && turning.valid && moving.target_ms==5. && turning.target_ms==5.);
  REQUIRE(moving.batches.size()==3 && moving.batch_index.size()==points.size());
  REQUIRE(turning.batch_index==moving.batch_index);
  for (std::size_t i=0; i<points.size(); ++i) {
    REQUIRE(moving.batch_index[i]==std::size_t(points[i].time_ms/5.));
    const auto& batch=moving.batches[moving.batch_index[i]];
    REQUIRE(batch.count==6 && batch.strong && batch.span_ms==0.);
  }
  REQUIRE(buildLidarBatches(points,4.,1e3).target_ms==1.);
}

void WeakGeometryWaitsForSupport() {
  Samples points;
  for (int i=0; i<12; ++i)
    points.push_back({0.,Vec(i%6,0,0),Vec(0,0,i<6 ? 1. : -1.)});
  auto line=buildLidarBatches(points,0.,2.);
  REQUIRE(line.valid && line.batches.size()==1);
  REQUIRE(!line.batches[0].strong && line.batches[0].supports==6 && line.batches[0].rank==2);
  points.push_back({6.,Vec(0,1,0),Vec::UnitZ()});
  grid(points,7.);
  auto varied=buildLidarBatches(points,0.,2.);
  REQUIRE(varied.valid && varied.batches.size()==2);
  REQUIRE(varied.batches[0].span_ms==6. && varied.batches[0].supports==7);
  REQUIRE(varied.batches[0].strong && varied.batches[1].strong);
  LidarBatchConfig cfg;
  cfg.min_supports=10; // Six line patches plus the three in the next row.
  auto insufficient=buildLidarBatches(points,0.,2.,cfg);
  REQUIRE(insufficient.valid && insufficient.batches.size()==1);
  REQUIRE(!insufficient.batches[0].strong && insufficient.batches[0].supports==9);
}

void BoundedTailAndUnmatchedPoints() {
  Samples points;
  grid(points,0.);
  grid(points,5.);
  points.push_back({10.,Vec::Zero(),Vec::Zero()});
  auto merged=buildLidarBatches(points,4.,0.);
  REQUIRE(merged.valid && merged.batches.size()==2 && merged.batch_index.back()==1);
  REQUIRE(merged.batches[1].count==7 && merged.batches[1].supports==6);
  REQUIRE(merged.batches[1].strong && merged.batches[1].span_ms==5.);

  points.back().time_ms=21.;
  auto distant=buildLidarBatches(points,4.,0.);
  REQUIRE(distant.valid && distant.batches.size()==3);
  REQUIRE(!distant.batches[2].strong && distant.batches[2].supports==0);
  Samples missing;
  for (int i=0; i<=31; ++i) missing.push_back({double(i),Vec::Zero(),Vec::Zero()});
  auto sparse=buildLidarBatches(missing,0.,2.);
  REQUIRE(sparse.valid && sparse.batches.size()==3);
  for (int i=0; i<=31; ++i) REQUIRE(sparse.batch_index[i]==std::size_t(i/15));
  for (const auto& batch:sparse.batches)
    REQUIRE(!batch.strong && batch.rank==0 && batch.span_ms<15.);
}

void IdenticalTimesStayTogether() {
  Samples points;
  // The rank reaches three halfway through the 6 ms group. The rest of
  // that timestamp must contribute to this batch too, in original order.
  for (int i=0;i<6;++i) points.push_back({0.,Vec(i,0,0),Vec::UnitZ()});
  grid(points,6.);
  grid(points,8.);
  points.push_back({14.,Vec(.2,.1,0),-Vec::UnitZ()});
  auto result=buildLidarBatches(points,4.,0.);
  REQUIRE(result.valid && result.batches.size()==2);
  REQUIRE(result.batches[0].count==12 && result.batches[0].supports==9);
  REQUIRE(result.batches[1].count==7 && result.batches[1].supports==6);
  for (std::size_t i=0;i<points.size();++i) REQUIRE(result.batch_index[i]==(i<12 ? 0u : 1u));

  // A simultaneous shift in position and event origin preserves the result.
  for (auto& p:points) {
    p.position+=Vec(10000,-2000,3);
    p.time_ms+=300.;
  }
  LidarBatchConfig cfg;
  cfg.min_ms=5.;
  auto shifted=buildLidarBatches(points,100.,0.,cfg);
  REQUIRE(shifted.valid && shifted.target_ms==5.);
  REQUIRE(shifted.batch_index==result.batch_index);
}

void RejectInvalidInput() {
  const double nan=std::numeric_limits<double>::quiet_NaN();
  const double inf=std::numeric_limits<double>::infinity();
  auto empty=buildLidarBatches({},0.,0.);
  REQUIRE(empty.valid && empty.batches.empty() && empty.batch_index.empty());
  Samples points;
  grid(points,0.);
  grid(points,20.);
  REQUIRE(!buildLidarBatches(points,-1.,0.).valid);
  REQUIRE(!buildLidarBatches(points,0.,inf).valid);
  LidarBatchConfig cfg;
  cfg.min_ms=cfg.max_ms+1.;
  REQUIRE(!isValidLidarBatchConfig(cfg) && !buildLidarBatches(points,0.,0.,cfg).valid);
  cfg.min_ms=1.;
  cfg.max_rotation_rad=nan;
  REQUIRE(!isValidLidarBatchConfig(cfg));
  cfg.max_rotation_rad=.01;
  cfg.min_supports=0;
  REQUIRE(!isValidLidarBatchConfig(cfg));
  points.back().time_ms=-.01;
  REQUIRE(!buildLidarBatches(points,0.,0.).valid);
  points.back().time_ms=nan;
  auto invalid=buildLidarBatches(points,0.,0.);
  REQUIRE(!invalid.valid && invalid.batches.empty() && invalid.batch_index.empty());
  points.back().time_ms=20.;
  points.back().normal[1]=inf;
  REQUIRE(!buildLidarBatches(points,0.,0.).valid);
  points.back().normal=Vec::UnitZ();
  points.back().position[2]=1e15;
  REQUIRE(!buildLidarBatches(points,0.,0.).valid);
}
} // namespace

int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"MotionAndSourceOrder",MotionAndSourceOrder},
    {"WeakGeometryWaitsForSupport",WeakGeometryWaitsForSupport},
    {"BoundedTailAndUnmatchedPoints",BoundedTailAndUnmatchedPoints},
    {"IdenticalTimesStayTogether",IdenticalTimesStayTogether},
    {"RejectInvalidInput",RejectInvalidInput}
  });
}
