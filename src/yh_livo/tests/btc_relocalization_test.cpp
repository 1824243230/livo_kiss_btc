// SPDX-License-Identifier: GPL-2.0-only
#include "btc_place_index.h"
#include "localization_fixture.h"
#include "ncd_search_trace.h"
#include <algorithm>
#include <pcl/common/transforms.h>

using namespace sa_localization;
namespace {
const Eigen::Vector3d down(0., 0., -1.);
const std::atomic<bool> cancel{false};

Config prior(const std::string& name, const Cloud& world) {
  Config cfg = fixture::config();
  cfg.map_path = (fixture::output(name) / "map.pcd").string();
  cfg.metadata_path = cfg.map_path + ".yaml";
  cfg.btc_index_path = cfg.map_path + ".btc";
  REQUIRE(pcl::io::savePCDFileBinary(cfg.map_path, world) == 0);
  MapMetadata{"map", "synthetic", cfg.calibration_id, down * 9.81}.save(cfg.metadata_path);
  return cfg;
}

void rotatedAnchor() {
  const auto room = fixture::cloud("btc_observable");
  const auto source = fixture::cloud("rich_query");
  Eigen::Isometry3d anchor = Eigen::Isometry3d::Identity();
  anchor.linear() = Eigen::AngleAxisd(1.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  anchor.translation() = Eigen::Vector3d(57., -23., 4.);
  Cloud world;
  pcl::transformPointCloud(room, world, anchor.matrix().cast<float>());
  const auto cfg = prior("btc_rotated", world);
  {
    BtcPlaceWriter writer(cfg.btc_index_path, BTC_CONFIG_PATH);
    writer.add(37, anchor, room);
    REQUIRE(writer.finish(cfg.map_path));
  }
  const auto map = PriorMapManager::load(cfg);
  REQUIRE(map->btcPlaceCount() == 1);
  REQUIRE(map->tiles().empty());
  SearchTrace trace;
  const KissRelocalizer matcher(cfg);
  const auto fit = matcher.matchTraced(source, *map, down, cancel, nullptr, &trace);
  if (!fit.success) std::cerr << fit.reason << '\n';
  REQUIRE(trace.complete && fit.success);
  REQUIRE(trace.work.size() == 1 && trace.work[0].tile == 37 && trace.work[0].btc_score > 0.);
  auto stage = trace.stages.begin();
  for (const std::string name : {"btc_retrieval", "coarse_solve", "gicp"}) {
    stage = std::find_if(stage, trace.stages.end(), [&](const auto& s) { return s.name == name; });
    REQUIRE(stage != trace.stages.end());
    ++stage;
  }
  const Eigen::Isometry3d expected = anchor * fixture::truth();
  REQUIRE((fit.T_map_lidar.translation() - expected.translation()).norm() < .2);
  REQUIRE(rotationDistance(fit.T_map_lidar.linear(), expected.linear()) < 3. * kPi / 180.);
  REQUIRE(!matcher.match(source, *map, -down, cancel).success);
  REQUIRE(!matcher.matchTraced(Cloud{}, *map, down, cancel, nullptr, &trace).success);
  REQUIRE(trace.work.empty() && trace.proposals.empty());
}

void repeatedPlaces() {
  auto cfg = prior("btc_repeated", fixture::cloud("rich_repeated_rooms"));
  const auto room = fixture::cloud("btc_observable");
  Eigen::Isometry3d anchor = Eigen::Isometry3d::Identity();
  BtcPlaceWriter writer(cfg.btc_index_path, BTC_CONFIG_PATH);
  writer.add(8, anchor, room);
  anchor.translation().x() = 30.;
  writer.add(23, anchor, room);
  REQUIRE(writer.finish(cfg.map_path));
  const auto index = BtcPlaceIndex::load(cfg.btc_index_path, cfg.map_path);
  REQUIRE(index->size() == 2);
  const auto places = index->query(room, 2);
  REQUIRE(places.size() == 2 && places[0].id != places[1].id);
  REQUIRE(index->query(room, 1).size() == 1);
  const auto map = PriorMapManager::load(cfg);
  SearchTrace trace;
  cfg.btc_top_k = 1;
  KissRelocalizer(cfg).matchTraced(room, *map, down, cancel, nullptr, &trace);
  REQUIRE(trace.work.size() == 1 && trace.work.front().tile == places.front().id);
  cfg.btc_top_k = 2;
  const auto result = KissRelocalizer(cfg).matchTraced(room, *map, down, cancel, nullptr, &trace);
  REQUIRE(trace.complete && trace.work.size() == 2 && trace.candidates.size() >= 2);
  REQUIRE(!result.success && result.reason == "ambiguous global candidates");
}

void replayRetry() {
  const auto room = fixture::cloud("btc_observable");
  auto cfg = prior("btc_retry", room);
  cfg.motion_query = true;
  cfg.retry_by_stamp = true;
  cfg.retry_delay = 30.;
  BtcPlaceWriter writer(cfg.btc_index_path, BTC_CONFIG_PATH);
  writer.add(7, Eigen::Isometry3d::Identity(), room);
  REQUIRE(writer.finish(cfg.map_path));
  const auto map = PriorMapManager::load(cfg);
  RelocalizationManager manager(cfg, map, Eigen::Matrix3d::Identity(),
    [](const auto&, const auto&, const auto&) {
      MatchResult result;
      result.reason = "no candidate";
      return result;
    });
  const auto scan = fixture::cloud("query");
  fixture::launch(manager, scan);
  fixture::await([&]{ manager.poll(); return !manager.workerBusy(); });
  REQUIRE(manager.state() == State::COLLECTING && manager.attempts() == 1);
  const double retry = manager.processedStamp() + cfg.retry_delay;
  // A fast reader must wait for the configured interval in the recording.
  for (int i = -8; i < 0; ++i) {
    REQUIRE(!manager.ingest(fixture::packet(retry + .25*i, scan)));
    REQUIRE(manager.attempts() == 1);
  }
  for (int i = 0; i < 10 && manager.attempts() == 1; ++i)
    REQUIRE(!manager.ingest(fixture::packet(retry + .25*i, scan)));
  REQUIRE(manager.state() == State::RELOCALIZING && manager.attempts() == 2);
}

void rejectWrongMapAndDamagedIndex() {
  const auto room = fixture::cloud("btc_observable");
  const auto cfg = prior("btc_binding", room);
  auto automatic = cfg;
  automatic.btc_index_path = "auto";
  const auto legacy = PriorMapManager::load(automatic);
  REQUIRE(legacy->btcPlaceCount() == 0 && !legacy->tiles().empty());
  BtcPlaceWriter writer(cfg.btc_index_path, BTC_CONFIG_PATH);
  writer.add(3, Eigen::Isometry3d::Identity(), room);
  REQUIRE(writer.finish(cfg.map_path));
  REQUIRE(PriorMapManager::load(automatic)->btcPlaceCount() == 1);
  auto rejected = [](const Config& config) {
    try { PriorMapManager::load(config); }
    catch (const std::exception&) { return true; }
    return false;
  };
  auto other = cfg;
  other.map_path = (fixture::directory() / "rich_repeated_rooms.pcd").string();
  REQUIRE(rejected(other));
  std::filesystem::resize_file(cfg.btc_index_path, 64);
  REQUIRE(rejected(cfg));
  REQUIRE(rejected(automatic));
}
}

int main(int argc, char** argv) {
  return test_support::run(argc, argv, {
    {"rotated_anchor", rotatedAnchor},
    {"repeated_places", repeatedPlaces},
    {"replay_retry", replayRetry},
    {"reject_wrong_map_and_damaged_index", rejectWrongMapAndDamagedIndex}
  });
}
