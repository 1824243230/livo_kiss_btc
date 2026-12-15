// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "localization.h"

namespace sa_localization {

struct BtcPlace {
  int id;
  double score;
  Eigen::Isometry3d T_map_submap;
  Cloud::ConstPtr cloud;  // Points in the submap frame.
};

class BtcPlaceIndex {
public:
  ~BtcPlaceIndex();
  static std::shared_ptr<const BtcPlaceIndex> load(const std::string& index_path,
                                                   const std::string& map_path);
  size_t size() const;
  std::vector<BtcPlace> query(const Cloud& source, int top_k) const;

private:
  BtcPlaceIndex();
  struct Data;
  std::unique_ptr<Data> data_;
};

class BtcPlaceWriter {
public:
  BtcPlaceWriter(const std::string& index_path, const std::string& btc_config_path);
  ~BtcPlaceWriter();
  void add(int id, const Eigen::Isometry3d& T_map_submap, const Cloud& cloud);
  // Publish the completed index. Returns false when no submap produced a BTC.
  bool finish(const std::string& map_path);

private:
  struct Data;
  std::unique_ptr<Data> data_;
};

} // namespace sa_localization
