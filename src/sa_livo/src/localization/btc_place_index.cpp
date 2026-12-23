// SPDX-License-Identifier: GPL-2.0-only
#include "btc_place_index.h"
#include "localization_index.h"
#include <btc.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <set>
#include <unistd.h>

namespace sa_localization {
namespace {
using detail::index_io::check;
using detail::index_io::Digest;
using detail::index_io::File;
using detail::index_io::Hash;

// Native fixed-width scalars. Header, embedded extraction profile, then records
// (id, rigid pose, XYZ samples, triangle sides and three packed occupancy sets).
// The last 32 bytes authenticate all preceding bytes against the map's SHA-256.
constexpr uint64_t kMagic = 0x425443504c430001ULL;
constexpr size_t kMaxProfileBytes = 1024*1024;

Digest mapDigest(const std::string& path) {
  std::ifstream stream(path, std::ios::binary);
  check(stream.good(), "cannot open BTC prior map");
  Hash hash;
  char block[65536];
  while (stream.read(block, sizeof block) || stream.gcount())
    hash.add(block, stream.gcount());
  check(stream.eof() && !stream.bad(), "cannot read BTC prior map");
  return hash.finish();
}

ConfigSetting profile(const std::string& text, double& radius) {
  cv::FileStorage storage(text, cv::FileStorage::READ | cv::FileStorage::MEMORY);
  check(storage.isOpened(), "cannot parse BTC profile");
  ConfigSetting config{};
  load_config_setting(storage, config);
  radius=storage["submap_radius"].empty() ? 0. : storage["submap_radius"].real();
  check(std::isfinite(radius) && radius>=0., "invalid BTC submap radius");
  check(config.rough_dis_threshold_>0 && config.rough_dis_threshold_<=1 &&
        config.similarity_threshold_>=0 && config.similarity_threshold_<1, "invalid BTC thresholds");
  return config;
}

Cloud localPoints(const Cloud& cloud, double radius) {
  Cloud local;
  local.reserve(cloud.size());
  for(const auto& p:cloud)
    if(radius==0. || p.getVector3fMap().squaredNorm()<=radius*radius) local.push_back(p);
  return local;
}

std::vector<BTC> extract(const Cloud& cloud, const ConfigSetting& config) {
  // Histories and temporary planes are private to the extraction. The map's
  // read-only hash table is never extended with scans from a query session.
  BtcDescManager extractor;
  extractor.config_setting_ = config;
  pcl::PointCloud<pcl::PointXYZI>::Ptr input(new pcl::PointCloud<pcl::PointXYZI>);
  pcl::copyPointCloud(cloud, *input);
  std::vector<BTC> triangles;
  extractor.GenerateBtcDescs(input, 0, triangles);
  return triangles;
}

bool validPose(const Eigen::Isometry3d& pose) {
  return validTransform(pose) && pose.matrix().row(3)==Eigen::RowVector4d(0,0,0,1);
}

// Verify before trusting counts, embedded YAML or coordinates from a file.
class Reader {
public:
  Reader(const std::string& path, const std::string& map_path) : input_(path, std::ios::binary | std::ios::ate) {
    check(input_.good(), "cannot open BTC index");
    const std::streamoff size = input_.tellg();
    check(size>std::streamoff(sizeof(Digest)), "truncated BTC index");
    input_.seekg(0);
    const auto map_hash = mapDigest(map_path);
    Hash hash;
    hash.add(map_hash.data(), map_hash.size());
    remaining_ = size - sizeof(Digest);
    char block[65536];
    for (size_t left=remaining_; left>0;) {
      const auto n = std::min(left, sizeof block);
      check(bool(input_.read(block,n)), "truncated BTC index");
      hash.add(block,n);
      left -= n;
    }
    Digest stored;
    check(bool(input_.read(reinterpret_cast<char*>(stored.data()),stored.size())) && stored==hash.finish(),
          "BTC index SHA-256 mismatch or wrong prior map");
    input_.seekg(0);
  }

  void read(void* dst, size_t bytes) {
    check(bytes<=remaining_ && input_.read(static_cast<char*>(dst),bytes), "truncated BTC record");
    remaining_ -= bytes;
  }
  template<class T> T value() {
    T result;
    read(&result,sizeof result);
    return result;
  }
  size_t remaining() const { return remaining_; }

private:
  std::ifstream input_;
  size_t remaining_;
};
} // namespace

struct BtcPlaceWriter::Data {
  std::string path, temporary;
  File file{nullptr,std::fclose};
  ConfigSetting config{};
  double radius=0.;
  std::set<int> ids;

  ~Data() {
    if (!temporary.empty()) std::remove(temporary.c_str());
  }

  void write(const void* ptr, size_t bytes) {
    check(std::fwrite(ptr,1,bytes,file.get())==bytes, "BTC write failed");
  }
  template<class T> void value(T scalar) { write(&scalar,sizeof scalar); }
};

BtcPlaceWriter::~BtcPlaceWriter() = default;
BtcPlaceWriter::BtcPlaceWriter(const std::string& path, const std::string& config_path)
    : data_(new Data) {
  std::ifstream input(config_path, std::ios::binary | std::ios::ate);
  check(input.good() && input.tellg()>0 && input.tellg()<=std::streamoff(kMaxProfileBytes),
        "cannot read BTC profile");
  std::string text(size_t(input.tellg()),'\0');
  input.seekg(0);
  check(bool(input.read(text.data(),text.size())), "truncated BTC profile");
  data_->config = profile(text,data_->radius);
  data_->path = path;
  std::string name = path+".tmp.XXXXXX";
  const int fd = mkstemp(name.data());
  check(fd>=0, "cannot create BTC index");
  data_->temporary = std::move(name);
  data_->file.reset(fdopen(fd,"w+b"));
  if (!data_->file) {
    close(fd);
    throw std::runtime_error("cannot open BTC index stream");
  }
  data_->value(kMagic);
  data_->value<uint32_t>(text.size());
  data_->write(text.data(),text.size());
}

void BtcPlaceWriter::add(int id, const Eigen::Isometry3d& pose, const Cloud& cloud) {
  check(data_ && id>=0 && validPose(pose), "invalid BTC submap");
  // Distant mapping returns otherwise dominate triangles that the bounded
  // localization query can never observe from the same anchor.
  const Cloud local=localPoints(cloud,data_->radius);
  const auto descriptors = extract(local,data_->config);
  if (descriptors.empty()) return;
  check(data_->ids.insert(id).second, "duplicate BTC submap id");
  data_->value<int32_t>(id);
  data_->write(pose.matrix().data(),16*sizeof(double));
  data_->value<uint64_t>(local.size());
  for (const auto& p : local) data_->write(p.data,3*sizeof(float));
  data_->value<uint64_t>(descriptors.size());
  const auto bins = descriptors.front().binary_A_.occupy_array_.size();
  data_->value<uint8_t>(bins);
  for (const auto& d : descriptors) {
    data_->write(d.triangle_.data(),3*sizeof(double));
    for (const auto* corner : {&d.binary_A_,&d.binary_B_,&d.binary_C_}) {
      std::array<uint8_t,32> bits{};
      for (size_t b=0; b<bins; ++b)
        if (corner->occupy_array_[b]) bits[b/8] |= 1u<<(b%8);
      data_->write(bits.data(),(bins+7)/8);
    }
  }
}

bool BtcPlaceWriter::finish(const std::string& map_path) {
  auto data = std::move(data_);
  check(bool(data), "BTC index already closed");
  if (data->ids.empty()) return false;
  check(data->path!=map_path, "BTC index would replace prior map");
  const auto map_hash = mapDigest(map_path);
  Hash hash;
  hash.add(map_hash.data(),map_hash.size());
  auto* file = data->file.get();
  check(std::fseek(file,0,SEEK_SET)==0 && !std::ferror(file), "BTC index rewind failed");
  char block[65536];
  while (const auto n = std::fread(block,1,sizeof block,file)) hash.add(block,n);
  check(std::feof(file) && !std::ferror(file), "cannot seal BTC index");
  const auto digest = hash.finish();
  data->write(digest.data(),digest.size());
  check(std::fclose(data->file.release())==0, "BTC index close failed");
  check(std::rename(data->temporary.c_str(),data->path.c_str())==0, "BTC index rename failed");
  data->temporary.clear();
  return true;
}

struct BtcPlaceIndex::Data {
  BtcDescManager database;
  double radius=0.;
  std::vector<BtcPlace> places;
  std::vector<size_t> triangle_counts;
};

BtcPlaceIndex::BtcPlaceIndex() : data_(new Data) {}
BtcPlaceIndex::~BtcPlaceIndex() = default;
size_t BtcPlaceIndex::size() const { return data_->places.size(); }

std::shared_ptr<const BtcPlaceIndex> BtcPlaceIndex::load(const std::string& index_path,
                                                        const std::string& map_path) {
  Reader reader(index_path,map_path);
  check(reader.value<uint64_t>()==kMagic, "unsupported BTC index");
  const auto length = reader.value<uint32_t>();
  check(length>0 && length<=kMaxProfileBytes, "invalid BTC profile size");
  std::string text(length,'\0');
  reader.read(text.data(),length);
  std::shared_ptr<BtcPlaceIndex> index(new BtcPlaceIndex);
  auto& data = *index->data_;
  data.database.config_setting_ = profile(text,data.radius);
  std::set<int> ids;
  while (reader.remaining()) {
    const int id = reader.value<int32_t>();
    Eigen::Isometry3d pose;
    reader.read(pose.matrix().data(),16*sizeof(double));
    check(id>=0 && ids.insert(id).second && validPose(pose), "invalid BTC submap id or pose");
    const auto points = reader.value<uint64_t>();
    check(points>0 && points<=reader.remaining()/(3*sizeof(float)), "invalid BTC point count");
    Cloud::Ptr cloud(new Cloud);
    cloud->resize(points);
    for (auto& p : *cloud) {
      reader.read(p.data,3*sizeof(float));
      check(p.getVector3fMap().allFinite(), "non-finite BTC submap");
    }
    const auto count = reader.value<uint64_t>();
    const auto bins = reader.value<uint8_t>();
    const size_t bytes = (bins+7)/8;
    check(count>0 && bins>0 && count<=reader.remaining()/(3*sizeof(double)+3*bytes),
          "invalid BTC triangle count or bins");
    std::vector<BTC> descriptors(count);
    for (auto& d : descriptors) {
      d.frame_number_ = data.places.size();
      reader.read(d.triangle_.data(),3*sizeof(double));
      for (auto* corner : {&d.binary_A_,&d.binary_B_,&d.binary_C_}) {
        std::array<uint8_t,32> bits{};
        reader.read(bits.data(),bytes);
        corner->occupy_array_.resize(bins);
        for (size_t b=0; b<bins; ++b) {
          const bool occupied = bits[b/8] & (1u<<(b%8));
          corner->occupy_array_[b] = occupied;
          if (occupied) ++corner->summary_;
        }
      }
    }
    data.database.AddBtcDescs(descriptors);
    data.places.push_back({id,0.,pose,cloud});
    data.triangle_counts.push_back(count);
  }
  check(index->size()>0, "empty BTC index");
  return index;
}

std::vector<BtcPlace> BtcPlaceIndex::query(const Cloud& source, int top_k) const {
  if (top_k<=0 || source.empty()) return {};
  const auto descriptors = extract(localPoints(source,data_->radius),data_->database.config_setting_);
  if (descriptors.empty()) return {};
  const auto votes = data_->database.placeVotes(descriptors,size());
  std::vector<BtcPlace> ranked;
  for (size_t i=0; i<size(); ++i) {
    if (votes[i]==0.) continue;
    // Penalize a large database frame's greater chance of accidental hits.
    const double denominator = std::sqrt(double(descriptors.size()) *
                                         std::max(descriptors.size(),data_->triangle_counts[i]));
    auto place = data_->places[i];
    place.score = votes[i]/denominator;
    ranked.push_back(std::move(place));
  }
  std::sort(ranked.begin(),ranked.end(),[](const BtcPlace& a,const BtcPlace& b) {
    return a.score!=b.score ? a.score>b.score : a.id<b.id;
  });
  std::vector<BtcPlace> selected;
  for (const auto& place : ranked) {
    // Consecutive anchors at one location should not consume the whole budget.
    const bool nearby = std::any_of(selected.begin(),selected.end(),[&](const BtcPlace& chosen) {
      return (place.T_map_submap.translation()-chosen.T_map_submap.translation()).norm()<2.;
    });
    if (nearby) continue;
    selected.push_back(place);
    if (selected.size()==size_t(top_k)) break;
  }
  return selected;
}

} // namespace sa_localization
