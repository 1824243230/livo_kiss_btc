// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <array>
#include <atomic>
#include <deque>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace cv {class Mat;}
namespace sa_localization {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Points = std::vector<Eigen::Vector3f>;
namespace detail {struct MapFeatureIndex;struct ResidualFeatureCache;struct RefinementTarget;}
struct PreparedRefinement;
struct RefinementStats {
  size_t target_builds=0,source_builds=0;
  double target_seconds=0.,source_seconds=0.,fit_seconds=0.;
};
constexpr double kPi = 3.14159265358979323846;

enum class State : uint8_t { WAIT_MAP, WAIT_SENSOR, WAIT_STATIONARY, RELOCALIZING,
  VERIFYING, RECOVERING, TRACKING, DEGRADED, LOST, FAILED, COLLECTING };
const char* stateName(State state);

struct QueryCamera;
struct Config {
  bool enabled = false;
  std::string map_path, metadata_path, calibration_id = "default", frame_id = "map";
  double map_sigma = 0.05, kiss_resolution = 0.3, fine_resolution = 0.15;
  double query_radius = 20.0, tile_size = 80.0, tile_stride = 40.0;
  int whole_map_max_voxels = 0;  // Additional limit for treating a sparse, wide map as one search target.
  int min_inliers = 30, min_query_points = 100, threads = 2;
  double correspondence_distance = 0.5, overlap_min = 0.6, rmse_max = 0.2;
  double gravity_max_deg = 10.0, observability_ratio = 1e-5;
  double verify_translation = 0.2, verify_rotation_deg = 3.0;
  double ambiguity_overlap = 0.05, ambiguity_rmse = 0.05;
  bool descriptor_cache = false, prewarm_descriptor_cache = false; // Offline search study.
  double match_timeout = 30.0, retry_delay = 5.0;
  bool retry_by_stamp = false; // Direct replay can advance faster than wall time.
  int max_attempts = 3;
  bool motion_query = false;
  double motion_imu_gap=.05, motion_local_scale=1.5, motion_parallax=.10;
  int query_image_capacity=8;
  double query_image_seconds=1.;
  std::shared_ptr<const QueryCamera> query_camera;
  bool continue_after_motion = false;
  bool gravity_search = false;
  bool multi_hypothesis_en = false;
  bool async_verify_en=false, direction_check_en=false, cross_view_en=false;
  std::string evidence_path, evidence_sha256;
  std::string map_index_path; // Explicit binding. Empty keeps PCD + YAML loading.
  std::string btc_index_path; // Optional, bound to the prior PCD.
  int btc_top_k = 5;
  std::string query_record_dir;
  double stationary_seconds = 1.0, stationary_translation = 0.05, stationary_rotation_deg = 1.0;
  double gyro_max = 0.05, gyro_std_max = 0.01, acc_std_max = 0.15;
  int stationary_frames = 5;
  double sensor_timeout = 0.5, bad_seconds = 0.5, no_observation_seconds = 0.3;
  double low_lidar_seconds = 2.0, good_seconds = 0.5, recovering_seconds = 1.0;
  double tracking_support_seconds = 0.; // Duration of one LiDAR revolution for disjoint camera-time slices.
  bool full_scan_quality_en = false;
  double full_scan_max_age = .25;
  int recovering_frames = 10, tracking_min_matches = 30, good_min_matches = 50;
  double tracking_min_ratio = 0.1, good_min_ratio = 0.2, bad_rms = 0.3;
  double visual_q_min = 0.05, max_position_variance = 3.0, max_rotation_variance = 0.25;
  double reset_rotation_std_deg = 5.0, reset_position_std = 0.2, reset_velocity_std = 0.1;
  double reset_exposure_std = 0.1, reset_gyro_bias_std = 0.01, reset_acc_bias_std = 0.1;
  double reset_gravity_std = 0.1;
  int max_lidar_buffer = 30, max_imu_buffer = 6000;
  void validate() const;
};

struct MapMetadata {
  std::string frame_id, version, calibration_id;
  Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
  static MapMetadata load(const std::string& path);
  void save(const std::string& path) const;
};

struct RootPreparationTiming {
  double extraction_seconds=0., prewarm_seconds=0.;
  size_t levels=0, indexes_built=0;
};

struct VisualLandmark {
  Eigen::Vector3d position=Eigen::Vector3d::Zero(), camera_position=Eigen::Vector3d::Zero();
  std::array<uint8_t,32> descriptor{}; // ORB, both positions in map coordinates.
};

struct MapEvidence;
class BtcPlaceIndex;
class PriorMapManager {
public:
  PriorMapManager(const Config& config, const MapMetadata& metadata, const Cloud& cloud);
  static std::shared_ptr<PriorMapManager> load(const Config& config);
  const MapEvidence* evidence() const {return evidence_.get();}
  const Cloud& cloud() const { return *cloud_; }
  const MapMetadata& metadata() const { return metadata_; }
  size_t btcPlaceCount() const;
  const std::vector<Cloud::ConstPtr>& tiles() const { return tiles_; }
  const RootPreparationTiming& rootPreparation() const;
  void writeIndex(const std::string& path,const std::vector<VisualLandmark>& landmarks={}) const;
  const std::vector<VisualLandmark>& visualLandmarks() const {return landmarks_;}
private:
  friend class KissRelocalizer;
  friend struct EvidenceFixture;
  void prepareFeatureIndex(const Config& config,const Cloud* whole_input=nullptr);
  mutable std::mutex refinement_mutex_;
  mutable std::shared_ptr<detail::ResidualFeatureCache> residual_features_;
  mutable std::shared_ptr<const detail::RefinementTarget> refinement_target_;
  MapMetadata metadata_;
  Cloud::ConstPtr cloud_;
  std::vector<Cloud::ConstPtr> tiles_;
  std::shared_ptr<const detail::MapFeatureIndex> feature_index_;
  std::shared_ptr<const BtcPlaceIndex> btc_index_;
  std::array<unsigned char,32> index_binding_{};
  std::vector<VisualLandmark> landmarks_;
  std::shared_ptr<const MapEvidence> evidence_;
  std::vector<Eigen::Vector3d> tile_centers_;
};

// Scan IDs and original point indices survive the camera-time cuts. A newer
// scan displaces an incomplete one. An index cannot vote twice.
class CompleteScans {
public:
  using Samples=std::vector<Eigen::Vector3d>;
  std::optional<Samples> observe(uint64_t id, size_t size, size_t index, const Eigen::Vector3d& world) {
    if(id<id_ || !id || !size || size>4000000 || index>=size || !world.allFinite()) return {};
    if(id>id_) {
      id_=id;
      points_.resize(size);
      seen_.assign(size,false);
      count_=0;
    }
    if(size!=points_.size() || seen_[index]) return {};
    seen_[index]=true;
    points_[index]=world;
    if(++count_!=size) return {};
    Samples complete;
    complete.swap(points_);
    return complete;
  }
private:
  uint64_t id_=0;
  size_t count_=0;
  Samples points_;
  std::vector<bool> seen_;
};
struct ScanSupport {
  uint64_t id;
  int points,matches;
  double rms;
};
struct Quality {
  std::vector<ScanSupport> scans;
  double stamp = 0.0;
  double lidar_interval_start = -1.; // Nonnegative only for a half-open LiDAR cut ending at stamp.
  int points = 0, matches = 0, visual_observations = 0;
  double raw_rms = std::numeric_limits<double>::infinity();
  double gated_rms = std::numeric_limits<double>::infinity();
  double visual_q = 0.0, position_variance = 0.0, rotation_variance = 0.0;
  double correction_translation = 0.0, correction_rotation = 0.0;
  std::vector<double> eigenvalues;
  bool finite = true, solved = true, degenerate = false, visual_available = false;
  double ratio() const { return points > 0 ? double(matches) / points : 0.0; }
};

class TrackingQualityMonitor {
public:
  explicit TrackingQualityMonitor(const Config& config) : config_(config) {}
  void reset();
  State update(const Quality& quality, State current);
  bool fresh(double now) const {
    return !config_.full_scan_quality_en ||
      (last_scan_>=0. && now-last_scan_<=config_.full_scan_max_age);
  }
  const std::string& reason() const { return reason_; }
private:
  Config config_;
  struct LidarSlice { double begin; int matches, points; };
  State fullScan(const Quality& q,State current,bool critical);
  uint64_t last_scan_id_=0, first_good_scan_ns_=0;
  double last_scan_=-1, pending_since_=-1;
  std::deque<LidarSlice> lidar_slices_;
  double last_ = -1, bad_since_ = -1, empty_since_ = -1, low_since_ = -1, good_since_ = -1;
  int good_frames_ = 0;
  std::string reason_;
};

struct ImuSample {
  double stamp = 0.0;
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero(), gyro = Eigen::Vector3d::Zero();
};
struct QueryCamera {
  std::shared_ptr<const cv::Mat> mask;
  Eigen::Isometry3d T_camera_lidar=Eigen::Isometry3d::Identity();
  std::function<Eigen::Vector2d(const Eigen::Vector3d&)> project;
  std::function<Eigen::Vector3d(const Eigen::Vector2d&)> ray;
  int width=0,height=0;
  double focal=0;
};
struct QueryImage {
  std::shared_ptr<const cv::Mat> pixels;
  std::shared_ptr<const QueryCamera> model;
  int64_t header_ns=-1, correction_ns=0;
  double stamp=-1;
  uint64_t session=0;
  int camera=0;
  std::string calibration_id;
  Eigen::Isometry3d T_anchor_lidar=Eigen::Isometry3d::Identity();
};
bool usableImage(const QueryImage&,const Config&,double end,double previous,uint64_t session);
struct LocalMotion {
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  Eigen::Vector3d gravity=Eigen::Vector3d::Zero(),velocity=Eigen::Vector3d::Zero();
  double rotation_variance=0,gravity_variance=100,bias_variance=0,velocity_variance=0;
  double stamp=-1;
  bool gravityReliable() const {return gravity_variance<.25 && gravity.norm()>1.;}
};
struct IndependentEcho {
  uint64_t scan_id=0, index=0;
  double stamp=-1;
  // Origin and endpoint are both expressed in the scan-end LiDAR frame after deskew.
  Eigen::Vector3d origin=Eigen::Vector3d::Zero(),point=Eigen::Vector3d::Zero();
};
struct Packet {
  double stamp = 0.0; // scan end, seconds
  Cloud cloud;
  std::vector<ImuSample> imu;
  std::vector<float> point_time_from_end;
  std::vector<QueryImage> images;
  Eigen::Vector3d gyro_bias=Eigen::Vector3d::Zero(),acc_bias=Eigen::Vector3d::Zero(),imu_to_lidar=Eigen::Vector3d::Zero();
  uint64_t session=0;
  uint64_t scan_id=0, propagation_version=0;
  std::vector<IndependentEcho> independent;
  // Purely stationary queries must keep their original IMU support.
  std::optional<ImuSample> evidence_boundary;
};
struct MatchResult {
  bool success = false;
  std::string reason;
  Eigen::Isometry3d T_map_lidar = Eigen::Isometry3d::Identity();
  double overlap = 0.0, rmse = std::numeric_limits<double>::infinity();
  int inliers = 0;
  bool search_complete=false;
  std::string gravity_status;
  std::vector<MatchResult> candidates; // Distinct places only after a complete ambiguous search.
  // Infinitesimal rotation about the LiDAR centre, then translation, both in map axes.
  Eigen::Matrix<double,6,6> covariance=Eigen::Matrix<double,6,6>::Zero();
};
enum class VisualVote { Unknown, Support, Conflict };
std::vector<VisualVote> compareVisualEvidence(const Config&,const std::deque<QueryImage>&,
    const std::vector<VisualLandmark>&,const std::vector<MatchResult>&,double start,double end,uint64_t session);
// Each cell casts at most one vote. Raw returns are kept separately for the
// audit, including unknown rays for which the map could not make a prediction.
struct RangeEvidence {
  int support=0,conflict=0,unknown=0,point_support=0,point_conflict=0,point_unknown=0;
  double squared_residual=0.,normalized_residual=0.;
};
struct HeadingEvidence {
  std::array<RangeEvidence,2> bands;
  int sectors=0;
  double depth_span=0.;
  int support() const {return bands[0].support+bands[1].support;}
  int conflict() const {return bands[0].conflict+bands[1].conflict;}
  double ratio() const {return double(support())/std::max(1,support()+conflict());}
};
struct DirectionalEvidence {
  HeadingEvidence predicted,opposite;
  VisualVote visual=VisualVote::Unknown;
  int views=0,scans=0;
  Eigen::Isometry3d first_view=Eigen::Isometry3d::Identity();
  uint64_t first_scan=0;
  int strong_scans=0, excluded_places=0;
  bool reverse_excluded=false;
};
struct VerificationStats {
  size_t running,pending,replaced,skipped;
};
struct DirectionalComparison {
  // Rows belong to a single frozen candidate set and one continuous query.
  // Retain counts only, never clouds or search inputs.
  struct Counts {
    int support, conflict;
    double ratio() const {return double(support)/std::max(1,support+conflict);}
  };
  struct Observation {
    Counts predicted, opposite;
    bool structured, deep;
  };
  struct Row {
    uint64_t scan;
    double stamp;
    Eigen::Isometry3d pose;
    bool still;
    std::vector<Observation> observations;
  };
  std::deque<Row> history;
  struct ImageResult {
    QueryImage image;
    std::optional<Eigen::Isometry3d> anchor;
  };
  std::vector<ImageResult> image_results;
  Eigen::Isometry3d last_view=Eigen::Isometry3d::Identity();
  std::vector<Eigen::Isometry3d> contradictions;
  std::vector<bool> contradicted;
  void compareLegacy(const Config&,const PriorMapManager&,const Packet&,const LocalMotion&,
                     const std::vector<MatchResult>&,const std::deque<QueryImage>&,double launch,
                     uint64_t session,const std::atomic<bool>& cancel);
  std::vector<DirectionalEvidence> evidence;
  int winner=-1,winner_without_far=-1;
  std::array<int64_t,2> visual_sources{{-1,-1}};
  std::optional<Eigen::Isometry3d> visual_anchor;
  bool visual_conflict=false;
  uint64_t scan_id=0;
  void compare(const Config&,const PriorMapManager&,const Packet&,const LocalMotion&,
               std::vector<MatchResult>&,const std::deque<QueryImage>&,double launch,uint64_t session,
               const std::atomic<bool>& cancel);
};
struct Recovery {
  MatchResult match;
  double stamp = 0.0;
  Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero(), mean_gyro = Eigen::Vector3d::Zero();
  bool moving = false;
  Eigen::Vector3d velocity_lidar = Eigen::Vector3d::Zero(), angular_velocity_lidar = Eigen::Vector3d::Zero();
  uint64_t session=0;
  double velocity_variance=0;
};

struct SearchPlan;
struct SearchTrace;
class KissRelocalizer {
public:
  explicit KissRelocalizer(const Config& config) : config_(config) {
    if(config_.multi_hypothesis_en) config_.descriptor_cache=true;
  }
  MatchResult match(const Cloud& source, const PriorMapManager& map,
                    const Eigen::Vector3d& gravity_lidar, const std::atomic<bool>& cancel,
                    const Eigen::Vector3d* hint = nullptr) const;
  MatchResult matchTraced(const Cloud& source, const PriorMapManager& map,
                    const Eigen::Vector3d& gravity, const std::atomic<bool>& cancel,
                    const Eigen::Vector3d* hint, SearchTrace* trace) const;
  MatchResult matchPlanned(const Cloud& source,const PriorMapManager& map,const Eigen::Vector3d& gravity,
                           const std::atomic<bool>& cancel,const Eigen::Vector3d* hint,
                           const SearchPlan& plan,SearchTrace* trace) const;
  MatchResult refine(const Cloud& source, const Cloud& target, const Eigen::Isometry3d& guess,
                     bool check_observability = true) const;
  std::shared_ptr<const PreparedRefinement> prepare(const Cloud& input,const PriorMapManager& map,
                      bool reuse_target=true,RefinementStats* stats=nullptr) const;
  MatchResult refine(const PreparedRefinement& prepared,const Eigen::Isometry3d& guess,
                     bool check_observability=true,RefinementStats* stats=nullptr) const;
  bool stationaryTransform(const Cloud& source, const Cloud& anchor, Eigen::Isometry3d& T_anchor_source) const;
private:
  MatchResult matchGravity(const Cloud& source, const PriorMapManager& map, const Eigen::Vector3d& gravity,
                           const std::atomic<bool>& cancel, const SearchPlan& plan, SearchTrace* trace,
                           std::shared_ptr<const PreparedRefinement>& prepared) const;
  Config config_;
};

const char* verificationCorrection(const Config& config,const Eigen::Isometry3d& prediction,
    const Eigen::Isometry3d& relative,const Eigen::Isometry3d& fit,const Eigen::Isometry3d* previous,
    Eigen::Isometry3d& anchor);

class RelocalizationManager {
public:
  using MatchFunction = std::function<MatchResult(const Cloud&, const Eigen::Vector3d&, const std::atomic<bool>&)>;
  RelocalizationManager(const Config& config, std::shared_ptr<const PriorMapManager> map,
                        const Eigen::Matrix3d& R_imu_lidar, MatchFunction matcher = {});
  ~RelocalizationManager();
  bool ingest(const Packet& packet); // true only for a fresh, independently verified recovery
  void poll();
  bool hasConfirmedAtBoundary() const;
  bool takeConfirmedAtBoundary(uint64_t propagation_version,double now);
  void request(const std::string& reason);
  void sensorWait(const std::string& reason);
  void rejectPacket(double stamp,const std::string& reason);
  void clockReset();
  void committed(double stamp);
  void updateQuality(const Quality& quality);
  bool processesTracking() const;
  bool valid() const { return state_ == State::TRACKING; }
  bool validAt(double now) const { return valid() && monitor_.fresh(now); }
  bool workerBusy() const { return future_.valid() || verification_.valid(); }
  VerificationStats verificationStats() const {
    return {verification_.valid(),pending_.has_value(),replaced_,skipped_};
  }
  State state() const { return state_; }
  const std::string& reason() const { return reason_; }
  uint64_t attemptId() const { return generation_; }
  int attempts() const { return attempts_; }
  const Recovery& recovery() const { return recovery_; }
  const Quality& quality() const { return quality_; }
  double processedStamp() const { return processed_stamp_; }
  uint64_t sensorEpoch() const { return sensor_epoch_; }
  uint64_t querySession() const {return query_session_;}
  const std::deque<QueryImage>& retainedImages() const {return images_;}
  const LocalMotion& localMotion() const {return motion_;}
  size_t hypotheses() const {return alternatives_.size();}
  void setRecoveryHint(const Eigen::Vector3d& position) { hint_=position; have_hint_=position.allFinite(); }
private:
  friend struct EvidenceFixture;
  void invalidate(const std::string& reason="interrupted query");
  void failed(const std::string& reason);
  double retryClock() const;
  void clearQuery();
  State collectingState() const { return config_.motion_query ? State::COLLECTING : State::WAIT_STATIONARY; }
  bool stationary(const Packet& packet, Eigen::Isometry3d& T_anchor_current);
  bool trackMotion(Packet& packet, Eigen::Isometry3d& T_anchor_current);
  struct Verification {
    // Capture before queuing. The freshness limit includes time awaiting
    // dispatch, polling and delivery at a current sensor boundary.
    std::chrono::steady_clock::time_point enqueued=std::chrono::steady_clock::now();
    double age() const {return std::chrono::duration<double>(std::chrono::steady_clock::now()-enqueued).count();}
    Packet packet;
    LocalMotion motion;
    std::deque<QueryImage> images;
    std::vector<MatchResult> candidates;
    DirectionalComparison comparison;
    uint64_t generation=0,epoch=0,session=0,version=0;
    std::string binding;
    bool final=false,check_gravity=false;
    Eigen::Vector3d gravity=Eigen::Vector3d::Zero();
    MatchResult fit;
    double seconds=0.;
  };
  std::future<Verification> verification_;
  std::optional<Verification> pending_,confirmed_;
  std::shared_ptr<SearchTrace> trace_;
  uint64_t propagation_version_=0,candidate_version_=0,last_scan_id_=0;
  size_t replaced_=0,skipped_=0;
  bool recovery_delivered_=false;
  bool expired(double stamp) const;
  void verify(Packet&& packet,const Eigen::Isometry3d& relative,bool track_motion);
  void dispatch(Verification&& task);
  void accept(Verification&& task);
  bool recover(const Packet& current,const Eigen::Isometry3d& relative,bool track_motion);
  void logEvent(const char* event,const std::string& reason,double stamp,uint64_t scan_id,
                const Verification* task=nullptr,const MatchResult* result=nullptr) const;
  void retainImages(const Packet&,const Eigen::Isometry3d&);
  struct GravityInterval {
    double stamp=0.;
    Eigen::Vector3d imu_position=Eigen::Vector3d::Zero();
    Eigen::Vector3d delta_v=Eigen::Vector3d::Zero(),delta_p=Eigen::Vector3d::Zero();
    Eigen::Vector3d lever_delta_v=Eigen::Vector3d::Zero();
    double rotation_variance=0.;
  };
  // At a moving cold start the angular deskew is known one scan before
  // the translation. Retain the timed near field only until the first fit.
  struct TimedSweep {
    Cloud points;
    std::vector<float> offsets;
    Cloud deskewed(const Eigen::Vector3d& velocity,double resolution,double radius) const;
  };
  std::optional<TimedSweep> first_sweep_;
  std::deque<GravityInterval> gravity_window_;
  void fitQueryGravity();
  bool integrateScan(Packet&, Eigen::Isometry3d& prediction, GravityInterval* interval=nullptr);
  LocalMotion motion_;
  Eigen::Vector3d previous_velocity_=Eigen::Vector3d::Zero();
  double previous_interval_=0.;
  std::deque<QueryImage> images_;
  std::vector<MatchResult> alternatives_;
  DirectionalComparison comparison_;
  bool selected_=false;
  enum class Corridor : uint8_t {Unchecked, Disabled, Open, Wall, Restarting};
  Corridor corridor_=Corridor::Unchecked;
  float wall_offset_=0.f;
  bool newTransverseWall(const Verification& task);
  double image_boundary_=-1;
  Eigen::Isometry3d image_pose_=Eigen::Isometry3d::Identity();
  uint64_t query_session_=1;
  Config config_;
  std::shared_ptr<const PriorMapManager> map_;
  Eigen::Matrix3d R_imu_lidar_;
  KissRelocalizer matcher_;
  MatchFunction match_function_;
  TrackingQualityMonitor monitor_;
  State state_ = State::WAIT_SENSOR;
  std::string reason_ = "waiting for LiDAR and IMU";
  Quality quality_;
  Cloud::Ptr anchor_, collected_, previous_scan_;
  std::string motion_failure_;
  Eigen::Isometry3d local_pose_=Eigen::Isometry3d::Identity();
  Eigen::Vector3d local_velocity_=Eigen::Vector3d::Zero(), local_acc_sum_=Eigen::Vector3d::Zero();
  double motion_stamp_=-1, motion_acc_duration_=0;
  std::deque<ImuSample> imu_window_;
  Eigen::Vector3d mean_acc_ = Eigen::Vector3d::Zero(), mean_gyro_ = Eigen::Vector3d::Zero();
  double anchor_stamp_ = -1, last_stamp_ = -1, launch_stamp_ = -1, verify_stamp_ = -1;
  int collected_frames_ = 0, verified_frames_ = 0, attempts_ = 0;
  uint64_t generation_ = 0, launched_generation_ = 0;
  std::shared_ptr<std::atomic<bool>> cancel_;
  std::future<MatchResult> future_;
  std::chrono::steady_clock::time_point launched_at_;
  double retry_after_ = -1.;
  MatchResult candidate_;
  Eigen::Isometry3d previous_anchor_=Eigen::Isometry3d::Identity();
  Recovery recovery_;
  Eigen::Vector3d hint_ = Eigen::Vector3d::Zero();
  bool have_hint_ = false;
  double processed_stamp_ = -1;
  uint64_t sensor_epoch_ = 0;
};

Cloud filteredCloud(const Cloud& cloud, double resolution, double radius = 0.0);
double rotationDistance(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b);
bool validTransform(const Eigen::Isometry3d& transform);
} // namespace sa_localization
