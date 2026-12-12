#pragma once
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>
#include <iosfwd>
#include <vector>
#include <array>
#include <functional>

namespace sa_loop {
using Pose = Eigen::Isometry3d;
// The descriptor origins remain at each IMU anchor. Only its axes are rotated.
Pose descriptorToAnchorMeasurement(const Pose& target_from_source,
    const Eigen::Matrix3d& target_axes,const Eigen::Matrix3d& source_axes);
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using Planes = pcl::PointCloud<pcl::PointXYZINormal>;
struct GraphNode {
  double stamp = 0;
  Pose raw = Pose::Identity(), optimized = Pose::Identity();
};
struct GraphEdge {
  // Measurement maps coordinates in node b to coordinates in node a.
  int a = -1, b = -1;
  Pose measurement = Pose::Identity();
  Matrix6 information = Matrix6::Identity(); // [rotation radians; translation meters]
  bool loop = false;
};
class PoseGraph {
public:
  std::vector<GraphNode> nodes;
  std::vector<GraphEdge> edges;
  bool optimize(int iterations = 50);
  // IMU roll and pitch stay observable during mapping. A positive standard
  // deviation constrains graph tilt without constraining yaw or position.
  bool optimize(const Eigen::Vector3d& gravity_direction,double gravity_sigma_rad,int iterations = 50);
  Pose correctionAt(double stamp) const;
};
struct VerificationConfig {
  double radius = .3, min_overlap = .35, max_rmse = .15;
  double min_eigen_ratio = 1e-4, rotation_length = 2.0;
  int min_plane_matches = 6;
};
struct Verification {
  bool accepted = false;
  std::string reason = "empty_cloud";
  double overlap_forward = 0, overlap_reverse = 0, rmse = 0, eigen_ratio = 0;
  int plane_matches = 0;
  Matrix6 information = Matrix6::Zero();
  void checkAnchorDistance(double measured_distance_m,double max_distance_m) {
    if(accepted && max_distance_m>0. && measured_distance_m>max_distance_m) {
      accepted=false;
      reason="anchor_distance";
    }
  }
};
Verification verifyRegistration(const Cloud &source, const Cloud &target,
    const Planes &source_planes, const Planes &target_planes, const Pose &target_from_source,
    const VerificationConfig &cfg);
Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured);
Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured,int& attempts);
Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured,int& attempts,bool perturb_yaw);
using SupportBlock=std::array<int64_t,3>;
struct LoopSupport {
  std::vector<SupportBlock> cells;
  std::vector<int64_t> scan_ids;
};
struct IndependentCheck {
  std::string reason;
  std::array<size_t,2> count{};
  Pose closure=Pose::Identity();
  bool measured=false;
  Matrix6 information=Matrix6::Zero();
  std::vector<SupportBlock> cells;
};
IndependentCheck verifyDisjointSupport(const Cloud& source,const Cloud& target,
    const Pose& world_from_source,const Pose& world_from_target,
    const Pose& measurement,const VerificationConfig& config);
std::vector<Matrix6> limitLoopInformation(const std::vector<GraphEdge>& edges,
    const std::vector<GraphNode>& nodes,const std::vector<LoopSupport>& support,
    double rotation_length,double cap);
bool independentClosure(const Pose& forward,const Pose& reverse,double meters,double degrees);
std::vector<Matrix6> limitSharedInformation(const std::vector<GraphEdge>& edges,
    const std::vector<GraphNode>& nodes,const std::vector<std::vector<SupportBlock>>& blocks,
    double rotation_length,double cap);
void weightFrozenLoops(PoseGraph& graph,const std::function<Cloud::Ptr(int)>& load,
    const VerificationConfig& config,const std::string& mode,double weight,std::ostream& audit);
Cloud::Ptr voxelFilter(const Cloud &cloud, double leaf);
bool validPose(const Pose &pose);
// Marginals use [world rotation perturbation; world additive translation].
Matrix6 odometryInformation(const Pose& a,const Pose& b,const Matrix6& covariance_a,
                            const Matrix6& covariance_b);
bool consistentOdometry(const Pose& a,const Pose& b,const Matrix6& covariance_a,
                        const Matrix6& covariance_b,const Pose& measurement);
enum class LoopSource { Btc, Nearest };
// One instance per source submap. Process BTC first to resolve duplicate endpoints.
class LoopSelection {
public:
  bool done(LoopSource source) const { return (source==LoopSource::Btc?btc_:nearest_)>=0; }
  bool consider(LoopSource source,int target,bool geometry,bool innovation) {
    if (!geometry || !innovation || done(source)) return false;
    int& selected=source==LoopSource::Btc?btc_:nearest_;
    selected=target;
    return btc_!=nearest_;
  }
private:
  int btc_=-1,nearest_=-1;
};
bool consistentCorrections(const Pose& previous,const Pose& current,const Eigen::Vector3d& anchor,
                           double distance,double angle_deg);
void writePose(std::ostream &out, double stamp, const Pose &pose);
} // namespace sa_loop
