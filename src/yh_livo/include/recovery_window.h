// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <vector>

namespace yh_livo {

// The caller groups tracks sharing plane noise before submitting an observation.
// Jacobians are in [rotation, world translation] order. residual = h(x_prior)-z.
// A current-only LiDAR group has reference=0 and a default-constructed history.
struct RelativeObservation {
  std::uint64_t reference = 0, source = 0;
  Eigen::MatrixXd current, history, noise;
  Eigen::VectorXd residual;
  int kind=0; // 0 legacy, 1 laser structure, 2 laser reflectance
};

struct RecoveryClone {
  std::uint64_t id;
  double stamp, gain;
  Eigen::Matrix3d rotation;
  Eigen::Vector3d position;
};

struct RecoveryUpdate {
  bool ok = false;
  Eigen::VectorXd dx;  // Total error in the propagated tangent, including the base solve.
  Eigen::MatrixXd covariance;
  std::vector<std::uint64_t> accepted;
  std::map<std::uint64_t,double> remaining_gain;
  double gain = 0., innovation = 0.; // Normalized weak variance drop and maximum projected NIS.
  double laser_gain=0., visual_gain=0., structure_gain=0., intensity_gain=0.;
  std::map<std::uint64_t,double> contribution;
  std::size_t conflicts = 0;
};

// Copy the committed window for each trial. Replace the live copy only after a
// successful version-checked commit. The clone means are private to the filter.
class RecoveryWindow {
public:
  const std::vector<RecoveryClone>& clones() const { return clones_; }
  const Eigen::MatrixXd& jointCovariance() const { return covariance_; }
  void clear();
  // prior already includes the process noise. transition maps the previous
  // committed full state to this event. A broken sequence discards history.
  bool propagate(const Eigen::MatrixXd& prior, const Eigen::MatrixXd& transition,
                 double stamp, double max_age);
  RecoveryUpdate update(const Eigen::MatrixXd& base_covariance, const Eigen::VectorXd& base_dx,
                        const std::vector<RelativeObservation>& observations,
                        const Eigen::Matrix3d& weak_projector, bool increment,
                        std::size_t max_candidates, std::size_t max_accepted,
                        bool left_multiply = false);
  // gain is the removable weak variance reduction from unconsumed support.
  bool retain(std::uint64_t id, const Eigen::Matrix3d& rotation, const Eigen::Vector3d& position,
              double gain, std::size_t capacity, bool joint);
  bool setGain(std::uint64_t id, double gain);
  // A reference that lost all support in a turn cannot retain historical
  // gain. Keep the score when there was no parallax or no matching budget.
  bool updateVisibility(std::uint64_t id,bool lost) { return !lost || setGain(id,0.); }
  bool drop(std::uint64_t id);

private:
  std::vector<RecoveryClone> clones_;
  std::map<std::uint64_t,std::set<std::uint64_t>> consumed_;
  Eigen::MatrixXd covariance_; // [full current state, pose clone 1, ...]
  Eigen::Index n_ = 0;
  double stamp_ = 0.;
  bool pending_ = false;
};

} // namespace yh_livo
