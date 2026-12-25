/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.

Modified for ROS 2; immediate source: integralrobotics/FAST-LIVO2 commit
d4ad051 (2025-04-09).
Further modified for this SA-LIVO reproduction by Huashuijingying, 2026-08.
*/

#ifndef IMU_PROCESSING_H
#define IMU_PROCESSING_H

#include <Eigen/Eigen>
#include <fstream>
#include <functional>
#include "common_lib.h"
#include "recovery_inputs.h"
#include <condition_variable>
#include <atomic>
#include <mutex>
#include <nav_msgs/Odometry.h>
#include <utils/so3_math.h>

const bool time_list(PointType &x,
                     PointType &y); //{return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
class ImuProcess
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  // Paired auxiliary data are owned only by this propagation attempt.
  int64_t corridor_start_ns=0;
  std::vector<yh_livo::RecoveryEcho> *recovery_echoes=nullptr;
  Eigen::MatrixXd recovery_transition;
  double propagationStart() const { return last_prop_end_time; }
  ~ImuProcess();

  void Reset();
  void resetForRelocalization(double stamp, const sensor_msgs::Imu::ConstPtr &boundary,
                              const StatesGroup &state, const V3D &mean_acceleration);
  void Reset(double start_timestamp, const sensor_msgs::Imu::ConstPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4, 4) & T);
  void set_gyr_cov_scale(const V3D &scaler);
  void set_acc_cov_scale(const V3D &scaler);
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  void set_inv_expo_cov(const double &inv_expo);
  void set_imu_init_frame_num(const int &num);
  void setImuMidpoint(bool enabled) { imu_midpoint_en_ = enabled; }
  void set_use_baseline_init(const bool v) { use_baseline_init_ = v; }
  void set_stationary_init(bool enabled, double duration, double gyro_max, double acc_std);
  void cache_init_imu(const sensor_msgs::Imu::ConstPtr &imu);
  void disable_imu();
  void disable_gravity_est();
  void disable_bias_est();
  void disable_exposure_est();
  enum class Result { Rejected, Initializing, Propagated };
  Result Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_,
                  const std::function<bool()> &authorize_commit = {});
  static bool validMeasurement(const sensor_msgs::Imu &sample);
  static bool validState(const StatesGroup &state);
  std::pair<uint64_t,uint64_t> initializationWindow() const { return init_window_; }
  // Peak bias-corrected speed over the last committed propagation event.
  double angularSpeedRadps() const { return angular_speed_radps_; }

  ofstream fout_imu;
  double IMU_mean_acc_norm = 0.;
  V3D unbiased_gyr;

  V3D cov_acc;
  V3D cov_gyr;
  V3D cov_bias_gyr;
  V3D cov_bias_acc;
  double cov_inv_expo;
  double first_lidar_time = 0.;
  bool imu_time_init = false;
  std::atomic<bool> imu_need_init{true};
  M3D Eye3d;
  V3D Zero3d;
  int lidar_type;

private:
  bool IMU_init(const MeasureGroup &meas, StatesGroup &state, int &N);
  bool UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state, PointCloudXYZI &pcl_out,
                    double &peak_angular_speed);
  void Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out);
  bool open_imu_log_ = false;
  sensor_msgs::Imu::ConstPtr last_imu;
  PointCloudXYZI::Ptr cur_pcl_un_;
  M3D Lid_rot_to_IMU;
  V3D Lid_offset_to_IMU;
  V3D mean_acc;
  V3D mean_gyr;
  V3D angvel_last;
  double angular_speed_radps_ = 0.;
  bool imu_midpoint_en_ = false;
  V3D acc_s_last;
  double last_prop_end_time;
  double time_last_scan;
  std::pair<uint64_t,uint64_t> init_window_{};
  int init_iter_num = 1, MAX_INI_COUNT = 20;
  std::vector<sensor_msgs::Imu::ConstPtr> init_imu_samples_;
  std::mutex init_imu_mutex_;
  bool stationary_init_=false;
  double stationary_duration_=1.0, stationary_gyro_max_=0.05, stationary_acc_std_=0.10;
  std::deque<sensor_msgs::Imu::ConstPtr> stationary_imus_;
  bool b_first_frame = true;
  bool use_baseline_init_ = false; // use original FAST-LIVO2 IMU_init averaging
  bool imu_en = true;
  bool gravity_est_en = true;
  bool ba_bg_est_en = true;
  bool exposure_estimate_en = true;
};
typedef std::shared_ptr<ImuProcess> ImuProcessPtr;
#endif
