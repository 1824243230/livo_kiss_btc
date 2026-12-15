#include "btc.h"
#include <map>
#include <set>
#include <array>
#include "descriptor_geometry.h"
#include <limits>
#include <stdexcept>

namespace {
// Radius shared by sparse plane ICP and the finite support used for BTC ranking.
constexpr double kPlaneCorrespondenceRadius = 3.0;

int64_t voxelIndex(double position, double leaf) {
  const double cell = std::floor(position / leaf);
  const double limit = std::ldexp(1., 63);
  if (!std::isfinite(cell) || cell < -limit || cell >= limit)
    throw std::invalid_argument("BTC voxel coordinate is outside the index range");
  return static_cast<int64_t>(cell);
}

std::vector<BtcCandidate> scheduleSeeds(std::vector<BtcCandidate> strong, std::vector<BtcCandidate> weak,
    int budget, bool refit, BtcSearchTrace* trace, const std::map<int,double>& support);
}

void load_config_setting(std::string &config_file,
                         ConfigSetting &config_setting) {
  cv::FileStorage fSettings(config_file, cv::FileStorage::READ);
  if (!fSettings.isOpened()) {
    std::cerr << "Failed to open settings file at: " << config_file
              << std::endl;
    throw std::runtime_error("Cannot open BTC configuration: " + config_file);
  }

  load_config_setting(fSettings, config_setting);
  std::cout << "Sucessfully load config file:" << config_file << std::endl;
}

void load_config_setting(const cv::FileStorage &fSettings,
                         ConfigSetting &config_setting) {
  // for binary descriptor
  config_setting.useful_corner_num_ = fSettings["useful_corner_num"];
  config_setting.plane_merge_normal_thre_ =
      fSettings["plane_merge_normal_thre"];
  config_setting.plane_merge_dis_thre_ = fSettings["plane_merge_dis_thre"];
  config_setting.plane_detection_thre_ = fSettings["plane_detection_thre"];
  config_setting.voxel_size_ = fSettings["voxel_size"];
  config_setting.voxel_init_num_ = fSettings["voxel_init_num"];
  config_setting.proj_plane_num_ = fSettings["proj_plane_num"];
  config_setting.proj_image_resolution_ = fSettings["proj_image_resolution"];
  config_setting.proj_image_high_inc_ = fSettings["proj_image_high_inc"];
  config_setting.proj_dis_min_ = fSettings["proj_dis_min"];
  config_setting.proj_dis_max_ = fSettings["proj_dis_max"];
  config_setting.summary_min_thre_ = fSettings["summary_min_thre"];
  config_setting.line_filter_enable_ = fSettings["line_filter_enable"];

  // std descriptor
  config_setting.descriptor_near_num_ = fSettings["descriptor_near_num"];
  config_setting.descriptor_min_len_ = fSettings["descriptor_min_len"];
  config_setting.descriptor_max_len_ = fSettings["descriptor_max_len"];
  config_setting.non_max_suppression_radius_ = fSettings["max_constrait_dis"];
  config_setting.std_side_resolution_ = fSettings["triangle_resolution"];

  // candidate search
  config_setting.skip_near_num_ = fSettings["skip_near_num"];
  config_setting.candidate_num_ = fSettings["candidate_num"];
  config_setting.rough_dis_threshold_ = fSettings["rough_dis_threshold"];
  config_setting.similarity_threshold_ = fSettings["similarity_threshold"];
  config_setting.icp_threshold_ = fSettings["icp_threshold"];
  config_setting.normal_threshold_ = fSettings["normal_threshold"];
  config_setting.dis_threshold_ = fSettings["dis_threshold"];
  // 统一闭区间分箱和容量检查，避免配置加载与实际提取的定义不一致。
  (void)btc_detail::descriptorBins(config_setting);
  if (config_setting.voxel_size_<=0 || config_setting.voxel_init_num_<3 ||
      config_setting.proj_image_resolution_<=0 || config_setting.proj_image_high_inc_<=0 ||
      config_setting.proj_dis_max_<=config_setting.proj_dis_min_ ||
      config_setting.std_side_resolution_<=0 || config_setting.descriptor_near_num_<3 ||
      config_setting.useful_corner_num_<3 || config_setting.candidate_num_<1)
    throw std::invalid_argument("Invalid BTC configuration");

}

void down_sampling_voxel(pcl::PointCloud<pcl::PointXYZI> &pl_feat,
                         double voxel_size) {
  if (voxel_size < 0.01) {
    return;
  }
  std::unordered_map<VOXEL_LOC, M_POINT> voxel_map;
  uint plsize = pl_feat.size();

  for (uint i = 0; i < plsize; i++) {
    pcl::PointXYZI &p_c = pl_feat[i];
    const VOXEL_LOC position(voxelIndex(p_c.x, voxel_size), voxelIndex(p_c.y, voxel_size),
                             voxelIndex(p_c.z, voxel_size));
    auto iter = voxel_map.find(position);
    if (iter != voxel_map.end()) {
      iter->second.xyz[0] += p_c.x;
      iter->second.xyz[1] += p_c.y;
      iter->second.xyz[2] += p_c.z;
      iter->second.intensity += p_c.intensity;
      iter->second.count++;
    } else {
      M_POINT anp;
      anp.xyz[0] = p_c.x;
      anp.xyz[1] = p_c.y;
      anp.xyz[2] = p_c.z;
      anp.intensity = p_c.intensity;
      anp.count = 1;
      voxel_map[position] = anp;
    }
  }
  plsize = voxel_map.size();
  pl_feat.clear();
  pl_feat.resize(plsize);

  uint i = 0;
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); ++iter) {
    pl_feat[i].x = iter->second.xyz[0] / iter->second.count;
    pl_feat[i].y = iter->second.xyz[1] / iter->second.count;
    pl_feat[i].z = iter->second.xyz[2] / iter->second.count;
    pl_feat[i].intensity = iter->second.intensity / iter->second.count;
    i++;
  }
}
double binary_similarity(const BinaryDescriptor &b1,
                         const BinaryDescriptor &b2) {
  if (b1.occupy_array_.size()!=b2.occupy_array_.size() || b1.summary_+b2.summary_==0) return 0.0;
  double dis = 0;
  for (size_t i = 0; i < b1.occupy_array_.size(); i++) {
    // to be debug hanming distance
    if (b1.occupy_array_[i] == true && b2.occupy_array_[i] == true) {
      dis += 1;
    }
  }
  return 2 * dis / (b1.summary_ + b2.summary_);
}

bool binary_greater_sort(BinaryDescriptor a, BinaryDescriptor b) {
  return (a.summary_ > b.summary_);
}

bool plane_greater_sort(std::shared_ptr<Plane> plane1,
                        std::shared_ptr<Plane> plane2) {
  return plane1->points_size_ > plane2->points_size_;
}

void OctoTree::init_octo_tree() {
  if (voxel_points_.size() > config_setting_.voxel_init_num_) {
    init_plane();
  }
}

void OctoTree::init_plane() {
  plane_ptr_->covariance_ = Eigen::Matrix3d::Zero();
  plane_ptr_->center_ = Eigen::Vector3d::Zero();
  plane_ptr_->normal_ = Eigen::Vector3d::Zero();
  plane_ptr_->points_size_ = voxel_points_.size();
  plane_ptr_->radius_ = 0;
  for (auto pi : voxel_points_) {
    plane_ptr_->covariance_ += pi * pi.transpose();
    plane_ptr_->center_ += pi;
  }
  plane_ptr_->center_ = plane_ptr_->center_ / plane_ptr_->points_size_;
  plane_ptr_->covariance_ =
      plane_ptr_->covariance_ / plane_ptr_->points_size_ -
      plane_ptr_->center_ * plane_ptr_->center_.transpose();
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane_ptr_->covariance_);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evalsReal;
  evalsReal = evals.real();
  Eigen::Matrix3d::Index evalsMin, evalsMax;
  evalsReal.rowwise().sum().minCoeff(&evalsMin);
  evalsReal.rowwise().sum().maxCoeff(&evalsMax);
  int evalsMid = 3 - evalsMin - evalsMax;
  if (evalsReal(evalsMin) < config_setting_.plane_detection_thre_) {
    plane_ptr_->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
        evecs.real()(2, evalsMin);
    plane_ptr_->min_eigen_value_ = evalsReal(evalsMin);
    plane_ptr_->radius_ = sqrt(evalsReal(evalsMax));
    plane_ptr_->is_plane_ = true;

    plane_ptr_->d_ = -(plane_ptr_->normal_(0) * plane_ptr_->center_(0) +
                       plane_ptr_->normal_(1) * plane_ptr_->center_(1) +
                       plane_ptr_->normal_(2) * plane_ptr_->center_(2));
    plane_ptr_->p_center_.x = plane_ptr_->center_(0);
    plane_ptr_->p_center_.y = plane_ptr_->center_(1);
    plane_ptr_->p_center_.z = plane_ptr_->center_(2);
    plane_ptr_->p_center_.normal_x = plane_ptr_->normal_(0);
    plane_ptr_->p_center_.normal_y = plane_ptr_->normal_(1);
    plane_ptr_->p_center_.normal_z = plane_ptr_->normal_(2);
  } else {
    plane_ptr_->is_plane_ = false;
  }
}

void publish_binary(const std::vector<BinaryDescriptor> &binary_list,
                    const Eigen::Vector3d &text_color,
                    const std::string &text_ns,
                    const ros::Publisher &text_publisher) {
  visualization_msgs::MarkerArray text_array;
  visualization_msgs::Marker text;
  text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  text.action = visualization_msgs::Marker::ADD;
  text.ns = text_ns;
  text.color.a = 0.8;  // Don't forget to set the alpha!
  text.scale.z = 0.08;
  text.pose.orientation.w = 1.0;
  text.header.frame_id = "camera_init";
  for (size_t i = 0; i < binary_list.size(); i++) {
    text.pose.position.x = binary_list[i].location_[0];
    text.pose.position.y = binary_list[i].location_[1];
    text.pose.position.z = binary_list[i].location_[2];
    std::ostringstream str;
    str << std::to_string((int)(binary_list[i].summary_));
    text.text = str.str();
    text.scale.x = 0.5;
    text.scale.y = 0.5;
    text.scale.z = 0.5;
    text.color.r = text_color[0];
    text.color.g = text_color[1];
    text.color.b = text_color[2];
    text.color.a = 1;
    text.id++;
    text_array.markers.push_back(text);
  }
  for (int i = 1; i < 100; i++) {
    text.color.a = 0;
    text.id++;
    text_array.markers.push_back(text);
  }
  text_publisher.publish(text_array);
  return;
}

void publish_std_list(const std::vector<BTC> &btc_list,
                      const ros::Publisher &std_publisher) {
  // publish descriptor
  visualization_msgs::MarkerArray ma_line;
  visualization_msgs::Marker m_line;
  m_line.type = visualization_msgs::Marker::LINE_LIST;
  m_line.action = visualization_msgs::Marker::ADD;
  m_line.ns = "std";
  // Don't forget to set the alpha!
  m_line.scale.x = 0.5;
  m_line.pose.orientation.w = 1.0;
  m_line.header.frame_id = "camera_init";
  m_line.id = 0;
  m_line.points.clear();
  m_line.color.r = 0;
  m_line.color.g = 1;
  m_line.color.b = 0;
  m_line.color.a = 1;
  for (auto var : btc_list) {
    geometry_msgs::Point p;
    p.x = var.binary_A_.location_[0];
    p.y = var.binary_A_.location_[1];
    p.z = var.binary_A_.location_[2];
    m_line.points.push_back(p);
    p.x = var.binary_B_.location_[0];
    p.y = var.binary_B_.location_[1];
    p.z = var.binary_B_.location_[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();
    p.x = var.binary_C_.location_[0];
    p.y = var.binary_C_.location_[1];
    p.z = var.binary_C_.location_[2];
    m_line.points.push_back(p);
    p.x = var.binary_B_.location_[0];
    p.y = var.binary_B_.location_[1];
    p.z = var.binary_B_.location_[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();
    p.x = var.binary_C_.location_[0];
    p.y = var.binary_C_.location_[1];
    p.z = var.binary_C_.location_[2];
    m_line.points.push_back(p);
    p.x = var.binary_A_.location_[0];
    p.y = var.binary_A_.location_[1];
    p.z = var.binary_A_.location_[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();
  }
  for (int j = 0; j < 1000 * 3; j++) {
    m_line.color.a = 0.00;
    ma_line.markers.push_back(m_line);
    m_line.id++;
  }
  std_publisher.publish(ma_line);
  m_line.id = 0;
  ma_line.markers.clear();
}

void publish_std(const std::vector<std::pair<BTC, BTC>> &match_std_list,
                 const Eigen::Matrix4d &transform1,
                 const Eigen::Matrix4d &transform2,
                 const ros::Publisher &std_publisher) {
  // publish descriptor
  // bool transform_enable = true;
  visualization_msgs::MarkerArray ma_line;
  visualization_msgs::Marker m_line;
  m_line.type = visualization_msgs::Marker::LINE_LIST;
  m_line.action = visualization_msgs::Marker::ADD;
  m_line.ns = "lines";
  // Don't forget to set the alpha!
  m_line.scale.x = 0.25;
  m_line.pose.orientation.w = 1.0;
  m_line.header.frame_id = "camera_init";
  m_line.id = 0;
  int max_pub_cnt = 1;
  for (auto var : match_std_list) {
    if (max_pub_cnt > 100) {
      break;
    }
    max_pub_cnt++;
    m_line.color.a = 0.8;
    m_line.points.clear();
    // m_line.color.r = 0 / 255;
    // m_line.color.g = 233.0 / 255;
    // m_line.color.b = 0 / 255;
    m_line.color.r = 252.0 / 255;
    m_line.color.g = 233.0 / 255;
    m_line.color.b = 79.0 / 255;
    geometry_msgs::Point p;
    Eigen::Vector3d t_p;
    t_p = var.second.binary_A_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);

    t_p = var.second.binary_B_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();

    t_p = var.second.binary_C_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);

    t_p = var.second.binary_B_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();

    t_p = var.second.binary_C_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);

    t_p = var.second.binary_A_.location_;
    t_p = transform2.block<3, 3>(0, 0) * t_p + transform2.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();
    // another
    m_line.points.clear();
    // 252; 233; 79

    m_line.color.r = 1;
    m_line.color.g = 1;
    m_line.color.b = 1;
    // m_line.color.r = 252.0 / 255;
    // m_line.color.g = 233.0 / 255;
    // m_line.color.b = 79.0 / 255;
    t_p = var.first.binary_A_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);

    t_p = var.first.binary_B_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();

    t_p = var.first.binary_C_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    t_p = var.first.binary_B_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();

    t_p = var.first.binary_C_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    t_p = var.first.binary_A_.location_;
    t_p = transform1.block<3, 3>(0, 0) * t_p + transform1.block<3, 1>(0, 3);
    p.x = t_p[0];
    p.y = t_p[1];
    p.z = t_p[2];
    m_line.points.push_back(p);
    ma_line.markers.push_back(m_line);
    m_line.id++;
    m_line.points.clear();
    // debug
    // std_publisher.publish(ma_line);
    // std::cout << "var first: " << var.first.triangle_.transpose()
    //           << " , var second: " << var.second.triangle_.transpose()
    //           << std::endl;
    // getchar();
  }
  for (int j = 0; j < 100 * 6; j++) {
    m_line.color.a = 0.00;
    ma_line.markers.push_back(m_line);
    m_line.id++;
  }
  std_publisher.publish(ma_line);
  m_line.id = 0;
  ma_line.markers.clear();
}

double calc_triangle_dis(
    const std::vector<std::pair<BTC, BTC>> &match_std_list) {
  double mean_triangle_dis = 0;
  for (auto var : match_std_list) {
    mean_triangle_dis += (var.first.triangle_ - var.second.triangle_).norm() /
                         var.first.triangle_.norm();
  }
  if (match_std_list.size() > 0) {
    mean_triangle_dis = mean_triangle_dis / match_std_list.size();
  } else {
    mean_triangle_dis = -1;
  }
  return mean_triangle_dis;
}

double calc_binary_similaity(
    const std::vector<std::pair<BTC, BTC>> &match_std_list) {
  double mean_binary_similarity = 0;
  for (auto var : match_std_list) {
    mean_binary_similarity +=
        (binary_similarity(var.first.binary_A_, var.second.binary_A_) +
         binary_similarity(var.first.binary_B_, var.second.binary_B_) +
         binary_similarity(var.first.binary_C_, var.second.binary_C_)) /
        3;
  }
  if (match_std_list.size() > 0) {
    mean_binary_similarity = mean_binary_similarity / match_std_list.size();
  } else {
    mean_binary_similarity = -1;
  }
  return mean_binary_similarity;
}

void CalcQuation(const Eigen::Vector3d &vec, const int axis,
                 geometry_msgs::Quaternion &q) {
  Eigen::Vector3d x_body = vec;
  Eigen::Vector3d y_body(1, 1, 0);
  if (x_body(2) != 0) {
    y_body(2) = -(y_body(0) * x_body(0) + y_body(1) * x_body(1)) / x_body(2);
  } else {
    if (x_body(1) != 0) {
      y_body(1) = -(y_body(0) * x_body(0)) / x_body(1);
    } else {
      y_body(0) = 0;
    }
  }
  y_body.normalize();
  Eigen::Vector3d z_body = x_body.cross(y_body);
  Eigen::Matrix3d rot;

  rot << x_body(0), x_body(1), x_body(2), y_body(0), y_body(1), y_body(2),
      z_body(0), z_body(1), z_body(2);
  Eigen::Matrix3d rotation = rot.transpose();
  if (axis == 2) {
    Eigen::Matrix3d rot_inc;
    rot_inc << 0, 0, 1, 0, 1, 0, -1, 0, 0;
    rotation = rotation * rot_inc;
  }
  Eigen::Quaterniond eq(rotation);
  q.w = eq.w();
  q.x = eq.x();
  q.y = eq.y();
  q.z = eq.z();
}

void pubPlane(const ros::Publisher &plane_pub, const std::string plane_ns,
              const int plane_id, const pcl::PointXYZINormal normal_p,
              const float radius, const Eigen::Vector3d rgb) {
  visualization_msgs::Marker plane;
  plane.header.frame_id = "camera_init";
  plane.header.stamp = ros::Time();
  plane.ns = plane_ns;
  plane.id = plane_id;
  plane.type = visualization_msgs::Marker::CUBE;
  plane.action = visualization_msgs::Marker::ADD;
  plane.pose.position.x = normal_p.x;
  plane.pose.position.y = normal_p.y;
  plane.pose.position.z = normal_p.z;
  geometry_msgs::Quaternion q;
  Eigen::Vector3d normal_vec(normal_p.normal_x, normal_p.normal_y,
                             normal_p.normal_z);
  CalcQuation(normal_vec, 2, q);
  plane.pose.orientation = q;
  plane.scale.x = 3.0 * radius;
  plane.scale.y = 3.0 * radius;
  plane.scale.z = 0.1;
  plane.color.a = 0.8;  // 0.8
  plane.color.r = fabs(rgb(0));
  plane.color.g = fabs(rgb(1));
  plane.color.b = fabs(rgb(2));
  plane.lifetime = ros::Duration();
  plane_pub.publish(plane);
}

void BtcDescManager::GenerateBtcDescs(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &input_cloud, const int frame_id,
    std::vector<BTC> &btcs_vec) {  // step1, voxelization and plane dection
  btcs_vec.clear();
  // 在创建临时体素及修改历史之前拒绝非法提取配置。
  (void)btc_detail::descriptorBins(config_setting_);
  if (frame_id < 0 || static_cast<size_t>(frame_id) != plane_cloud_vec_.size())
    throw std::invalid_argument("BTC frame ids must be contiguous and start at zero");
  if (!input_cloud || input_cloud->empty()) {
    plane_cloud_vec_.emplace_back(new pcl::PointCloud<pcl::PointXYZINormal>);
    history_binary_list_.emplace_back();
    return;
  }
  for (const auto &p : *input_cloud)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      throw std::invalid_argument("BTC input contains nonfinite coordinates");
  VoxelMap voxel_map;
  init_voxel_map(input_cloud, voxel_map);
  pcl::PointCloud<pcl::PointXYZINormal>::Ptr plane_cloud(
      new pcl::PointCloud<pcl::PointXYZINormal>);
  get_plane(voxel_map, plane_cloud);
  if (print_debug_info_) {
    std::cout << "[Description] planes size:" << plane_cloud->size()
              << std::endl;
  }


  // step3, extraction binary descriptors
  std::vector<std::shared_ptr<Plane>> proj_plane_list;
  std::vector<std::shared_ptr<Plane>> merge_plane_list;
  get_project_plane(voxel_map, proj_plane_list);
  if (proj_plane_list.size() == 0) {
    std::shared_ptr<Plane> single_plane(new Plane);
    single_plane->normal_ << 0, 0, 1;
    single_plane->center_ << input_cloud->points[0].x, input_cloud->points[0].y,
        input_cloud->points[0].z;
    merge_plane_list.push_back(single_plane);
  } else {
    sort(proj_plane_list.begin(), proj_plane_list.end(), plane_greater_sort);
    merge_plane(proj_plane_list, merge_plane_list);
    sort(merge_plane_list.begin(), merge_plane_list.end(), plane_greater_sort);
  }
  std::vector<BinaryDescriptor> binary_list;
  binary_extractor(merge_plane_list, input_cloud, binary_list);
  // corner_cloud_vec_.push_back(corner_points);
  if (print_debug_info_) {
    std::cout << "[Description] binary size:" << binary_list.size()
              << std::endl;
  }

  // step4, generate stable triangle descriptors
  btcs_vec.clear();
  generate_btc(binary_list, frame_id, btcs_vec);
  if (print_debug_info_) {
    std::cout << "[Description] btcs size:" << btcs_vec.size() << std::endl;
  }
  // Commit both histories only after the projection and triangle extraction succeeded.
  plane_cloud_vec_.push_back(plane_cloud);
  history_binary_list_.push_back(std::move(binary_list));
}

void BtcDescManager::SearchLoop(
    const std::vector<BTC> &btcs_vec, std::pair<int, double> &loop_result,
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> &loop_transform,
    std::vector<std::pair<BTC, BTC>> &loop_std_pair) {
  SearchLoopWithTrace(btcs_vec, loop_result, loop_transform, loop_std_pair, nullptr);
}

void BtcDescManager::SearchLoopWithTrace(
    const std::vector<BTC> &btcs_vec, std::pair<int, double> &loop_result,
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> &loop_transform,
    std::vector<std::pair<BTC, BTC>> &loop_std_pair, BtcSearchTrace *trace) {
  loop_result={-1,0.};
  loop_transform={Eigen::Vector3d::Zero(),Eigen::Matrix3d::Identity()};
  loop_std_pair.clear();
  auto ranked=RankedCandidates(btcs_vec,4,trace);
  if (!ranked.empty()) {
    auto& first=ranked.front();
    loop_result={first.target,first.score};
    loop_transform=first.transform;
    loop_std_pair=std::move(first.triangles);
  }
}

bool refitConsensus(BtcCandidate& candidate) {
  using Point=std::array<double,3>;
  std::map<Point,std::set<Point>> forward, reverse;
  for(const auto& match:candidate.triangles) {
    for(const auto corner:{&BTC::binary_A_,&BTC::binary_B_,&BTC::binary_C_}) {
      const auto& x=(match.first.*corner).location_;
      const auto& y=(match.second.*corner).location_;
      if(!x.allFinite() || !y.allFinite()) continue;
      Point a{x.x(),x.y(),x.z()},b{y.x(),y.y(),y.z()};
      forward[a].insert(b);reverse[b].insert(a);
    }
  }
  std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>> unique;
  for(const auto& item:forward) {
    if(item.second.size()!=1) continue;
    const auto& target=*item.second.begin();
    if(reverse.at(target).size()==1)
      unique.emplace_back(Eigen::Map<const Eigen::Vector3d>(item.first.data()),
                          Eigen::Map<const Eigen::Vector3d>(target.data()));
  }
  candidate.distinct_corners=static_cast<int>(unique.size());
  if(unique.size()<3) return false;
  auto transform=candidate.transform;
  for(int iter=0;iter<4;++iter) {
    Eigen::Vector3d cx=Eigen::Vector3d::Zero(),cy=Eigen::Vector3d::Zero();
    std::vector<double> weights;
    double total=0;
    for(const auto& pair:unique) {
      double error=(transform.second*pair.first+transform.first-pair.second).norm();
      double w=1./std::max(1.,error/.25);
      weights.push_back(w);total+=w;cx+=w*pair.first;cy+=w*pair.second;
    }
    cx/=total;cy/=total;
    Eigen::Matrix3d H=Eigen::Matrix3d::Zero();
    for(size_t i=0;i<unique.size();++i)
      H+=weights[i]*(unique[i].first-cx)*(unique[i].second-cy).transpose()/total;
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H,Eigen::ComputeFullU|Eigen::ComputeFullV);
    const auto values=svd.singularValues();
    if(!values.allFinite() || values[1]<=std::max(1e-6,values[0]*1e-4)) return false;
    Eigen::Matrix3d V=svd.matrixV();
    if((V*svd.matrixU().transpose()).determinant()<0) V.col(2)*=-1;
    transform.second=V*svd.matrixU().transpose();transform.first=cy-transform.second*cx;
  }
  std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>> inliers;
  Eigen::Vector3d cx=Eigen::Vector3d::Zero(),cy=Eigen::Vector3d::Zero();
  for(const auto& pair:unique) {
    if((transform.second*pair.first+transform.first-pair.second).norm()>.5) continue;
    inliers.push_back(pair);cx+=pair.first;cy+=pair.second;
  }
  if(inliers.size()<3 || inliers.size()*2<unique.size()) return false;
  cx/=inliers.size();cy/=inliers.size();
  Eigen::Matrix3d H=Eigen::Matrix3d::Zero();
  for(const auto& pair:inliers) H+=(pair.first-cx)*(pair.second-cy).transpose()/inliers.size();
  Eigen::JacobiSVD<Eigen::Matrix3d> fit(H,Eigen::ComputeFullU|Eigen::ComputeFullV);
  const auto values=fit.singularValues();
  if(!values.allFinite() || values[1]<=std::max(1e-6,values[0]*1e-4)) return false;
  Eigen::Matrix3d V=fit.matrixV();
  if((V*fit.matrixU().transpose()).determinant()<0) V.col(2)*=-1;
  candidate.transform.second=V*fit.matrixU().transpose();
  candidate.transform.first=cy-candidate.transform.second*cx;
  return true;
}

std::vector<BtcCandidate> BtcDescManager::RankedCandidates(const std::vector<BTC>& descriptors,
    int min_triangles,BtcSearchTrace* trace,int only_target,int weak_budget,bool refit) {
  return RankedCandidates(descriptors,min_triangles,trace,only_target,weak_budget,refit,false);
}

std::vector<BtcCandidate> BtcDescManager::RankedCandidates(const std::vector<BTC>& descriptors,
    int min_triangles,BtcSearchTrace* trace,int only_target,int weak_budget,bool refit,
    bool independent_dense_verification) {
  if(weak_budget<0 || weak_budget>2) throw std::invalid_argument("invalid weak candidate budget");
  if(independent_dense_verification && (!refit || weak_budget==0))
    throw std::invalid_argument("dense proposals require corner consensus and a bounded budget");
  if (trace) *trace=BtcSearchTrace{};
  std::vector<BTCMatchList> rough;
  candidate_selector(descriptors,rough,trace,only_target);
  std::vector<BtcCandidate> result,weak;
  std::map<int,double> support;
  for (const auto& frame:rough) {
    BtcCandidate c;
    c.target=frame.match_id_.second;
    candidate_verify(frame,c.score,c.transform,c.triangles,min_triangles,&support[c.target]);
    if (trace) trace->candidates.push_back({c.target,frame.match_list_.size(),c.triangles.size(),c.score});
    if(c.triangles.size()<size_t(min_triangles)) continue;
    if(c.score>config_setting_.icp_threshold_) result.push_back(std::move(c));
    else if(weak_budget && (c.score>.40 || (independent_dense_verification && support.at(c.target)>0.))) {
      c.weak=true;weak.push_back(std::move(c));
    }
  }
  // Keep the broad plane score for strong/weak admission. Within each class,
  // finite, observed patches outrank distant extensions of the same walls.
  return scheduleSeeds(std::move(result),std::move(weak),weak_budget,refit,trace,support);
}

namespace {
std::vector<BtcCandidate> scheduleSeeds(std::vector<BtcCandidate> result,std::vector<BtcCandidate> weak,
    int weak_budget,bool refit,BtcSearchTrace* trace,const std::map<int,double>& support) {
  auto priority=[&](const auto& a,const auto& b) {
    if (!support.empty() && support.at(a.target)!=support.at(b.target))
      return support.at(a.target)>support.at(b.target);
    if (a.score!=b.score) return a.score>b.score;
    if (a.triangles.size()!=b.triangles.size()) return a.triangles.size()>b.triangles.size();
    return a.target<b.target;
  };
  std::sort(result.begin(),result.end(),priority);
  std::sort(weak.begin(),weak.end(),priority);
  for(auto& candidate:result) {
    if(refit) candidate.seed_method=refitConsensus(candidate)?"corner_consensus":"degenerate_fallback";
  }
  int admitted=0;
  for(auto& c:weak) {
    const auto original=c.transform;
    std::string rejection;
    if(admitted>=weak_budget) rejection="weak_budget_exhausted";
    else if(!refitConsensus(c)) rejection="degenerate_no_qualified_seed";
    if(!rejection.empty()) {
      if(trace) for(auto& row:trace->candidates) if(row.target==c.target) {
        row.rejection=rejection;row.distinct_corners=c.distinct_corners;break;
      }
      continue;
    }
    ++admitted;
    if(refit) c.seed_method="corner_consensus";
    else c.transform=original;
    result.push_back(std::move(c));
  }
  return result;
}

}

std::vector<BtcCandidate> scheduleBtcSeeds(std::vector<BtcCandidate> strong,std::vector<BtcCandidate> weak,
    int budget,bool refit,BtcSearchTrace* trace) {
  return scheduleSeeds(std::move(strong),std::move(weak),budget,refit,trace,{});
}

bool BtcDescManager::RefineCandidate(int source,BtcCandidate& c) {
  auto sp=plane_cloud_vec_.at(source),tp=plane_cloud_vec_.at(c.target);
  c.icp_passes=0;
  for(int pass=0;pass<3;++pass) {
    ++c.icp_passes;
    if(!PlaneGeomrtricIcp(sp,tp,c.transform)) return false;
  }
  return !c.weak || plane_geometric_verify(sp,tp,c.transform)>config_setting_.icp_threshold_;
}

bool BtcDescManager::PrepareDenseSeed(int source, BtcCandidate& candidate) {
  const auto seed = candidate.transform;
  if (RefineCandidate(source, candidate)) return true;
  if (candidate.seed_method != "corner_consensus") return false;

  // Sparse patches may reject or move an otherwise observable corner fit.
  // Only the independent dense registration can verify this original seed.
  candidate.transform = seed;
  candidate.seed_method = "corner_consensus_dense_fallback";
  return true;
}

bool BtcDescManager::MatchFrame(const std::vector<BTC>& descriptors, int target, double& score,
    std::pair<Eigen::Vector3d,Eigen::Matrix3d>& transform,
    std::vector<std::pair<BTC,BTC>>& matched) {
  score=0.; matched.clear();
  transform={Eigen::Vector3d::Zero(),Eigen::Matrix3d::Identity()};
  if (descriptors.empty() || target<0 || target>=descriptors.front().frame_number_) return false;
  std::vector<BTCMatchList> candidates;
  candidate_selector(descriptors,candidates,nullptr,target);
  if (candidates.empty()) return false;
  candidate_verify(candidates.front(),score,transform,matched,4);
  return score>config_setting_.icp_threshold_;
}

namespace {
BTC_LOC triangleCell(const Eigen::Vector3d& edges) {
  if (!edges.allFinite() || edges.cwiseAbs().maxCoeff()>=std::ldexp(1.,63))
    throw std::invalid_argument("Triangle edges exceed the BTC cell index range");
  return BTC_LOC(std::llround(edges.x()),std::llround(edges.y()),std::llround(edges.z()));
}
}

void BtcDescManager::AddBtcDescs(const std::vector<BTC> &descriptors) {
  std::vector<BTC_LOC> keys;
  keys.reserve(descriptors.size());
  for (const auto& d:descriptors) keys.push_back(triangleCell(d.triangle_));
  for (size_t i=0;i<descriptors.size();++i) data_base_[keys[i]].push_back(descriptors[i]);
}

bool BtcDescManager::PlaneGeomrtricIcp(
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &source_cloud,
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &target_cloud,
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> &transform) {
  if (!source_cloud || !target_cloud || source_cloud->empty() || target_cloud->empty()) return false;
  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(
      new pcl::KdTreeFLANN<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(
      new pcl::PointCloud<pcl::PointXYZ>);
  for (size_t i = 0; i < target_cloud->size(); i++) {
    pcl::PointXYZ pi;
    pi.x = target_cloud->points[i].x;
    pi.y = target_cloud->points[i].y;
    pi.z = target_cloud->points[i].z;
    input_cloud->push_back(pi);
  }
  kd_tree->setInputCloud(input_cloud);
  ceres::Manifold *quaternion_manifold = new ceres::EigenQuaternionManifold;
  ceres::Problem problem;
  ceres::LossFunction *loss_function = nullptr;
  Eigen::Matrix3d rot = transform.second;
  Eigen::Quaterniond q(rot);
  Eigen::Vector3d t = transform.first;
  double para_q[4] = {q.x(), q.y(), q.z(), q.w()};
  double para_t[3] = {t(0), t(1), t(2)};
  problem.AddParameterBlock(para_q, 4, quaternion_manifold);
  problem.AddParameterBlock(para_t, 3);
  Eigen::Map<Eigen::Quaterniond> q_last_curr(para_q);
  Eigen::Map<Eigen::Vector3d> t_last_curr(para_t);
  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  int useful_match = 0;
  for (size_t i = 0; i < source_cloud->size(); i++) {
    pcl::PointXYZINormal searchPoint = source_cloud->points[i];
    Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
    pi = rot * pi + t;
    pcl::PointXYZ use_search_point;
    use_search_point.x = pi[0];
    use_search_point.y = pi[1];
    use_search_point.z = pi[2];
    Eigen::Vector3d ni(searchPoint.normal_x, searchPoint.normal_y,
                       searchPoint.normal_z);
    ni = rot * ni;
    if (kd_tree->nearestKSearch(use_search_point, 1, pointIdxNKNSearch,
                                pointNKNSquaredDistance) > 0) {
      pcl::PointXYZINormal nearstPoint =
          target_cloud->points[pointIdxNKNSearch[0]];
      Eigen::Vector3d tpi(nearstPoint.x, nearstPoint.y, nearstPoint.z);
      Eigen::Vector3d tni(nearstPoint.normal_x, nearstPoint.normal_y,
                          nearstPoint.normal_z);
      Eigen::Vector3d normal_inc = ni - tni;
      Eigen::Vector3d normal_add = ni + tni;

      double point_to_plane = fabs(tni.transpose() * (pi - tpi));
      if ((normal_inc.norm() < config_setting_.normal_threshold_ ||
           normal_add.norm() < config_setting_.normal_threshold_) &&
          point_to_plane < config_setting_.dis_threshold_ &&
          pointNKNSquaredDistance[0] < kPlaneCorrespondenceRadius*kPlaneCorrespondenceRadius) {
        useful_match++;
        ceres::CostFunction *cost_function;
        Eigen::Vector3d curr_point(source_cloud->points[i].x,
                                   source_cloud->points[i].y,
                                   source_cloud->points[i].z);
        Eigen::Vector3d curr_normal(source_cloud->points[i].normal_x,
                                    source_cloud->points[i].normal_y,
                                    source_cloud->points[i].normal_z);

        cost_function = PlaneSolver::Create(curr_point, curr_normal, tpi, tni);
        problem.AddResidualBlock(cost_function, loss_function, para_q, para_t);
      }
    }
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.max_num_iterations = 100;
  options.minimizer_progress_to_stdout = false;
  if (useful_match < 6) return false;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) return false;
  Eigen::Quaterniond q_opt(para_q[3], para_q[0], para_q[1], para_q[2]);
  rot = q_opt.toRotationMatrix();
  t << t_last_curr(0), t_last_curr(1), t_last_curr(2);
  transform.first = t;
  transform.second = rot;
  return rot.allFinite() && t.allFinite();
}

void BtcDescManager::init_voxel_map(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &input_cloud,
    VoxelMap &voxel_map) {
  uint plsize = input_cloud->size();
  for (uint i = 0; i < plsize; i++) {
    Eigen::Vector3d p_c(input_cloud->points[i].x, input_cloud->points[i].y,
                        input_cloud->points[i].z);
    const double leaf = config_setting_.voxel_size_;
    const VOXEL_LOC key(voxelIndex(p_c.x(), leaf), voxelIndex(p_c.y(), leaf), voxelIndex(p_c.z(), leaf));
    voxel_map.try_emplace(key, config_setting_).first->second.voxel_points_.push_back(p_c);
  }
  for (auto& entry : voxel_map) entry.second.init_octo_tree();
}

void BtcDescManager::get_plane(
    const VoxelMap &voxel_map,
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr &plane_cloud) {
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++) {
    if (iter->second.plane_ptr_->is_plane_) {
      pcl::PointXYZINormal pi;
      pi.x = iter->second.plane_ptr_->center_[0];
      pi.y = iter->second.plane_ptr_->center_[1];
      pi.z = iter->second.plane_ptr_->center_[2];
      pi.normal_x = iter->second.plane_ptr_->normal_[0];
      pi.normal_y = iter->second.plane_ptr_->normal_[1];
      pi.normal_z = iter->second.plane_ptr_->normal_[2];
      plane_cloud->push_back(pi);
    }
  }
}

void BtcDescManager::get_project_plane(
    VoxelMap &voxel_map,
    std::vector<std::shared_ptr<Plane>> &project_plane_list) {
  std::vector<std::shared_ptr<Plane>> origin_list;
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++) {
    if (iter->second.plane_ptr_->is_plane_) {
      origin_list.push_back(iter->second.plane_ptr_);
    }
  }
  for (size_t i = 0; i < origin_list.size(); i++) origin_list[i]->id_ = 0;
  if (origin_list.size() < 2) {
    project_plane_list = origin_list;
    return;
  }
  int current_id = 1;
  for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--) {
    for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++) {
      Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
      Eigen::Vector3d normal_add = (*iter)->normal_ + (*iter2)->normal_;
      double dis1 =
          fabs((*iter)->normal_(0) * (*iter2)->center_(0) +
               (*iter)->normal_(1) * (*iter2)->center_(1) +
               (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
      double dis2 =
          fabs((*iter2)->normal_(0) * (*iter)->center_(0) +
               (*iter2)->normal_(1) * (*iter)->center_(1) +
               (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
      if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
          normal_add.norm() < config_setting_.plane_merge_normal_thre_)
        if (dis1 < config_setting_.plane_merge_dis_thre_ &&
            dis2 < config_setting_.plane_merge_dis_thre_) {
          if ((*iter)->id_ == 0 && (*iter2)->id_ == 0) {
            (*iter)->id_ = current_id;
            (*iter2)->id_ = current_id;
            current_id++;
          } else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
            (*iter)->id_ = (*iter2)->id_;
          else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
            (*iter2)->id_ = (*iter)->id_;
        }
    }
  }
  std::vector<std::shared_ptr<Plane>> merge_list;
  std::vector<int> merge_flag;

  for (size_t i = 0; i < origin_list.size(); i++) {
    auto it =
        std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
    if (it != merge_flag.end()) continue;
    if (origin_list[i]->id_ == 0) {
      continue;
    }
    std::shared_ptr<Plane> merge_plane(new Plane);
    (*merge_plane) = (*origin_list[i]);
    bool is_merge = false;
    for (size_t j = 0; j < origin_list.size(); j++) {
      if (i == j) continue;
      if (origin_list[j]->id_ == origin_list[i]->id_) {
        is_merge = true;
        Eigen::Matrix3d P_PT1 =
            (merge_plane->covariance_ +
             merge_plane->center_ * merge_plane->center_.transpose()) *
            merge_plane->points_size_;
        Eigen::Matrix3d P_PT2 =
            (origin_list[j]->covariance_ +
             origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
            origin_list[j]->points_size_;
        Eigen::Vector3d merge_center =
            (merge_plane->center_ * merge_plane->points_size_ +
             origin_list[j]->center_ * origin_list[j]->points_size_) /
            (merge_plane->points_size_ + origin_list[j]->points_size_);
        Eigen::Matrix3d merge_covariance =
            (P_PT1 + P_PT2) /
                (merge_plane->points_size_ + origin_list[j]->points_size_) -
            merge_center * merge_center.transpose();
        merge_plane->covariance_ = merge_covariance;
        merge_plane->center_ = merge_center;
        merge_plane->points_size_ =
            merge_plane->points_size_ + origin_list[j]->points_size_;
        merge_plane->sub_plane_num_++;
        // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
        //   merge_plane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
        // }
        Eigen::EigenSolver<Eigen::Matrix3d> es(merge_plane->covariance_);
        Eigen::Matrix3cd evecs = es.eigenvectors();
        Eigen::Vector3cd evals = es.eigenvalues();
        Eigen::Vector3d evalsReal;
        evalsReal = evals.real();
        Eigen::Matrix3f::Index evalsMin, evalsMax;
        evalsReal.rowwise().sum().minCoeff(&evalsMin);
        evalsReal.rowwise().sum().maxCoeff(&evalsMax);
        Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
        merge_plane->normal_ << evecs.real()(0, evalsMin),
            evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
        merge_plane->radius_ = sqrt(evalsReal(evalsMax));
        merge_plane->d_ = -(merge_plane->normal_(0) * merge_plane->center_(0) +
                            merge_plane->normal_(1) * merge_plane->center_(1) +
                            merge_plane->normal_(2) * merge_plane->center_(2));
        merge_plane->p_center_.x = merge_plane->center_(0);
        merge_plane->p_center_.y = merge_plane->center_(1);
        merge_plane->p_center_.z = merge_plane->center_(2);
        merge_plane->p_center_.normal_x = merge_plane->normal_(0);
        merge_plane->p_center_.normal_y = merge_plane->normal_(1);
        merge_plane->p_center_.normal_z = merge_plane->normal_(2);
      }
    }
    if (is_merge) {
      merge_flag.push_back(merge_plane->id_);
      merge_list.push_back(merge_plane);
    }
  }
  project_plane_list = merge_list;
}

void BtcDescManager::merge_plane(
    std::vector<std::shared_ptr<Plane>> &origin_list,
    std::vector<std::shared_ptr<Plane>> &merge_plane_list) {
  if (origin_list.size() <= 1) {
    merge_plane_list = origin_list;
    return;
  }
  for (size_t i = 0; i < origin_list.size(); i++) origin_list[i]->id_ = 0;
  int current_id = 1;
  for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--) {
    for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++) {
      Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
      Eigen::Vector3d normal_add = (*iter)->normal_ + (*iter2)->normal_;
      double dis1 =
          fabs((*iter)->normal_(0) * (*iter2)->center_(0) +
               (*iter)->normal_(1) * (*iter2)->center_(1) +
               (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
      double dis2 =
          fabs((*iter2)->normal_(0) * (*iter)->center_(0) +
               (*iter2)->normal_(1) * (*iter)->center_(1) +
               (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
      if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
          normal_add.norm() < config_setting_.plane_merge_normal_thre_)
        if (dis1 < config_setting_.plane_merge_dis_thre_ &&
            dis2 < config_setting_.plane_merge_dis_thre_) {
          if ((*iter)->id_ == 0 && (*iter2)->id_ == 0) {
            (*iter)->id_ = current_id;
            (*iter2)->id_ = current_id;
            current_id++;
          } else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
            (*iter)->id_ = (*iter2)->id_;
          else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
            (*iter2)->id_ = (*iter)->id_;
        }
    }
  }
  std::vector<int> merge_flag;

  for (size_t i = 0; i < origin_list.size(); i++) {
    auto it =
        std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
    if (it != merge_flag.end()) continue;
    if (origin_list[i]->id_ == 0) {
      merge_plane_list.push_back(origin_list[i]);
      continue;
    }
    std::shared_ptr<Plane> merge_plane(new Plane);
    (*merge_plane) = (*origin_list[i]);
    bool is_merge = false;
    for (size_t j = 0; j < origin_list.size(); j++) {
      if (i == j) continue;
      if (origin_list[j]->id_ == origin_list[i]->id_) {
        is_merge = true;
        Eigen::Matrix3d P_PT1 =
            (merge_plane->covariance_ +
             merge_plane->center_ * merge_plane->center_.transpose()) *
            merge_plane->points_size_;
        Eigen::Matrix3d P_PT2 =
            (origin_list[j]->covariance_ +
             origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
            origin_list[j]->points_size_;
        Eigen::Vector3d merge_center =
            (merge_plane->center_ * merge_plane->points_size_ +
             origin_list[j]->center_ * origin_list[j]->points_size_) /
            (merge_plane->points_size_ + origin_list[j]->points_size_);
        Eigen::Matrix3d merge_covariance =
            (P_PT1 + P_PT2) /
                (merge_plane->points_size_ + origin_list[j]->points_size_) -
            merge_center * merge_center.transpose();
        merge_plane->covariance_ = merge_covariance;
        merge_plane->center_ = merge_center;
        merge_plane->points_size_ =
            merge_plane->points_size_ + origin_list[j]->points_size_;
        merge_plane->sub_plane_num_ += origin_list[j]->sub_plane_num_;
        // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
        //   merge_plane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
        // }
        Eigen::EigenSolver<Eigen::Matrix3d> es(merge_plane->covariance_);
        Eigen::Matrix3cd evecs = es.eigenvectors();
        Eigen::Vector3cd evals = es.eigenvalues();
        Eigen::Vector3d evalsReal;
        evalsReal = evals.real();
        Eigen::Matrix3f::Index evalsMin, evalsMax;
        evalsReal.rowwise().sum().minCoeff(&evalsMin);
        evalsReal.rowwise().sum().maxCoeff(&evalsMax);
        Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
        merge_plane->normal_ << evecs.real()(0, evalsMin),
            evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
        merge_plane->radius_ = sqrt(evalsReal(evalsMax));
        merge_plane->d_ = -(merge_plane->normal_(0) * merge_plane->center_(0) +
                            merge_plane->normal_(1) * merge_plane->center_(1) +
                            merge_plane->normal_(2) * merge_plane->center_(2));
        merge_plane->p_center_.x = merge_plane->center_(0);
        merge_plane->p_center_.y = merge_plane->center_(1);
        merge_plane->p_center_.z = merge_plane->center_(2);
        merge_plane->p_center_.normal_x = merge_plane->normal_(0);
        merge_plane->p_center_.normal_y = merge_plane->normal_(1);
        merge_plane->p_center_.normal_z = merge_plane->normal_(2);
      }
    }
    if (is_merge) {
      merge_flag.push_back(merge_plane->id_);
      merge_plane_list.push_back(merge_plane);
    }
  }
}

void BtcDescManager::binary_extractor(
    const std::vector<std::shared_ptr<Plane>> proj_plane_list,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &input_cloud,
    std::vector<BinaryDescriptor> &binary_descriptor_list) {
  binary_descriptor_list.clear();
  std::vector<BinaryDescriptor> temp_binary_list;
  std::vector<Eigen::Vector3d> selected_normals;
  int useful_proj_num = 0;
  for (int i = 0; i < proj_plane_list.size(); i++) {
    std::vector<BinaryDescriptor> prepare_binary_list;
    Eigen::Vector3d proj_center = proj_plane_list[i]->center_;
    Eigen::Vector3d proj_normal = proj_plane_list[i]->normal_;
    if (proj_normal.z() < 0) {
      proj_normal = -proj_normal;
    }
    const bool duplicate_direction=std::any_of(selected_normals.begin(),selected_normals.end(),
        [&](const Eigen::Vector3d& normal) {
          return (proj_normal-normal).norm()<0.3 || (proj_normal+normal).norm()<0.3;
        });
    if (!duplicate_direction) {
      selected_normals.push_back(proj_normal);
      if (print_debug_info_) std::cout << "[Description] reference plane normal:"
                << proj_normal.transpose()
                << ", center:" << proj_center.transpose() << std::endl;
      useful_proj_num++;
      extract_binary(proj_center, proj_normal, input_cloud,
                     prepare_binary_list);
      for (auto bi : prepare_binary_list) {
        temp_binary_list.push_back(bi);
      }
      if (useful_proj_num == config_setting_.proj_plane_num_) {
        break;
      }
    }
  }
  non_maxi_suppression(temp_binary_list);
  if (config_setting_.useful_corner_num_ > temp_binary_list.size()) {
    binary_descriptor_list = temp_binary_list;
  } else {
    std::sort(temp_binary_list.begin(), temp_binary_list.end(),
              binary_greater_sort);
    for (size_t i = 0; i < config_setting_.useful_corner_num_; i++) {
      binary_descriptor_list.push_back(temp_binary_list[i]);
    }
  }
  return;
}

void btc_detail::extractBinary(
    const ConfigSetting &config,
    const Eigen::Vector3d &project_center,
    const Eigen::Vector3d &project_normal,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &input_cloud,
    std::vector<BinaryDescriptor> &binary_list) {
  binary_list.clear();
  const auto bins = descriptorBins(config);
  if (!input_cloud || input_cloud->empty()) return;
  double binary_min_dis = config.summary_min_thre_;
  double resolution = config.proj_image_resolution_;
  bool line_filter_enable = config.line_filter_enable_;
  const auto frame = PlaneFrame::make(project_center,project_normal);
  if (!frame) return;  // 退化平面只返回空结果，不生成NaN关键点。
  std::vector<Eigen::Vector2d> point_list_2d;
  std::vector<double> dis_list_2d;
  for (const auto &point : *input_cloud) {
    Eigen::Vector2d coordinate;
    double distance;
    if (!frame->project(point.getVector3fMap().cast<double>(),coordinate,distance) ||
        !bins.index(distance)) continue;
    point_list_2d.push_back(coordinate);
    dis_list_2d.push_back(distance);
  }
  if (point_list_2d.size() <= 5) return;
  // 极值从有效样本初始化，不用固定哨兵扩大栅格范围。
  double min_x = point_list_2d.front().x(), max_x = min_x;
  double min_y = point_list_2d.front().y(), max_y = min_y;
  for (auto pi : point_list_2d) {
    if (pi[0] < min_x) {
      min_x = pi[0];
    }
    if (pi[0] > max_x) {
      max_x = pi[0];
    }
    if (pi[1] < min_y) {
      min_y = pi[1];
    }
    if (pi[1] > max_y) {
      max_y = pi[1];
    }
  }
  const GridShape shape(min_x,max_x,min_y,max_y,resolution);
  const int segmen_base_num = 5;
  const int x_axis_len = shape.rows, y_axis_len = shape.cols;
  const int x_segment_num = shape.row_segments, y_segment_num = shape.col_segments;
  // 局部RAII容器在校验失败或异常退出时自动释放，不改变栅格统计含义。
  std::vector<std::vector<std::vector<double>>> dis_container(x_axis_len,
      std::vector<std::vector<double>>(y_axis_len));
  std::vector<std::vector<BinaryDescriptor>> binary_container(x_axis_len,
      std::vector<BinaryDescriptor>(y_axis_len));
  std::vector<std::vector<double>> img_count(x_axis_len,std::vector<double>(y_axis_len,0));
  auto dis_array = img_count, mean_x_list = img_count, mean_y_list = img_count;
  for (size_t i = 0; i < point_list_2d.size(); i++) {
    const auto cell = shape.index(point_list_2d[i]);
    if (!cell) continue;  // 非法投影不参与栅格累计，不能截断到边缘单元。
    const int x_index = cell->first, y_index = cell->second;
    mean_x_list[x_index][y_index] += point_list_2d[i][0];
    mean_y_list[x_index][y_index] += point_list_2d[i][1];
    img_count[x_index][y_index]++;
    dis_container[x_index][y_index].push_back(dis_list_2d[i]);
  }

  for (int x = 0; x < x_axis_len; x++) {
    for (int y = 0; y < y_axis_len; y++) {
      // calc segment dis array
      if (img_count[x][y] > 0) {
        const size_t cut_num = bins.size();
        std::vector<bool> occup_list(cut_num, false);
        std::vector<double> cnt_list(cut_num, 0.0);
        BinaryDescriptor single_binary;
        // 单元统计尚无关键点位置；峰值输出时才写入真实重建位置。
        single_binary.location_.setZero();
        for (double distance : dis_container[x][y]) {
          const auto index = bins.index(distance);
          if (!index) throw std::logic_error("BTC accepted distance left its interval");
          cnt_list.at(*index)++;
        }
        double segmnt_dis = 0;
        for (size_t i = 0; i < cut_num; i++) {
          if (cnt_list[i] >= 1) {
            segmnt_dis++;
            occup_list[i] = true;
          }
        }
        dis_array[x][y] = segmnt_dis;
        single_binary.occupy_array_ = occup_list;
        single_binary.summary_ = static_cast<unsigned char>(segmnt_dis);
        binary_container[x][y] = single_binary;
      }
    }
  }

  // filter by distance
  std::vector<double> max_dis_list;
  std::vector<int> max_dis_x_index_list;
  std::vector<int> max_dis_y_index_list;

  for (int x_segment_index = 0; x_segment_index < x_segment_num;
       x_segment_index++) {
    for (int y_segment_index = 0; y_segment_index < y_segment_num;
         y_segment_index++) {
      double max_dis = 0;
      int max_dis_x_index = -10;
      int max_dis_y_index = -10;
      for (int x_index = x_segment_index * segmen_base_num;
           x_index < std::min((x_segment_index + 1) * segmen_base_num,x_axis_len); x_index++) {
        for (int y_index = y_segment_index * segmen_base_num;
             y_index < std::min((y_segment_index + 1) * segmen_base_num,y_axis_len); y_index++) {
          if (dis_array[x_index][y_index] > max_dis) {
            max_dis = dis_array[x_index][y_index];
            max_dis_x_index = x_index;
            max_dis_y_index = y_index;
          }
        }
      }
      if (max_dis >= binary_min_dis && max_dis_x_index >= 0 && max_dis_y_index >= 0 &&
          img_count[max_dis_x_index][max_dis_y_index] > 0) {
        max_dis_list.push_back(max_dis);
        max_dis_x_index_list.push_back(max_dis_x_index);
        max_dis_y_index_list.push_back(max_dis_y_index);
      }
    }
  }
  // calc line or not
  std::vector<Eigen::Vector2i> direction_list;
  Eigen::Vector2i d(0, 1);
  direction_list.push_back(d);
  d << 1, 0;
  direction_list.push_back(d);
  d << 1, 1;
  direction_list.push_back(d);
  d << 1, -1;
  direction_list.push_back(d);
  for (size_t i = 0; i < max_dis_list.size(); i++) {
    Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
    if (line_filter_enable && (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 ||
        p[1] >= y_axis_len - 1)) {
      continue;
    }
    bool is_add = true;

    if (line_filter_enable) {
      for (int j = 0; j < 4; j++) {
        Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
        if (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 ||
            p[1] >= y_axis_len - 1) {
          continue;
        }
        Eigen::Vector2i p1 = p + direction_list[j];
        Eigen::Vector2i p2 = p - direction_list[j];
        double threshold = dis_array[p[0]][p[1]] - 3;
        if (dis_array[p1[0]][p1[1]] >= threshold) {
          if (dis_array[p2[0]][p2[1]] >= 0.5 * dis_array[p[0]][p[1]]) {
            is_add = false;
          }
        }
        if (dis_array[p2[0]][p2[1]] >= threshold) {
          if (dis_array[p1[0]][p1[1]] >= 0.5 * dis_array[p[0]][p[1]]) {
            is_add = false;
          }
        }
        if (dis_array[p1[0]][p1[1]] >= threshold) {
          if (dis_array[p2[0]][p2[1]] >= threshold) {
            is_add = false;
          }
        }
        if (dis_array[p2[0]][p2[1]] >= threshold) {
          if (dis_array[p1[0]][p1[1]] >= threshold) {
            is_add = false;
          }
        }
      }
    }
    if (is_add) {
      double px =
          mean_x_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
          img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      double py =
          mean_y_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
          img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      const Eigen::Vector3d coord = frame->reconstruct(Eigen::Vector2d(px,py));
      if (!coord.allFinite()) continue;
      BinaryDescriptor single_binary =
          binary_container[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      single_binary.location_ = coord;
      binary_list.push_back(single_binary);
    }
  }
}

// 公共类的方法签名保持原样，只委托给可直接验证的内部实现。
void BtcDescManager::extract_binary(
    const Eigen::Vector3d &project_center, const Eigen::Vector3d &project_normal,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr &input_cloud,
    std::vector<BinaryDescriptor> &binary_list) {
  btc_detail::extractBinary(config_setting_, project_center, project_normal, input_cloud, binary_list);
}

void BtcDescManager::non_maxi_suppression(
    std::vector<BinaryDescriptor> &binary_list) {
  if(binary_list.empty()) return;
  pcl::PointCloud<pcl::PointXYZ>::Ptr prepare_key_cloud(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::KdTreeFLANN<pcl::PointXYZ> kd_tree;
  std::vector<int> pre_count_list;
  std::vector<bool> is_add_list;
  for (auto var : binary_list) {
    pcl::PointXYZ pi;
    pi.x = var.location_[0];
    pi.y = var.location_[1];
    pi.z = var.location_[2];
    prepare_key_cloud->push_back(pi);
    pre_count_list.push_back(var.summary_);
    is_add_list.push_back(true);
  }
  kd_tree.setInputCloud(prepare_key_cloud);
  std::vector<int> pointIdxRadiusSearch;
  std::vector<float> pointRadiusSquaredDistance;
  double radius = config_setting_.non_max_suppression_radius_;
  for (size_t i = 0; i < prepare_key_cloud->size(); i++) {
    pcl::PointXYZ searchPoint = prepare_key_cloud->points[i];
    if (kd_tree.radiusSearch(searchPoint, radius, pointIdxRadiusSearch,
                             pointRadiusSquaredDistance) > 0) {
      Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
      for (size_t j = 0; j < pointIdxRadiusSearch.size(); ++j) {
        Eigen::Vector3d pj(
            prepare_key_cloud->points[pointIdxRadiusSearch[j]].x,
            prepare_key_cloud->points[pointIdxRadiusSearch[j]].y,
            prepare_key_cloud->points[pointIdxRadiusSearch[j]].z);
        if (pointIdxRadiusSearch[j] == i) {
          continue;
        }
        const size_t neighbor=pointIdxRadiusSearch[j];
        // Equal peaks need one representative; suppressing both erases whole
        // repeated occupancy ridges, including duplicate projection peaks.
        if (pre_count_list[i] < pre_count_list[neighbor] ||
            (pre_count_list[i] == pre_count_list[neighbor] && neighbor<i)) {
          is_add_list[i] = false;
        }
      }
    }
  }
  std::vector<BinaryDescriptor> pass_binary_list;
  for (size_t i = 0; i < is_add_list.size(); i++) {
    if (is_add_list[i]) {
      pass_binary_list.push_back(binary_list[i]);
    }
  }
  binary_list.clear();
  for (auto var : pass_binary_list) {
    binary_list.push_back(var);
  }
  return;
}

void BtcDescManager::generate_btc(
    const std::vector<BinaryDescriptor> &binary_list, const int &frame_id,
    std::vector<BTC> &btc_list) {
  double scale = 1.0 / config_setting_.std_side_resolution_;
  std::unordered_map<VOXEL_LOC, bool> feat_map;
  pcl::PointCloud<pcl::PointXYZ> key_cloud;
  for (auto var : binary_list) {
    pcl::PointXYZ pi;
    pi.x = var.location_[0];
    pi.y = var.location_[1];
    pi.z = var.location_[2];
    key_cloud.push_back(pi);
  }
  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(
      new pcl::KdTreeFLANN<pcl::PointXYZ>);
  if (key_cloud.empty()) return;
  kd_tree->setInputCloud(key_cloud.makeShared());
  int K = std::min<int>(config_setting_.descriptor_near_num_, key_cloud.size());
  if (K < 3) return;
  std::vector<int> pointIdxNKNSearch(K);
  std::vector<float> pointNKNSquaredDistance(K);
  for (size_t i = 0; i < key_cloud.size(); i++) {
    pcl::PointXYZ searchPoint = key_cloud.points[i];
    if (kd_tree->nearestKSearch(searchPoint, K, pointIdxNKNSearch,
                                pointNKNSquaredDistance) > 0) {
      for (int m = 1; m < K - 1; m++) {
        for (int n = m + 1; n < K; n++) {
          pcl::PointXYZ p1 = searchPoint;
          pcl::PointXYZ p2 = key_cloud.points[pointIdxNKNSearch[m]];
          pcl::PointXYZ p3 = key_cloud.points[pointIdxNKNSearch[n]];
          double a = sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2) +
                          pow(p1.z - p2.z, 2));
          double b = sqrt(pow(p1.x - p3.x, 2) + pow(p1.y - p3.y, 2) +
                          pow(p1.z - p3.z, 2));
          double c = sqrt(pow(p3.x - p2.x, 2) + pow(p3.y - p2.y, 2) +
                          pow(p3.z - p2.z, 2));
          if (a > config_setting_.descriptor_max_len_ ||
              b > config_setting_.descriptor_max_len_ ||
              c > config_setting_.descriptor_max_len_ ||
              a < config_setting_.descriptor_min_len_ ||
              b < config_setting_.descriptor_min_len_ ||
              c < config_setting_.descriptor_min_len_) {
            continue;
          }
          double temp;
          Eigen::Vector3d A, B, C;
          Eigen::Vector3i l1, l2, l3;
          Eigen::Vector3i l_temp;
          l1 << 1, 2, 0;
          l2 << 1, 0, 3;
          l3 << 0, 2, 3;
          if (a > b) {
            temp = a;
            a = b;
            b = temp;
            l_temp = l1;
            l1 = l2;
            l2 = l_temp;
          }
          if (b > c) {
            temp = b;
            b = c;
            c = temp;
            l_temp = l2;
            l2 = l3;
            l3 = l_temp;
          }
          if (a > b) {
            temp = a;
            a = b;
            b = temp;
            l_temp = l1;
            l1 = l2;
            l2 = l_temp;
          }
          if (fabs(c - (a + b)) < 0.2) {
            continue;
          }

          pcl::PointXYZ d_p;
          d_p.x = a * 1000;
          d_p.y = b * 1000;
          d_p.z = c * 1000;
          VOXEL_LOC position((int64_t)d_p.x, (int64_t)d_p.y, (int64_t)d_p.z);
          auto iter = feat_map.find(position);
          BinaryDescriptor binary_A;
          BinaryDescriptor binary_B;
          BinaryDescriptor binary_C;
          if (iter == feat_map.end()) {
            if (l1[0] == l2[0]) {
              A << p1.x, p1.y, p1.z;
              binary_A = binary_list[i];
            } else if (l1[1] == l2[1]) {
              A << p2.x, p2.y, p2.z;
              binary_A = binary_list[pointIdxNKNSearch[m]];
            } else {
              A << p3.x, p3.y, p3.z;
              binary_A = binary_list[pointIdxNKNSearch[n]];
            }
            if (l1[0] == l3[0]) {
              B << p1.x, p1.y, p1.z;
              binary_B = binary_list[i];
            } else if (l1[1] == l3[1]) {
              B << p2.x, p2.y, p2.z;
              binary_B = binary_list[pointIdxNKNSearch[m]];
            } else {
              B << p3.x, p3.y, p3.z;
              binary_B = binary_list[pointIdxNKNSearch[n]];
            }
            if (l2[0] == l3[0]) {
              C << p1.x, p1.y, p1.z;
              binary_C = binary_list[i];
            } else if (l2[1] == l3[1]) {
              C << p2.x, p2.y, p2.z;
              binary_C = binary_list[pointIdxNKNSearch[m]];
            } else {
              C << p3.x, p3.y, p3.z;
              binary_C = binary_list[pointIdxNKNSearch[n]];
            }
            BTC single_descriptor;
            single_descriptor.binary_A_ = binary_A;
            single_descriptor.binary_B_ = binary_B;
            single_descriptor.binary_C_ = binary_C;
            single_descriptor.center_ = (A + B + C) / 3;
            single_descriptor.triangle_ << scale * a, scale * b, scale * c;
            // 二值角点没有法向数据；保留停用角度的定义值，不伪造法向量。
            single_descriptor.frame_number_ = frame_id;
            // single_descriptor.score_frame_.push_back(frame_number);
            Eigen::Matrix3d triangle_positon;
            triangle_positon.block<3, 1>(0, 0) = A;
            triangle_positon.block<3, 1>(0, 1) = B;
            triangle_positon.block<3, 1>(0, 2) = C;
            // single_descriptor.position_list_.push_back(triangle_positon);
            // single_descriptor.triangle_scale_ = scale;
            feat_map[position] = true;
            btc_list.push_back(single_descriptor);
          }
        }
      }
    }
  }
}

template<class Eligible, class Hit>
void BtcDescManager::visitMatches(const BTC& query, Eligible eligible, Hit hit) const {
  (void)triangleCell(query.triangle_);
  const double radius = query.triangle_.norm() * config_setting_.rough_dis_threshold_;
  if (!(radius > 0) || !std::isfinite(radius)) return;
  auto visit = [&](const BTC_LOC& key, const std::vector<BTC>& bucket) {
    const Eigen::Vector3d center(key.x,key.y,key.z);
    const auto gap = ((query.triangle_-center).cwiseAbs().array()-.5).max(0.);
    if (gap.matrix().squaredNorm() > radius*radius) return;
    for (const auto& historic : bucket) {
      if (!eligible(historic.frame_number_)) continue;
      if ((query.triangle_-historic.triangle_).norm()>=radius) continue;
      const double similarity=(binary_similarity(query.binary_A_,historic.binary_A_)+
                               binary_similarity(query.binary_B_,historic.binary_B_)+
                               binary_similarity(query.binary_C_,historic.binary_C_))/3.;
      if (similarity>config_setting_.similarity_threshold_) hit(historic,similarity);
    }
  };
  // Very fine resolutions can span millions of empty cells. Visit occupied
  // cells in the same lexicographic order as the dense-box traversal.
  const double width=2.*radius+2.;
  if (width*width*width>std::max<double>(64.,data_base_.size()) ||
      query.triangle_.cwiseAbs().maxCoeff()+radius>=std::ldexp(1.,63)) {
    std::vector<const decltype(data_base_)::value_type*> occupied;
    for (const auto& row:data_base_) {
      const Eigen::Vector3d center(row.first.x,row.first.y,row.first.z);
      if ((query.triangle_-center).cwiseAbs().maxCoeff()<=radius+.5) occupied.push_back(&row);
    }
    std::sort(occupied.begin(),occupied.end(),[](const auto* a,const auto* b){
      return std::tie(a->first.x,a->first.y,a->first.z)<std::tie(b->first.x,b->first.y,b->first.z);
    });
    for (const auto* row:occupied) visit(row->first,row->second);
    return;
  }
  const BTC_LOC lo = triangleCell(query.triangle_.array() - radius);
  const BTC_LOC hi = triangleCell(query.triangle_.array() + radius);
  for (auto x=lo.x;x<=hi.x;++x)
    for (auto y=lo.y;y<=hi.y;++y)
      for (auto z=lo.z;z<=hi.z;++z) {
        const auto bucket=data_base_.find(BTC_LOC(x,y,z));
        if (bucket!=data_base_.end()) visit(bucket->first,bucket->second);
      }
}

std::vector<double> BtcDescManager::placeVotes(const std::vector<BTC>& query, size_t places) const {
  std::vector<double> votes(places), best(places);
  std::vector<int> touched;
  const auto eligible = [places](int id) { return id>=0 && size_t(id)<places; };
  for (const auto& triangle : query) {
    // Repetitive patterns can yield many nearly identical historical triangles.
    // A query triangle votes at most once for a given place.
    visitMatches(triangle, eligible, [&](const BTC& historical, double similarity) {
      const int id = historical.frame_number_;
      if (best[id]==0.) touched.push_back(id);
      best[id] = std::max(best[id], similarity);
    });
    for (const int id : touched) {
      votes[id] += best[id];
      best[id] = 0.;
    }
    touched.clear();
  }
  return votes;
}

void BtcDescManager::candidate_selector(
    const std::vector<BTC> &current_STD_list,
    std::vector<BTCMatchList> &candidate_matcher_vec, BtcSearchTrace *trace, int only_target) {
  if (current_STD_list.empty()) return;
  const int frame = current_STD_list.front().frame_number_;
  using Pair = std::pair<const BTC*,const BTC*>;
  std::vector<std::vector<Pair>> matches(plane_cloud_vec_.size());
  for (const auto& query : current_STD_list) {
    if (query.frame_number_ != frame || frame < 0 || static_cast<size_t>(frame) >= matches.size())
      throw std::invalid_argument("BTC query descriptors require one generated source frame");
    const auto eligible = [&](int id) {
      if (id<0 || size_t(id)>=matches.size() || (only_target>=0 && id!=only_target) ||
          frame-id<=config_setting_.skip_near_num_) return false;
      return !(min_time_separation_>0 &&
               (size_t(frame)>=frame_times_.size() || size_t(id)>=frame_times_.size() ||
                frame_times_[frame]-frame_times_[id]<min_time_separation_));
    };
    visitMatches(query, eligible, [&](const BTC& historic, double) {
      matches[historic.frame_number_].emplace_back(&query,&historic);
    });
  }
  std::vector<int> ranked;
  for (size_t id=0;id<matches.size();++id) {
    if (trace) trace->max_votes=std::max(trace->max_votes,matches[id].size());
    if (matches[id].size()>=5) ranked.push_back(static_cast<int>(id));
  }
  std::stable_sort(ranked.begin(),ranked.end(),[&](int a,int b){return matches[a].size()>matches[b].size();});
  if (ranked.size()>size_t(config_setting_.candidate_num_)) ranked.resize(config_setting_.candidate_num_);
  for (int id : ranked) {
    BTCMatchList candidate;
    candidate.match_frame_=id;
    candidate.match_id_={frame,id};
    for (const auto& pair : matches[id]) candidate.match_list_.emplace_back(*pair.first,*pair.second);
    candidate_matcher_vec.push_back(std::move(candidate));
  }
}

void BtcDescManager::candidate_verify(
    const BTCMatchList &candidate_matcher, double &verify_score,
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> &relative_pose,
    std::vector<std::pair<BTC, BTC>> &sucess_match_list, int min_triangles, double *spatial_support) {
  if(spatial_support) *spatial_support=0.;
  sucess_match_list.clear();
  const double dis_threshold = 3;
  const auto& source_planes = plane_cloud_vec_.at(candidate_matcher.match_id_.first);
  const auto& target_planes = plane_cloud_vec_.at(candidate_matcher.match_id_.second);
  int skip_len = (int)(candidate_matcher.match_list_.size() / 50) + 1;
  int use_size = candidate_matcher.match_list_.size() / skip_len;
  std::vector<size_t> index(use_size);
  std::vector<int> vote_list(use_size);
  for (size_t i = 0; i < index.size(); i++) {
    index[i] = i;
  }
  std::for_each(
      index.begin(), index.end(),
      [&](const size_t &i) {
        const auto& single_pair = candidate_matcher.match_list_[i * skip_len];
        int vote = 0;
        Eigen::Matrix3d test_rot;
        Eigen::Vector3d test_t;
        triangle_solver(single_pair, test_t, test_rot);
        for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++) {
          const auto& verify_pair = candidate_matcher.match_list_[j];
          Eigen::Vector3d A = verify_pair.first.binary_A_.location_;
          Eigen::Vector3d A_transform = test_rot * A + test_t;
          Eigen::Vector3d B = verify_pair.first.binary_B_.location_;
          Eigen::Vector3d B_transform = test_rot * B + test_t;
          Eigen::Vector3d C = verify_pair.first.binary_C_.location_;
          Eigen::Vector3d C_transform = test_rot * C + test_t;
          double dis_A =
              (A_transform - verify_pair.second.binary_A_.location_).norm();
          double dis_B =
              (B_transform - verify_pair.second.binary_B_.location_).norm();
          double dis_C =
              (C_transform - verify_pair.second.binary_C_.location_).norm();
          if (dis_A < dis_threshold && dis_B < dis_threshold &&
              dis_C < dis_threshold) {
            vote++;
          }
        }
        vote_list[i] = vote;
      });

  int max_vote_index = 0;
  int max_vote = 0;
  double best_geometry=-1, best_support=0.;
  for (size_t i = 0; i < vote_list.size(); i++) {
    if(vote_list[i]<min_triangles) continue;
    const auto& pair=candidate_matcher.match_list_[i*skip_len];
    Eigen::Vector3d translation;Eigen::Matrix3d rotation;
    triangle_solver(pair,translation,rotation);
    double support=0.;
    const double geometry=plane_geometric_verify(source_planes,target_planes,{translation,rotation},&support);
    if(support==0.) continue;
    // A broad 3 m triangle vote can prefer a translated row of repeated
    // structures. Rank hypotheses by their independent plane support first.
    if (support>best_support || (support==best_support && (geometry>best_geometry ||
        (geometry==best_geometry && max_vote<vote_list[i])))) {
      best_support=support;
      best_geometry=geometry;
      max_vote_index = i;
      max_vote = vote_list[i];
    }
  }
  // old 4
  if (max_vote >= min_triangles && max_vote>0) {
    const auto& best_pair = candidate_matcher.match_list_[max_vote_index * skip_len];
    int vote = 0;
    Eigen::Matrix3d best_rot;
    Eigen::Vector3d best_t;
    triangle_solver(best_pair, best_t, best_rot);
    relative_pose.first = best_t;
    relative_pose.second = best_rot;
    for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++) {
      const auto& verify_pair = candidate_matcher.match_list_[j];
      Eigen::Vector3d A = verify_pair.first.binary_A_.location_;
      Eigen::Vector3d A_transform = best_rot * A + best_t;
      Eigen::Vector3d B = verify_pair.first.binary_B_.location_;
      Eigen::Vector3d B_transform = best_rot * B + best_t;
      Eigen::Vector3d C = verify_pair.first.binary_C_.location_;
      Eigen::Vector3d C_transform = best_rot * C + best_t;
      double dis_A =
          (A_transform - verify_pair.second.binary_A_.location_).norm();
      double dis_B =
          (B_transform - verify_pair.second.binary_B_.location_).norm();
      double dis_C =
          (C_transform - verify_pair.second.binary_C_.location_).norm();
      if (dis_A < dis_threshold && dis_B < dis_threshold &&
          dis_C < dis_threshold) {
        sucess_match_list.push_back(verify_pair);
      }
    }
    verify_score = best_geometry;
    if(spatial_support) *spatial_support=best_support;
  } else {
    verify_score = -1;
  }
  return;
}

void BtcDescManager::triangle_solver(const std::pair<BTC, BTC> &std_pair,
                                     Eigen::Vector3d &t, Eigen::Matrix3d &rot) {
  Eigen::Matrix3d src = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d ref = Eigen::Matrix3d::Zero();
  src.col(0) = std_pair.first.binary_A_.location_ - std_pair.first.center_;
  src.col(1) = std_pair.first.binary_B_.location_ - std_pair.first.center_;
  src.col(2) = std_pair.first.binary_C_.location_ - std_pair.first.center_;
  ref.col(0) = std_pair.second.binary_A_.location_ - std_pair.second.center_;
  ref.col(1) = std_pair.second.binary_B_.location_ - std_pair.second.center_;
  ref.col(2) = std_pair.second.binary_C_.location_ - std_pair.second.center_;
  Eigen::Matrix3d covariance = src * ref.transpose();
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(
      covariance, Eigen::ComputeThinU | Eigen::ComputeThinV);
  Eigen::Matrix3d V = svd.matrixV();
  Eigen::Matrix3d U = svd.matrixU();
  rot = V * U.transpose();
  if (rot.determinant() < 0) {
    Eigen::Matrix3d K;
    K << 1, 0, 0, 0, 1, 0, 0, 0, -1;
    rot = V * K * U.transpose();
  }
  t = -rot * std_pair.first.center_ + std_pair.second.center_;
}

double BtcDescManager::plane_geometric_verify(
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &source_cloud,
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr &target_cloud,
    const std::pair<Eigen::Vector3d, Eigen::Matrix3d> &transform, double *spatial_support) {
  if(spatial_support) *spatial_support=0.;
  if (!source_cloud || !target_cloud || source_cloud->empty() || target_cloud->empty()) return 0.0;
  Eigen::Vector3d t = transform.first;
  Eigen::Matrix3d rot = transform.second;
  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(
      new pcl::KdTreeFLANN<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(
      new pcl::PointCloud<pcl::PointXYZ>);
  for (size_t i = 0; i < target_cloud->size(); i++) {
    pcl::PointXYZ pi;
    pi.x = target_cloud->points[i].x;
    pi.y = target_cloud->points[i].y;
    pi.z = target_cloud->points[i].z;
    input_cloud->push_back(pi);
  }

  kd_tree->setInputCloud(input_cloud);
  // 创建两个向量，分别存放近邻的索引值、近邻的中心距
  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  double useful_match = 0, local_match = 0;
  double normal_threshold = config_setting_.normal_threshold_;
  double dis_threshold = config_setting_.dis_threshold_;
  for (size_t i = 0; i < source_cloud->size(); i++) {
    pcl::PointXYZINormal searchPoint = source_cloud->points[i];
    pcl::PointXYZ use_search_point;
    use_search_point.x = searchPoint.x;
    use_search_point.y = searchPoint.y;
    use_search_point.z = searchPoint.z;
    Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
    pi = rot * pi + t;
    use_search_point.x = pi[0];
    use_search_point.y = pi[1];
    use_search_point.z = pi[2];
    Eigen::Vector3d ni(searchPoint.normal_x, searchPoint.normal_y,
                       searchPoint.normal_z);
    ni = rot * ni;
    if (kd_tree->nearestKSearch(use_search_point, 1, pointIdxNKNSearch,
                                pointNKNSquaredDistance) > 0) {
      pcl::PointXYZINormal nearstPoint =
          target_cloud->points[pointIdxNKNSearch[0]];
      Eigen::Vector3d tpi(nearstPoint.x, nearstPoint.y, nearstPoint.z);
      Eigen::Vector3d tni(nearstPoint.normal_x, nearstPoint.normal_y,
                          nearstPoint.normal_z);
      Eigen::Vector3d normal_inc = ni - tni;
      Eigen::Vector3d normal_add = ni + tni;
      double point_to_plane = fabs(tni.transpose() * (pi - tpi));
      if ((normal_inc.norm() < normal_threshold ||
           normal_add.norm() < normal_threshold) &&
          point_to_plane < dis_threshold) {
        useful_match++;
        if(pointNKNSquaredDistance[0] < kPlaneCorrespondenceRadius*kPlaneCorrespondenceRadius) ++local_match;
      }
    }
  }
  if(spatial_support) *spatial_support=local_match/source_cloud->size();
  return useful_match/source_cloud->size();
}
