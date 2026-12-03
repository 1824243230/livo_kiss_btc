#pragma once
#include "btc.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace btc_detail {
// 闭区间 [L,U]：内部边界左闭右开，最后一个 bin 包含 U。
class DistanceBins {
 public:
  DistanceBins(double lower, double upper, double step) : lower_(lower), upper_(upper) {
    const double width = upper - lower;
    if (!std::isfinite(lower) || !std::isfinite(upper) || !std::isfinite(step) ||
        !std::isfinite(width) || width <= 0 || step <= 0)
      throw std::invalid_argument("BTC distance interval/step must be finite and positive");
    // N=ceil((U-L)/h)；先检查浮点商，不对不可表示的值做整数转换。
    const double count = std::ceil(width / step);
    constexpr size_t maximum = std::numeric_limits<unsigned char>::max();
    if (!std::isfinite(count) || count > double(maximum) + 1)
      throw std::invalid_argument("BTC bin count exceeds summary representation");
    double previous = lower;
    for (size_t i = 1; i <= maximum; ++i) {
      // 用相同的舍入规则生成分界，避免除法舍入产生零宽末段。
      const double boundary = std::fma(double(i), step, lower);
      if (boundary >= upper) return;
      if (!std::isfinite(boundary) || boundary <= previous)
        throw std::invalid_argument("BTC distance boundaries are not representable");
      if (i == maximum)
        throw std::invalid_argument("BTC bin count exceeds summary representation");
      boundaries_.push_back(boundary);
      previous = boundary;
    }
    throw std::logic_error("BTC distance bin construction invariant");
  }

  size_t size() const { return boundaries_.size() + 1; }
  const std::vector<double> &boundaries() const { return boundaries_; }
  std::optional<size_t> index(double distance) const {
    if (!std::isfinite(distance) || distance < lower_ || distance > upper_) return std::nullopt;
    // k=内部边界中不大于 d 的数量，因此 0<=k<N；U 自然落在最后一格。
    const size_t k = std::upper_bound(boundaries_.begin(), boundaries_.end(), distance) - boundaries_.begin();
    if (k >= size()) throw std::logic_error("BTC distance index invariant");
    return k;
  }

 private:
  double lower_, upper_;
  std::vector<double> boundaries_;
};

// 直接构造 ConfigSetting 的调用方也必须走相同检查，不能只依赖 YAML 加载。
inline DistanceBins descriptorBins(const ConfigSetting &config) {
  if (!std::isfinite(config.proj_image_resolution_) || config.proj_image_resolution_ <= 0 ||
      !std::isfinite(config.summary_min_thre_) || config.summary_min_thre_ <= 0)
    throw std::invalid_argument("BTC projection resolution/summary threshold must be positive");
  return DistanceBins(config.proj_dis_min_, config.proj_dis_max_, config.proj_image_high_inc_);
}

// 栅格保留原有5格分段和尾部填充；尺寸检查先于整数转换及实际分配。
struct GridShape {
  int rows, cols, row_segments, col_segments;
  double min_x, min_y, resolution;
  static int dimension(double extent, double leaf) {
    const double cells = std::floor(extent / leaf);
    if (!std::isfinite(extent) || extent < 0 || !std::isfinite(leaf) || leaf <= 0 ||
        !std::isfinite(cells) || cells > double(std::numeric_limits<int>::max() - 5))
      throw std::invalid_argument("BTC projection grid dimension is not representable");
    return static_cast<int>(cells) + 5;
  }
  GridShape(double low_x, double high_x, double low_y, double high_y, double leaf)
      : rows(dimension(high_x-low_x,leaf)), cols(dimension(high_y-low_y,leaf)),
        row_segments((rows-5)/5+1), col_segments((cols-5)/5+1),
        min_x(low_x), min_y(low_y), resolution(leaf) {
    if (!std::isfinite(low_x) || !std::isfinite(low_y) ||
        !std::isfinite(high_x) || !std::isfinite(high_y))
      throw std::invalid_argument("BTC projection grid bounds must be finite");
    // 密集栅格的六类单元最多占256MiB基础存储，超限明确失败，避免失控分配。
    constexpr size_t cell_bytes = sizeof(std::vector<double>) + sizeof(BinaryDescriptor) + 4*sizeof(double);
    constexpr size_t maximum_cells = (256u*1024u*1024u)/cell_bytes;
    if (size_t(rows) > maximum_cells / size_t(cols))
      throw std::invalid_argument("BTC projection grid exceeds safe allocation size");
  }
  std::optional<std::pair<int,int>> index(const Eigen::Vector2d &point) const {
    const double x = std::floor((point.x()-min_x)/resolution);
    const double y = std::floor((point.y()-min_y)/resolution);
    if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= rows || y >= cols)
      return std::nullopt;
    return std::pair<int,int>{static_cast<int>(x),static_cast<int>(y)};
  }
};

// 双精度平面坐标：project_x沿v，project_y沿u，保持原提取器的坐标顺序。
struct PlaneFrame {
  Eigen::Vector3d origin, normal, u, v;
  static std::optional<PlaneFrame> make(const Eigen::Vector3d &center,
                                       const Eigen::Vector3d &input_normal) {
    if (!center.allFinite() || !input_normal.allFinite()) return std::nullopt;
    const double scale = input_normal.cwiseAbs().maxCoeff();
    if (scale == 0) return std::nullopt;
    const Eigen::Vector3d scaled = input_normal / scale;
    const double length = scaled.norm();
    // 先缩放再求长度，避免有限大法向的平方和溢出；该比较等价于||n||<=1e-12。
    if (scale <= 1e-12 / length) return std::nullopt;
    PlaneFrame frame;
    frame.origin = center; frame.normal = scaled / length;
    int axis = 0;
    for (int i = 1; i < 3; ++i)
      if (std::abs(frame.normal[i]) < std::abs(frame.normal[axis])) axis = i;
    // u=normalize(a-n(n·a))，最不平行的a使投影长度有正下界；并列按XYZ选取。
    const Eigen::Vector3d seed = Eigen::Vector3d::Unit(axis);
    frame.u = (seed - frame.normal * frame.normal[axis]).normalized();
    frame.v = frame.normal.cross(frame.u).normalized();
    return frame;
  }
  bool project(const Eigen::Vector3d &point, Eigen::Vector2d &coordinate, double &distance) const {
    const Eigen::Vector3d delta = point-origin;
    if (!delta.allFinite()) return false;
    distance = normal.dot(delta);
    if (!std::isfinite(distance)) return false;
    // p'=p-n[n·(p-o)]；在局部坐标中计算，减少大原点相减造成的消减误差。
    const Eigen::Vector3d projected = delta-distance*normal;
    coordinate << v.dot(projected), u.dot(projected);
    return coordinate.allFinite();
  }
  Eigen::Vector3d reconstruct(const Eigen::Vector2d &coordinate) const {
    return origin+coordinate.y()*u+coordinate.x()*v;
  }
};

// 生产方法委托给同一个私有实现，测试不通过公开访问器或 private 宏改写类。
void extractBinary(const ConfigSetting &config, const Eigen::Vector3d &center,
                   const Eigen::Vector3d &normal, const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud,
                   std::vector<BinaryDescriptor> &descriptors);
}  // namespace btc_detail
