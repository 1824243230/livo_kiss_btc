#include "sparse_plane_match.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <tuple>

namespace yh_livo {
namespace {
using Point = Eigen::Vector3d;
constexpr double radius = .50; // metres, also the source grid edge
constexpr double nearest_limit = .30;
constexpr double residual_limit = .10;
constexpr double sigma = .05; // sparse planes can have exactly zero sample thickness

bool valid(const Point& p) {
  return p.allFinite() && p.cwiseAbs().maxCoeff() < 1e8;
}

std::array<int,3> cell(const Point& p) {
  return {int(std::floor(p.x()/radius)), int(std::floor(p.y()/radius)), int(std::floor(p.z()/radius))};
}

// Bounded insertion sort, with deterministic ties independent of map iteration.
template<std::size_t N>
struct Nearest {
  std::array<Point,N> points;
  std::array<double,N> distances;
  std::size_t count = 0;

  void add(const Point& p, double d2) {
    if (count == N && d2 > distances[N-1]) return;
    std::size_t i = 0;
    for (; i < count; ++i) {
      const auto& q = points[i];
      if (p == q) return;
      if (std::tie(d2,p.x(),p.y(),p.z()) < std::tie(distances[i],q.x(),q.y(),q.z())) break;
    }
    if (i == N) return;
    if (count < N) ++count;
    for (std::size_t j = count - 1; j > i; --j) {
      points[j] = points[j-1];
      distances[j] = distances[j-1];
    }
    points[i] = p;
    distances[i] = d2;
  }
};

struct Patch {
  Point center, values;
  Eigen::Matrix3d covariance, eigenvectors;
  Point normal() const { return eigenvectors.col(0); }

  template<std::size_t N>
  bool fit(const Nearest<N>& neighbors) {
    center.setZero();
    for (std::size_t i=0; i<neighbors.count; ++i) center += neighbors.points[i];
    center /= neighbors.count;
    covariance.setZero();
    for (std::size_t i=0; i<neighbors.count; ++i) {
      const Point delta = neighbors.points[i] - center;
      covariance.noalias() += delta * delta.transpose();
    }
    covariance /= neighbors.count;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) return false;
    values = solver.eigenvalues().cwiseMax(0.);
    eigenvectors = solver.eigenvectors();
    // Require two resolved in-plane axes and a separated normal. This
    // excludes thin lines even when a three-point fit has zero residual.
    return values[1] >= .025*.025 && values[1] >= .05*values[2] &&
           values[0] <= .08*values[1] && values[0] <= sigma*sigma;
  }
};
} // namespace

std::size_t SparsePlaneSource::Hash::operator()(const Cell& key) const {
  return std::size_t(key[0])*73856093u ^ std::size_t(key[1])*19349663u ^ std::size_t(key[2])*83492791u;
}

void SparsePlaneSource::add(const Point& point) {
  if (valid(point)) cells_[cell(point)].push_back(point);
}

void SparsePlaneTarget::addVoxel(const std::vector<Point>& points, const Point& center) {
  if (!valid(center) || size_ == points_.size()) return;
  Nearest<4> representatives;
  for (const auto& p : points)
    if (valid(p)) representatives.add(p, (p-center).squaredNorm());
  for (std::size_t i=0; i<representatives.count && size_<points_.size(); ++i) {
    const auto& p = representatives.points[i];
    const auto end = points_.begin()+size_;
    if (std::find(points_.begin(), end, p) == end) points_[size_++] = p;
  }
}

bool SparsePlaneSource::match(const Point& query, const SparsePlaneTarget& target,
                              SparsePlaneMatch& out) const {
  if (target.size_ < 3 || !valid(query)) return false;
  Nearest<8> map;
  for (std::size_t i=0; i<target.size_; ++i) {
    const Point& p = target.points_[i];
    const double d2 = (p-query).squaredNorm();
    if (d2 <= radius*radius) map.add(p, d2);
  }
  if (map.count < 3 || map.distances[0] > nearest_limit*nearest_limit) return false;
  Patch dst;
  if (!dst.fit(map)) return false;
  const Point n = dst.normal();
  const Point delta = query - dst.center;
  const double residual = n.dot(delta);
  if (std::abs(residual) > residual_limit) return false;
  // Reject extrapolation past three standard deviations along either axis.
  for (int i=1; i<=2; ++i) {
    const double along = dst.eigenvectors.col(i).dot(delta);
    if (along*along > 9.*dst.values[i]) return false;
  }

  const auto key = cell(query);
  Nearest<16> scan;
  for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y) for (int z=-1; z<=1; ++z) {
    const auto it = cells_.find({key[0]+x, key[1]+y, key[2]+z});
    if (it == cells_.end()) continue;
    for (const auto& p : it->second) {
      const double d2 = (p-query).squaredNorm();
      if (d2 <= radius*radius) scan.add(p, d2);
    }
  }
  Patch src;
  if (scan.count < 6 || !src.fit(scan) || std::abs(n.dot(src.normal())) < .96 ||
      std::abs(src.normal().dot(query-src.center)) > sigma) return false;

  // Both neighborhoods are already in the world frame. Only project their
  // combined spread onto the target normal through the usual [delta,-n]
  // Jacobian. The estimator adds the query's sensor covariance separately.
  out.plane_var.setZero();
  out.plane_var.bottomRightCorner<3,3>() =
      src.covariance + dst.covariance + sigma*sigma*Eigen::Matrix3d::Identity();
  // Inflate orientation uncertainty when the sparse target has little span.
  for (int i=1; i<=2; ++i) {
    const auto axis = dst.eigenvectors.col(i);
    const double variance = (sigma*sigma + dst.values[0]) / (map.count*(dst.values[i]-dst.values[0]));
    out.plane_var.topLeftCorner<3,3>().noalias() += variance * axis * axis.transpose();
  }
  out.normal = n;
  out.center = dst.center;
  out.lambda_min = dst.values[0];
  out.d = -n.dot(dst.center);
  out.residual = residual;
  return true;
}
} // namespace yh_livo
