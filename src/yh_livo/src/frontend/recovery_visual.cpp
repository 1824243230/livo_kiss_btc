// SPDX-License-Identifier: GPL-2.0-only
#include "recovery_visual.h"
#include "plane_patch_warp.h"

#include <Eigen/Eigenvalues>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

namespace yh_livo {
namespace {
using V = RecoveryVisual;
using P = Eigen::Vector3d;
using UV = Eigen::Vector2d;
using M = Eigen::Matrix3d;
using J23 = Eigen::Matrix<double, 2, 3>;

constexpr int cell = 40;
constexpr int radius = 5;
constexpr int border = radius + 2;
constexpr double min_depth = .5;
constexpr double min_cosine = .18;
constexpr double cos_parallax = .9993908270190958;  // 2 degrees

struct Pinhole {
  V::Camera k;
  cv::Size size;
  int width() const { return size.width; }
  int height() const { return size.height; }
  P cam2world(const UV& u) const { return P((u.x()-k.cx)/k.fx, (u.y()-k.cy)/k.fy, 1.).normalized(); }
  UV world2cam(const P& p) const { return UV(k.cx+k.fx*p.x()/p.z(), k.cy+k.fy*p.y()/p.z()); }
  J23 jacobian(const P& p) const {
    J23 j;
    j << k.fx, 0., -k.fx*p.x()/p.z(), 0., k.fy, -k.fy*p.y()/p.z();
    return j / p.z();
  }
  bool valid() const {
    return k.fx > 0. && k.fy > 0. && std::isfinite(k.fx) && std::isfinite(k.fy) &&
           std::isfinite(k.cx) && std::isfinite(k.cy) && width() > 2*border && height() > 2*border;
  }
  bool inside(const UV& u, int margin = 0) const {
    return u.x() >= margin && u.y() >= margin && u.x() < width()-margin && u.y() < height()-margin;
  }
  cv::Size grid() const { return {(width()+cell-1)/cell, (height()+cell-1)/cell}; }
};

bool validMask(const cv::Mat& mask, cv::Size size) {
  return mask.empty() || (mask.type() == CV_8UC1 && mask.size() == size);
}

bool validPatch(const Pinhole& cam, const UV& p, const cv::Mat& mask) {
  if (!cam.inside(p, border)) return false;
  if (mask.empty()) return true;
  const cv::Rect box(int(p.x())-border, int(p.y())-border, 2*border+1, 2*border+1);
  return cv::countNonZero(mask(box)) == box.area();
}

bool validRotation(const M& r) {
  return r.allFinite() && r.determinant() > 0. && (r*r.transpose()-M::Identity()).norm() < 1e-6;
}

M skew(const P& p) {
  M s;
  s << 0., -p.z(), p.y(), p.z(), 0., -p.x(), -p.y(), p.x(), 0.;
  return s;
}

struct Sample {
  cv::Point pixel;
  std::size_t index;
};

// A single texture owns one independent local plane. In particular, refitting
// the same returns for several corners cannot average away the plane error.
bool fit(const Pinhole& cam, const cv::Mat& image, const cv::Mat& mask,
         const std::vector<P>& points, const std::vector<int>& rings,
         const cv::Rect& box, const std::vector<Sample>& samples, V::Track& track, V::Stats& stats) {
  ++stats.support;
  if (samples.size() < 8 || box.width <= 2*border || box.height <= 2*border) return false;
  std::set<int> beams;
  P center = P::Zero();
  for (const auto& s : samples) {
    beams.insert(rings[s.index]);
    center += points[s.index];
  }
  if (beams.size() < 2) return false;
  const double n = samples.size();
  center /= n;
  M scatter = M::Zero();
  for (const auto& s : samples) {
    const P v = points[s.index] - center;
    scatter.noalias() += v * v.transpose();
  }
  Eigen::SelfAdjointEigenSolver<M> eig(scatter / n);
  if (eig.info() != Eigen::Success) return false;
  const P variance = eig.eigenvalues();
  if (variance.x() > .03*.03 || variance.x() > .05*variance.y() ||
      variance.y() < 1e-4 || variance.y() < .03*variance.z()) return false;
  track.normal = eig.eigenvectors().col(0);
  const double d = track.normal.dot(center);
  std::vector<cv::Point> pixels;
  cv::Mat near = cv::Mat::zeros(box.size(), CV_8U);
  for (const auto& s : samples) {
    if (std::abs(track.normal.dot(points[s.index])-d) > .06) return false;
    pixels.push_back(s.pixel - box.tl());
    cv::circle(near, pixels.back(), 8, cv::Scalar(255), -1);
    track.support.push_back(s.index);
  }

  // The whole tracking patch must lie inside the hull, and every sample of
  // that patch needs nearby support. A convex hull alone bridges holes.
  cv::Mat labels;
  if (cv::connectedComponents(near, labels) != 2) return false;
  std::vector<cv::Point> hull;
  cv::convexHull(pixels, hull);
  if (hull.size() < 3) return false;
  cv::Mat allowed = cv::Mat::zeros(box.size(), CV_8U);
  cv::fillConvexPoly(allowed, hull, cv::Scalar(255));
  cv::bitwise_and(allowed, near, allowed);
  if (!mask.empty()) cv::bitwise_and(allowed, mask(box), allowed);
  cv::erode(allowed, allowed, cv::Mat(), cv::Point(-1,-1), border, cv::BORDER_CONSTANT, cv::Scalar(0));
  for (const auto& u : pixels) cv::circle(allowed, u, 2, cv::Scalar(0), -1);
  if (!cv::countNonZero(allowed)) {
    if (!mask.empty() && cv::countNonZero(mask(box)) < box.area()) {
      --stats.support;
      ++stats.masked;
    }
    return false;
  }
  cv::Mat quality;
  cv::cornerMinEigenVal(image(box), quality, 3);
  cv::Point best;
  double score;
  cv::minMaxLoc(quality, nullptr, &score, nullptr, &best, allowed);
  if (!(score > 3e-4)) return false;
  track.pixel = UV(best.x + box.x, best.y + box.y);
  const P ray = cam.cam2world(track.pixel);
  const double a = track.normal.dot(ray);
  if (std::abs(a) <= min_cosine) return false;
  track.point = ray * (d/a);
  if (!track.point.allFinite() || track.point.z() < min_depth) return false;
  for (int x : {-border, border}) for (int y : {-border, border}) {
    const P r = cam.cam2world(track.pixel + UV(x,y));
    const double b = track.normal.dot(r);
    if (a*b <= 0. || std::abs(b) <= min_cosine || r.z()*d/b < min_depth) return false;
  }

  // Perturb the normal in the two tangent eigenvectors and the plane offset
  // about its centroid. In this basis the least-squares parameter covariance
  // is diagonal. Retain a common 1 cm range floor even with many returns.
  const P v = eig.eigenvectors().transpose() * (track.point-center);
  const double depth_noise = .02*.02 + std::max(0., variance.x()) * n/(n-3.);
  const double plane_variance = .01*.01 + depth_noise/n *
      (1. + v.y()*v.y()/variance.y() + v.z()*v.z()/variance.z());
  track.covariance = (plane_variance/(a*a)) * ray*ray.transpose();
  if (!track.covariance.allFinite()) return false;
  --stats.support;
  return true;
}

Eigen::Matrix2d planeNoise(const Pinhole& cam, const V::Track& track, const M& R, const P& now) {
  const J23 j = cam.jacobian(now) * R;
  return j * track.covariance * j.transpose();
}

}  // namespace

RecoveryVisual::Reference RecoveryVisual::create(const cv::Mat& image, Camera camera,
    const std::vector<P>& points, const cv::Mat& mask, std::size_t budget,
    const std::vector<int>& rings, Stats* stats) {
  Stats local;
  Stats& s = stats ? *stats : local;
  s = {};
  Reference ref;
  const Pinhole cam{camera, image.size()};
  if (!cam.valid() || image.type() != CV_8UC1 || !validMask(mask, image.size()) ||
      budget == 0 || points.empty() || rings.size() != points.size()) {
    ++s.invalid;
    return ref;
  }
  const auto grid = cam.grid();
  std::vector<std::vector<Sample>> cells(grid.area());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    if (!p.allFinite() || p.z() < min_depth || rings[i] < 0) continue;
    const UV u = cam.world2cam(p);
    if (!cam.inside(u)) continue;
    const cv::Point pixel(cvRound(u.x()), cvRound(u.y()));
    if (pixel.x >= image.cols || pixel.y >= image.rows) continue;
    cells[(pixel.y/cell)*grid.width + pixel.x/cell].push_back({pixel, i});
  }
  std::vector<int> populated;
  for (int k = 0; k < grid.area(); ++k)
    if (cells[k].size() >= 8) populated.push_back(k);
  if (populated.empty()) ++s.support;
  const std::size_t count = std::min(budget, populated.size());
  for (std::size_t i = 0; i < count; ++i) {
    ++s.attempted;
    const int k = populated[i * populated.size() / count];
    auto& samples = cells[k];
    std::sort(samples.begin(), samples.end(), [&](const Sample& a, const Sample& b) {
      const P& p = points[a.index];
      const P& q = points[b.index];
      return std::tie(p.x(), p.y(), p.z(), a.index) < std::tie(q.x(), q.y(), q.z(), b.index);
    });
    samples.erase(std::unique(samples.begin(), samples.end(), [&](const Sample& a, const Sample& b) {
      return points[a.index] == points[b.index];
    }), samples.end());
    const cv::Rect box = cv::Rect((k % grid.width)*cell, (k / grid.width)*cell, cell, cell) &
                         cv::Rect(0, 0, image.cols, image.rows);
    Track track;
    if (fit(cam, image, mask, points, rings, box, samples, track, s))
      ref.tracks.push_back(std::move(track));
  }
  ref.camera = camera;
  if (!ref.tracks.empty()) ref.image = image.clone();
  return ref;
}

RecoveryVisual::Constraint RecoveryVisual::linearize(const Reference& ref, const Match& match,
    const M& R_wi_ref, const P& p_wi_ref, const M& R_wi_now, const P& p_wi_now,
    const M& Rci, const P& Pci) {
  Constraint f;
  const Pinhole cam{ref.camera, ref.image.size()};
  if (match.index >= ref.tracks.size() || !cam.valid() || !match.observed.allFinite() ||
      !validRotation(R_wi_ref) || !validRotation(R_wi_now) || !validRotation(Rci)) return f;
  const Track& track = ref.tracks[match.index];
  const P in_imu = Rci.transpose() * (track.point-Pci);
  const M Rcw = Rci*R_wi_now.transpose();
  const P now = Rcw*(R_wi_ref*in_imu+p_wi_ref-p_wi_now)+Pci;
  if (!now.allFinite() || now.z() < min_depth || !cam.inside(cam.world2cam(now), border)) return f;
  const J23 J = cam.jacobian(now);
  const J23 Jw = J * Rcw;
  f.residual = cam.world2cam(now) - match.observed;
  f.J_ref.leftCols<3>() = -Jw * R_wi_ref * skew(in_imu);
  f.J_ref.rightCols<3>() = Jw;
  f.J_now.leftCols<3>() = J * skew(now-Pci) * Rci;
  f.J_now.rightCols<3>() = -Jw;
  f.covariance = match.pixel_covariance + planeNoise(cam, track, Rcw*R_wi_ref*Rci.transpose(), now);
  f.valid = f.residual.allFinite() && f.J_ref.allFinite() && f.J_now.allFinite() &&
            f.covariance.allFinite() && f.covariance(0,0) > 0. && f.covariance.determinant() > 0.;
  return f;
}

namespace {

cv::Mat patch(const cv::Mat& image, const UV& p) {
  cv::Mat tile;
  cv::getRectSubPix(image, {2*radius+1, 2*radius+1}, cv::Point2f(p.x(), p.y()), tile);
  return tile;
}

double correlation(const cv::Mat& a, const cv::Mat& b) {
  cv::Mat value;
  cv::matchTemplate(a, b, value, cv::TM_CCOEFF_NORMED);
  return value.at<float>(0, 0);
}

// LK can pass the round-trip check at two different periods of the same
// pattern. Demand a distinct correlation maximum outside the subpixel peak.
bool uniquePeak(const cv::Mat& image, const cv::Mat& tile, const UV& p) {
  constexpr int search = 24;
  const double score = correlation(tile, patch(image, p));
  if (!(score > .8)) return false;
  const int x = cvRound(p.x()), y = cvRound(p.y());
  const int span = radius + search;
  const cv::Rect box = cv::Rect(x-span, y-span, 2*span+1, 2*span+1) &
                       cv::Rect(0, 0, image.cols, image.rows);
  cv::Mat peaks;
  cv::matchTemplate(image(box), tile, peaks, cv::TM_CCOEFF_NORMED);
  cv::circle(peaks, {x-box.x-radius, y-box.y-radius}, 2, cv::Scalar(-1), -1);
  double other;
  cv::minMaxLoc(peaks, nullptr, &other);
  return score-other > .08;
}

cv::Mat depthImage(const Pinhole& cam, const std::vector<P>& points) {
  if (points.empty()) return {};
  cv::Mat depth = cv::Mat::zeros(cam.size, CV_32F);
  for (const auto& p : points) {
    if (!p.allFinite() || p.z() <= 0.) continue;
    const UV q = cam.world2cam(p);
    if (!cam.inside(q)) continue;
    float& z = depth.at<float>(int(q.y()), int(q.x()));
    if (!z || p.z() < z) z = float(p.z());
  }
  return depth;
}

bool visible(const Pinhole& cam, const cv::Mat& depth, const UV& p,
             const P& now, const P& normal) {
  if (depth.empty()) return true;
  const double distance = normal.dot(now);
  for (int y = int(p.y())-radius; y <= int(p.y())+radius; ++y)
    for (int x = int(p.x())-radius; x <= int(p.x())+radius; ++x) {
      const double z = depth.at<float>(y, x);
      if (!z) continue;
      const P ray = cam.cam2world({x+.5, y+.5});
      const double a = normal.dot(ray);
      if (std::abs(a) <= min_cosine) return false;
      if (std::abs(z - ray.z()*distance/a) > .08 + .02*now.z()) return false;
    }
  return true;
}

double median(std::vector<double> values) {
  const auto mid = values.begin() + values.size()/2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

}  // namespace

std::vector<RecoveryVisual::Match> RecoveryVisual::match(const Reference& ref, const cv::Mat& image,
    const M& R, const P& t, const cv::Mat& mask, std::size_t budget,
    const std::vector<P>& current_points, Stats* stats, const cv::Mat& stationary) {
  const cv::Mat prior = stationary;
  Stats local;
  Stats& s = stats ? *stats : local;
  s = {};
  const Pinhole cam{ref.camera, image.size()};
  if (!cam.valid() || ref.image.size() != image.size() || image.type() != CV_8UC1 ||
      ref.image.type() != CV_8UC1 || !validMask(mask, image.size()) || !validMask(prior, cam.grid()) ||
      !validRotation(R) || !t.allFinite() || budget == 0 || ref.tracks.empty()) {
    ++s.invalid;
    return {};
  }
  s.next_stationary = prior.empty() ? cv::Mat::zeros(cam.grid(), CV_8U) : prior.clone();
  const std::size_t count = std::min(budget, ref.tracks.size());
  const cv::Mat depth = depthImage(cam, current_points);
  std::vector<Match> candidates;
  std::vector<cv::Point2f> first, last;
  std::vector<cv::Point> still, moving;
  std::set<std::size_t> used;
  std::set<int> occupied;
  for (std::size_t i = 0; i < count; ++i) {
    ++s.attempted;
    const std::size_t index = i*ref.tracks.size()/count;
    const auto& track = ref.tracks[index];
    if (!cam.inside(track.pixel, border) || !track.point.allFinite() || !track.normal.allFinite() ||
        track.support.empty() || !track.covariance.allFinite()) {
      ++s.invalid;
      continue;
    }
    const cv::Point block(int(track.pixel.x())/cell, int(track.pixel.y())/cell);
    if (std::any_of(track.support.begin(), track.support.end(),
                    [&](std::size_t id){ return used.count(id) != 0; }) ||
        !occupied.insert(block.y*cam.grid().width + block.x).second) {
      ++s.duplicate;
      continue;
    }
    used.insert(track.support.begin(), track.support.end());
    const P now = R*track.point+t;
    std::array<UV,9> footprint;
    if (!(now.z() >= min_depth) || std::abs((R*track.normal).dot(now.normalized())) <= min_cosine ||
        !warpPlanePatch(cam, track.pixel, track.point, track.normal, now, R, radius, min_depth, footprint)) {
      ++s.invalid;
      continue;
    }
    const UV& q = footprint[0];
    if (!validPatch(cam, q, mask)) {
      ++s.masked;
      continue;
    }
    if ((R*track.point).normalized().dot(now.normalized()) >= cos_parallax) {
      ++s.parallax;
      continue;
    }
    if (!visible(cam, depth, q, now, R*track.normal)) {
      ++s.occluded;
      continue;
    }
    if ((q-track.pixel).norm() > 4. && validPatch(cam, track.pixel, mask)) {
      const double same = correlation(patch(ref.image, track.pixel), patch(image, track.pixel));
      if (same > .985) still.push_back(block);
      else moving.push_back(block);
    }
    if (s.next_stationary.at<uchar>(block) >= 3) {
      ++s.fixed;
      continue;
    }
    Match m;
    m.index = index;
    m.predicted = q;
    m.pixel_covariance = warpedRegistrationCovariance(footprint, radius);
    m.covariance = m.pixel_covariance + planeNoise(cam, track, R, now);
    candidates.push_back(m);
    first.emplace_back(track.pixel.x(), track.pixel.y());
    last.emplace_back(q.x(), q.y());
  }
  if (candidates.empty()) return {};

  std::vector<cv::Point2f> back = first;
  std::vector<uchar> ok, reverse_ok;
  std::vector<float> error;
  const cv::Size window(2*radius+1, 2*radius+1);
  const cv::TermCriteria stop(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, .01);
  // The pose supplies the large displacement. Stay at full resolution so a
  // coarser pyramid does not pool excluded pixels into this finite patch.
  cv::calcOpticalFlowPyrLK(ref.image, image, first, last, ok, error, window, 0, stop, cv::OPTFLOW_USE_INITIAL_FLOW);
  cv::calcOpticalFlowPyrLK(image, ref.image, last, back, reverse_ok, error, window, 0, stop, cv::OPTFLOW_USE_INITIAL_FLOW);

  std::vector<Match> passed;
  std::vector<double> dx, dy;
  std::vector<cv::Mat> descriptors;
  std::vector<bool> ambiguous;
  for (std::size_t k = 0; k < candidates.size(); ++k) {
    const double fb = cv::norm(back[k]-first[k]);
    if (!ok[k] || !reverse_ok[k] || !(fb < .6)) {
      ++s.flow;
      continue;
    }
    Match m = candidates[k];
    m.observed = UV(last[k].x, last[k].y);
    if (!validPatch(cam, m.observed, mask)) {
      ++s.masked;
      continue;
    }
    const auto& track = ref.tracks[m.index];
    const P rotated = R*track.point;
    const P ray = cam.cam2world(m.observed);
    if (rotated.normalized().dot(ray) >= cos_parallax) {
      ++s.parallax;
      continue;
    }
    const UV residual = m.observed-m.predicted;
    const P epipolar = t.cross(rotated);
    if (residual.norm() > 7. || epipolar.squaredNorm() < 1e-12 ||
        std::abs(epipolar.normalized().dot(ray))*std::min(cam.k.fx,cam.k.fy) > 2.) {
      ++s.inconsistent;
      continue;
    }
    if (!visible(cam, depth, m.observed, rotated+t, R*track.normal)) {
      ++s.occluded;
      continue;
    }
    const cv::Mat tile = patch(ref.image, track.pixel);
    if (!uniquePeak(image, tile, m.observed)) {
      ++s.ambiguous;
      continue;
    }
    // A repeated object may lie beyond the local peak search. Compare only
    // the bounded set of geometrically viable reference patches and reject
    // both sides of a collision, independent of arrival order.
    cv::Mat descriptor;
    tile.convertTo(descriptor, CV_32F);
    descriptor -= cv::mean(descriptor);
    cv::normalize(descriptor, descriptor);
    ambiguous.push_back(false);
    for (std::size_t j = 0; j < descriptors.size(); ++j)
      if (descriptor.dot(descriptors[j]) > .94) ambiguous[j] = ambiguous.back() = true;
    descriptors.push_back(descriptor);
    m.pixel_covariance.diagonal().array() += fb*fb;
    m.covariance.diagonal().array() += fb*fb;
    passed.push_back(m);
  }

  // A lone local flow does not establish background motion. Agreement across
  // spatial cells permits a common prediction error along a weak direction.
  for (std::size_t i = 0; i < passed.size(); ++i) {
    if (ambiguous[i]) {
      ++s.ambiguous;
      continue;
    }
    const UV residual = passed[i].observed-passed[i].predicted;
    dx.push_back(residual.x());
    dy.push_back(residual.y());
  }
  if (dx.size() < 2) {
    s.inconsistent += dx.size();
    return {};
  }
  const UV common(median(dx), median(dy));
  std::vector<Match> result;
  for (std::size_t i = 0; i < passed.size(); ++i) {
    if (ambiguous[i]) continue;
    const Match& m = passed[i];
    if ((m.observed-m.predicted-common).norm() > 2.5) {
      ++s.inconsistent;
      continue;
    }
    const bool overlaps = std::any_of(result.begin(), result.end(), [&](const Match& old) {
      return (m.observed-old.observed).cwiseAbs().maxCoeff() < 2*border+1;
    });
    if (overlaps) ++s.duplicate;
    else result.push_back(m);
  }
  if (result.size() < 2) {
    s.inconsistent += result.size();
    return {};
  }
  const auto moved = std::count_if(result.begin(), result.end(), [&](const Match& m) {
    return (m.observed-ref.tracks[m.index].pixel).norm() > 4.;
  });
  if (moved >= 2) {
    for (const auto& block : still) {
      uchar& value = s.next_stationary.at<uchar>(block);
      if (value < 3) ++value;
    }
    for (const auto& block : moving) s.next_stationary.at<uchar>(block) = 0;
  }
  return result;
}
}  // namespace yh_livo
