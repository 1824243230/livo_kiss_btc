// SPDX-License-Identifier: GPL-2.0-only
#include "recovery_visual.h"
#include "recovery_window.h"

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>
#include <set>
#include <stdexcept>

namespace {
using V = yh_livo::RecoveryVisual;
using P = Eigen::Vector3d;
using R = Eigen::Matrix3d;
const V::Camera camera{224., 208., 160., 120.};
const R I = R::Identity();
const P translation(-.5, 0., 0.);
#define CHECK_VISUAL(q) do { if (!(q)) throw std::runtime_error("recovery visual: " #q); } while (false)

struct Wall {
  cv::Mat image{cv::Size(320, 240), CV_8UC1};
  std::vector<P> points;
  std::vector<int> rings;

  Wall() {
    cv::RNG random(538);
    random.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(3, 3), .8);
    for (int y = 3; y < image.rows; y += 8)
      for (int x = 3; x < image.cols; x += 5) {
        points.emplace_back(4. * (x - camera.cx) / camera.fx, 4. * (y - camera.cy) / camera.fy, 4.);
        rings.push_back(y / 8);
      }
  }

  cv::Mat shifted(double dx = -28., double dy = 0.) const {
    cv::Mat result;
    const cv::Matx23d warp(1., 0., dx, 0., 1., dy);
    cv::warpAffine(image, result, warp, image.size());
    return result;
  }

  V::Reference reference(V::Stats* stats = nullptr) const {
    return V::create(image, camera, points, {}, 128, rings, stats);
  }
};
}  // namespace

void FinitePlaneTangent() {
  const Wall wall;
  const auto ref = wall.reference();
  CHECK_VISUAL(ref.tracks.size() >= 8);
  std::set<std::size_t> owned;
  for (const auto& track : ref.tracks) {
    CHECK_VISUAL(std::abs(track.point.z() - 4.) < 1e-6);
    CHECK_VISUAL(track.covariance(2, 2) > 0.);
    for (auto index : track.support) {
      CHECK_VISUAL(owned.insert(index).second);
      const auto& p = wall.points.at(index);
      const Eigen::Vector2d pixel(camera.fx * p.x() / p.z() + camera.cx, camera.fy * p.y() / p.z() + camera.cy);
      CHECK_VISUAL((track.pixel - pixel).norm() > 1.);
    }
  }

  const auto matches = V::match(ref, wall.shifted(), I, translation, {}, 128);
  CHECK_VISUAL(matches.size() >= 4);
  const auto& m = matches.front();
  const auto& track = ref.tracks.at(m.index);
  const double travel = (track.pixel.x() - m.observed.x()) * track.point.z() / camera.fx;
  CHECK_VISUAL(std::abs(travel - .5) < 1e-3);
  const auto original = V::linearize(ref, m, I, P::Zero(), I, -translation, I, P::Zero());
  CHECK_VISUAL(original.valid && original.residual.norm() < .05);
  const auto biased = V::match(ref, wall.shifted(), I, P(-.45, 0., 0.), {}, 128);
  CHECK_VISUAL(biased.size() >= 4);
  const auto perturbed = V::linearize(ref, biased.front(), I, P::Zero(), I, P(.45, 0., 0.), I, P::Zero());
  CHECK_VISUAL(perturbed.valid);
  const double correction = -perturbed.residual(0) / perturbed.J_now(0, 3);
  CHECK_VISUAL(std::abs(.45 + correction - .5) < 1e-3);

  const R r0 = Eigen::AngleAxisd(.16, P::UnitZ()).toRotationMatrix();
  const R r1 = r0 * Eigen::AngleAxisd(.01, P::UnitX()).toRotationMatrix();
  const R rci = Eigen::AngleAxisd(-.22, P::UnitY()).toRotationMatrix();
  const P pci(.03, -.06, .07), p0(.5, .1, -.3), p1 = p0 - r0 * rci.transpose() * translation;
  const auto evaluate = [&](R a, P b, R c, P d) {
    const auto f = V::linearize(ref, m, a, b, c, d, rci, pci);
    CHECK_VISUAL(f.valid);
    return f;
  };
  const auto base = evaluate(r0, p0, r1, p1);
  for (int j = 0; j < 12; ++j) {
    auto sample = [&](double epsilon) {
      const R dr = Eigen::AngleAxisd(epsilon, P::Unit(j % 3)).toRotationMatrix();
      const P dp = epsilon * P::Unit(j % 3);
      return evaluate(j < 3 ? r0 * dr : r0, j >= 3 && j < 6 ? p0 + dp : p0,
                      j >= 6 && j < 9 ? r1 * dr : r1, j >= 9 ? p1 + dp : p1).residual;
    };
    const Eigen::Vector2d numeric = (sample(1e-6) - sample(-1e-6)) / 2e-6;
    const Eigen::Vector2d analytic = j < 6 ? base.J_ref.col(j) : base.J_now.col(j - 6);
    CHECK_VISUAL((numeric - analytic).norm() < 1e-5 * std::max(1., numeric.norm()));
  }

  auto noisy_ref = ref;
  noisy_ref.tracks.at(m.index).covariance *= 100.;
  const auto noisy = V::linearize(noisy_ref, m, I, P::Zero(), I, -translation, I, P::Zero());
  CHECK_VISUAL(noisy.valid && noisy.covariance(0, 0) > original.covariance(0, 0));
  auto noisy_match = m;
  noisy_match.pixel_covariance *= 10.;
  const auto blurred = V::linearize(ref, noisy_match, I, P::Zero(), I, -translation, I, P::Zero());
  CHECK_VISUAL(blurred.valid && blurred.covariance(0, 0) > original.covariance(0, 0));
  auto noisy_wall = wall;
  for (std::size_t j = 0; j < noisy_wall.points.size(); ++j)
    noisy_wall.points[j] *= 1. + ((j + noisy_wall.rings[j]) % 2 ? .003 : -.003);
  const auto noisy_fit = noisy_wall.reference();
  CHECK_VISUAL(noisy_fit.tracks.size() == ref.tracks.size());
  CHECK_VISUAL(noisy_fit.tracks[m.index].covariance(2,2) > track.covariance(2,2));
}

void RejectAmbiguousPlaneTracks() {
  Wall wall;
  V::Stats s;
  const auto ref = wall.reference(&s);
  CHECK_VISUAL(!ref.tracks.empty() && s.attempted <= 128);
  const cv::Mat now = wall.shifted();
  const cv::Mat black = cv::Mat::zeros(now.size(), CV_8U);
  CHECK_VISUAL(V::match(ref, {}, I, translation, {}, 128, {}, &s).empty() && s.invalid);
  const auto disabled=V::match(ref, black, I, translation, {}, 128);
  CHECK_VISUAL(disabled.empty());
  auto posterior=[&](const std::vector<V::Match>& matches) {
    yh_livo::RecoveryWindow window;
    auto prior=Eigen::MatrixXd::Identity(19,19).eval();
    CHECK_VISUAL(window.propagate(prior,prior,1.,2.));
    std::vector<yh_livo::RelativeObservation> groups;
    for(const auto& match:matches) {
      const auto c=V::linearize(ref,match,I,P::Zero(),I,-translation,I,P::Zero());
      if(!c.valid) continue;
      yh_livo::RelativeObservation z;
      z.source=match.index+1; z.current=c.J_now; z.noise=c.covariance; z.residual=c.residual;
      groups.push_back(z);
    }
    return window.update(prior,Eigen::VectorXd::Zero(19),groups,I,false,128,24);
  };
  const auto bad=posterior(disabled),zero=posterior({});
  CHECK_VISUAL(bad.ok && zero.ok && bad.dx==zero.dx && bad.covariance==zero.covariance);
  CHECK_VISUAL(V::match(ref, now, I, translation, black, 128, {}, &s).empty() && s.masked);
  CHECK_VISUAL(V::match(ref, now, I, P(0., 0., -5.), {}, 128, {}, &s).empty() && s.invalid);
  CHECK_VISUAL(V::match(ref, wall.image, I, P::Zero(), {}, 128, {}, &s).empty() && s.parallax);
  CHECK_VISUAL(V::match(ref, now, I, translation, {}, 0).empty());
  CHECK_VISUAL(V::match(ref, now, I, translation, {}, 4, {}, &s).size() <= 4 && s.attempted <= 4);
  CHECK_VISUAL(V::create(wall.image, camera, wall.points, black, 128, wall.rings, &s).tracks.empty());
  CHECK_VISUAL(V::create(wall.image, camera, wall.points, {}, 3, wall.rings, &s).tracks.size() <= 3 && s.attempted <= 3);
  CHECK_VISUAL(V::create(wall.image, camera, wall.points, {}, 128, {}, &s).tracks.empty() && s.invalid);
  // A single textured cell containing either a support hole or a finite plane
  // ending inside the tracking patch. Keep the texture identical in all cases.
  cv::Mat tile = cv::Mat::zeros(40, 40, CV_8U);
  const cv::Rect roi(17, 17, 7, 7);
  wall.image(roi).copyTo(tile(roi));
  auto fit_cell = [&](int variant) {
    std::vector<P> points;
    std::vector<int> rings;
    for (int v=0; v<40; v+=5) for (int u=0; u<40; u+=5) {
      if (variant == 1 && u>3 && u<35 && v>3 && v<35) continue;
      if (variant == 2 && u>21) continue;
      points.emplace_back(4.*(u-camera.cx)/camera.fx, 4.*(v-camera.cy)/camera.fy, 4.);
      rings.push_back(v/5);
    }
    return V::create(tile, camera, points, {}, 1, rings, &s);
  };
  CHECK_VISUAL(!fit_cell(0).tracks.empty());
  CHECK_VISUAL(fit_cell(1).tracks.empty() && s.support);
  CHECK_VISUAL(fit_cell(2).tracks.empty() && s.support);
  auto one_ring = wall;
  std::fill(one_ring.rings.begin(), one_ring.rings.end(), 0);
  CHECK_VISUAL(one_ring.reference(&s).tracks.empty() && s.support);
  auto behind = wall;
  for (auto& p : behind.points) p *= -1.;
  CHECK_VISUAL(behind.reference().tracks.empty());
  auto grazing = wall;
  for (auto& p : grazing.points) {
    const double x = p.x() / p.z();
    if (x <= .03 || x >= .15) p = P::Zero();
    else p *= .4 / p.x();
  }
  CHECK_VISUAL(grazing.reference(&s).tracks.empty() && s.support);

  auto occluders = wall.points;
  for (auto& p : occluders) p *= .5;
  CHECK_VISUAL(V::match(ref, now, I, translation, {}, 128, occluders, &s).empty() && s.occluded);
  cv::Mat mask(now.size(), CV_8U, cv::Scalar(255));
  mask.colRange(0, 160).setTo(0);
  const auto partial = V::match(ref, now, I, translation, mask, 128, {}, &s);
  CHECK_VISUAL(!partial.empty() && s.masked);
  for (const auto& match : partial) CHECK_VISUAL(match.observed.x() > 160.);

  cv::Mat dynamic = now.clone();
  wall.shifted(-28., 4.).colRange(0, 110).copyTo(dynamic.colRange(0, 110));
  const auto reliable = V::match(ref, dynamic, I, translation, {}, 128, {}, &s);
  CHECK_VISUAL(!reliable.empty() && s.inconsistent);
  for (const auto& match : reliable) CHECK_VISUAL(match.observed.x() > 100.);

  Wall tiled;
  for (int y=0; y<tiled.image.rows; y+=40) for (int x=0; x<tiled.image.cols; x+=40) {
    cv::Mat region = tiled.image(cv::Rect(x, y, 40, 40));
    cv::repeat(region(cv::Rect(0, 0, 8, 8)).clone(), 5, 5, region);
  }
  const auto repeated = tiled.reference(&s);
  const auto rejected = V::match(repeated, tiled.shifted(), I, translation, {}, 128, {}, &s);
  CHECK_VISUAL(rejected.empty() && s.ambiguous);
  // Repeated lamps can be farther apart than the local LK/NCC search.
  Wall lamps;
  cv::repeat(lamps.image(cv::Rect(0, 0, 40, 40)).clone(), 6, 8, lamps.image);
  const auto distant = lamps.reference();
  CHECK_VISUAL(distant.tracks.size() >= 4);
  CHECK_VISUAL(V::match(distant, lamps.shifted(), I, translation, {}, 128, {}, &s).empty() && s.ambiguous);

  auto doubled = ref;
  doubled.tracks.insert(doubled.tracks.end(), ref.tracks.begin(), ref.tracks.end());
  const auto unique = V::match(ref, now, I, translation, {}, 128);
  const auto dedup = V::match(doubled, now, I, translation, {}, 128, {}, &s);
  CHECK_VISUAL(!unique.empty() && dedup.size() == unique.size() && s.duplicate);

  cv::Mat fixed_image = now.clone();
  wall.image.colRange(0, 100).copyTo(fixed_image.colRange(0, 100));
  cv::Mat history;
  for (int j = 0; j < 4; ++j) {
    const auto visible = V::match(ref, fixed_image, I, translation, {}, 128, {}, &s, history);
    CHECK_VISUAL(!visible.empty());
    history = s.next_stationary;
  }
  CHECK_VISUAL(s.fixed && !history.empty());
  CHECK_VISUAL(V::match(ref, wall.image, I, P::Zero(), {}, 128, {}, &s, history).empty());
  CHECK_VISUAL(cv::norm(history, s.next_stationary, cv::NORM_INF) == 0.);
}
