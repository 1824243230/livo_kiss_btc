#include "sparse_plane_match.h"
#include "test_support.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using Point = Eigen::Vector3d;
using namespace yh_livo;
const Point origin(-2., 0., 0.);

SparsePlaneSource source(const Point& center, double tilt = 0.) {
  SparsePlaneSource scan;
  scan.reserve(9);
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      scan.add(center + Point(x * .1, y * .1, x * .1 * tilt));
  return scan;
}

SparsePlaneTarget target(const Point& center) {
  SparsePlaneTarget map;
  map.addVoxel({center + Point(-.12,-.12,0), center + Point(.12,-.12,0),
                center + Point(0,.12,0)}, center);
  return map;
}

void planarMatch() {
  // Source straddles grid boundaries on both sides of zero.
  const Point query = origin + Point(0,0,.02);
  const auto map = target(origin);
  SparsePlaneMatch match;
  REQUIRE(source(query).match(query, map, match));
  REQUIRE(std::abs(match.normal.norm() - 1.) < 1e-12);
  REQUIRE(std::abs(match.normal.z()) > .999999);
  REQUIRE(std::abs(match.normal.dot(query) + match.d - match.residual) < 1e-12);
  REQUIRE(std::abs(std::abs(match.residual) - .02) < 1e-12);
  REQUIRE(match.lambda_min >= 0. && match.lambda_min < 1e-12);
  REQUIRE(match.plane_var.allFinite());
  REQUIRE(match.plane_var.isApprox(match.plane_var.transpose()));
  Eigen::Matrix<double,6,1> jacobian;
  jacobian << query - match.center, -match.normal;
  const double flat_variance = jacobian.dot(match.plane_var * jacobian);
  REQUIRE(flat_variance > 0.);
  REQUIRE(source(query, .12).match(query, map, match));
  REQUIRE(jacobian.dot(match.plane_var * jacobian) > flat_variance);
}

void representatives() {
  std::vector<Point> points = {{0.,.1,0.}, {.1,0.,0.}, {-.1,0.,0.}, {0.,-.1,0.},
                               {0.,0.,.19}, {0.,0.,.25}, {0.,0.,.3}, {.1,0.,0.}};
  SparsePlaneTarget map;
  map.addVoxel(points, Point::Zero());
  REQUIRE(map.size() == 4);
  std::reverse(points.begin(), points.end());
  map.addVoxel(points, Point::Zero());
  REQUIRE(map.size() == 4);
  SparsePlaneMatch match;
  REQUIRE(source(Point::Zero()).match(Point::Zero(), map, match));
  REQUIRE(match.center.norm() < 1e-12);
  REQUIRE(std::abs(match.normal.z()) > .999999);
}

void rejectDegeneracy() {
  const auto scan = source(Point::Zero());
  SparsePlaneMatch match;
  SparsePlaneTarget map;
  map.addVoxel({{.1,0.,0.}, {.1,0.,0.}, {-.1,0.,0.}}, Point::Zero());
  REQUIRE(map.size() == 2);
  REQUIRE(!scan.match(Point::Zero(), map, match));
  map.addVoxel({{-.2,0.,0.}, {-.22,.00001,0.}}, Point::Zero());
  REQUIRE(!scan.match(Point::Zero(), map, match));
  SparsePlaneTarget volume;
  volume.addVoxel({{.1,.1,.1}, {.1,-.1,-.1}, {-.1,.1,-.1}, {-.1,-.1,.1}}, Point::Zero());
  REQUIRE(!scan.match(Point::Zero(), volume, match));
  SparsePlaneSource line;
  for (int i=-4; i<=4; ++i) line.add(Point(.05*i,0,0));
  REQUIRE(!line.match(Point::Zero(), target(Point::Zero()), match));
  REQUIRE(!source(origin, 1.).match(origin, target(origin), match));
}

void rejectDistanceAndInvalid() {
  SparsePlaneMatch match;
  const auto scan = source(origin);
  REQUIRE(!scan.match(origin, target(origin + Point(0,0,.14)), match));
  REQUIRE(!scan.match(origin, target(origin + Point(.44,0,0)), match));
  const Point invalid(std::numeric_limits<double>::quiet_NaN(),0,0);
  SparsePlaneSource bad;
  bad.add(invalid);
  bad.add(Point::Constant(1e100));
  REQUIRE(!bad.match(origin, target(origin), match));
  REQUIRE(!scan.match(invalid, target(origin), match));
  REQUIRE(!scan.match(Point::Constant(1e100), target(origin), match));
}

void rigidTransformConsistency() {
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(.93, Point(1.,-2.,3.).normalized()).toRotationMatrix();
  const Point translation(1024.,-513.,46.);
  const Point query(.025,0.,.03);
  const Point moved = rotation*query + translation;
  SparsePlaneMatch a,b;
  REQUIRE(source(query,.08).match(query, target(Point::Zero()), a));
  SparsePlaneSource scan;
  for (int i=-1; i<=1; ++i)
    for (int j=-1; j<=1; ++j)
      scan.add(moved + rotation*Point(.1*i,.1*j,.008*i));
  SparsePlaneTarget map;
  map.addVoxel({translation + rotation*Point(-.12,-.12,0),
                translation + rotation*Point(.12,-.12,0),
                translation + rotation*Point(0,.12,0)}, translation);
  REQUIRE(scan.match(moved, map, b));
  REQUIRE(std::abs((rotation*a.normal).dot(b.normal)) > .999999);
  REQUIRE(std::abs(std::abs(a.residual)-std::abs(b.residual)) < 1e-10);
  Eigen::Matrix<double,6,1> ja,jb;
  ja << query - a.center, -a.normal;
  jb << moved - b.center, -b.normal;
  REQUIRE(std::abs(ja.dot(a.plane_var*ja)-jb.dot(b.plane_var*jb)) < 1e-10);
}
} // namespace

int main(int argc, char** argv) {
  return test_support::run(argc, argv, {{"projected_covariance",planarMatch},
                                      {"rigid_transform",rigidTransformConsistency},
                                      {"representatives",representatives},
                                      {"reject_degeneracy",rejectDegeneracy},
                                      {"reject_distance_and_invalid",rejectDistanceAndInvalid}});
}
