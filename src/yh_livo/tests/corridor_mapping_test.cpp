// SPDX-License-Identifier: GPL-2.0-only
#include "corridor_mapping.h"
#include <iostream>
#include <filesystem>
#include <limits>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { std::cerr << #expr << " at " << __LINE__ << '\n'; return 1; } } while(0)

namespace {
template<typename F> bool rejects(F action) {
  try { action(); } catch (const std::exception&) { return true; }
  return false;
}

int checkScanRetry() {
  using namespace Eigen;
  const auto path = std::filesystem::temp_directory_path() /
      ("yh-corridor-retry-" + std::to_string(::getpid()));
  CHECK(std::filesystem::create_directory(path));
  yh_livo::CorridorMapping map(.15,path.string(),true);
  const auto I = Isometry3d::Identity();
  map.commit(1,StatesGroup(),I,false);
  PointType p{};
  p.x=.01f; p.intensity=1;
  PointCloudXYZI cloud;
  cloud.push_back(p); cloud.push_back(p);
  cloud[1].x=NAN;
  CHECK(rejects([&]{map.insert(1,cloud,I,true);}));
  CHECK(map.cloud().empty());
  cloud[1].x=std::numeric_limits<float>::max();
  CHECK(rejects([&]{map.insert(1,cloud,I,true);}));
  CHECK(map.cloud().empty());
  cloud[1].x=.09f; cloud[1].intensity=NAN;
  CHECK(rejects([&]{map.insert(1,cloud,I,true);}));
  cloud[1].intensity=3;
  auto bad=I;
  bad.linear()(2,2)=-1.;
  CHECK(rejects([&]{map.insert(1,cloud,bad,true);}));
  CHECK(map.cloud().empty());
  CHECK(map.insert(1,cloud,I,true).size()==2);
  map.commit(2,StatesGroup(),I,false);
  CHECK(map.insert(2,cloud,I,false).empty());
  const auto result=map.cloud();
  CHECK(result.size()==1 && std::abs(result[0].x-.05)<1e-6 && result[0].intensity==2);
  map.save();
  // One accepted slice plus one blocked header. No data from failed attempts.
  CHECK(std::filesystem::file_size(path/"corridor_frames.bin")==2*12+2*3*4);
  CHECK(rejects([&]{map.commit(3,StatesGroup(),I,false);}));
  std::filesystem::remove_all(path);
  return 0;
}

int checkInvalidState() {
  using namespace Eigen;
  yh_livo::CorridorMapping map(.15);
  StatesGroup local;
  Isometry3d I=Isometry3d::Identity(), bad=I;
  bad.matrix()(3,0)=1.;
  CHECK(rejects([&]{map.commit(1,local,bad,false);}));
  local.rot_end(0,0)=-1.;
  CHECK(rejects([&]{map.commit(1,local,I,false);}));
  local=StatesGroup();
  local.vel_end.y()=NAN;
  CHECK(rejects([&]{map.commit(1,local,I,false);}));
  local=StatesGroup();
  local.pos_end.x()=-std::numeric_limits<double>::max();
  bad=I;
  bad.translation().x()=std::numeric_limits<double>::max();
  CHECK(rejects([&]{map.commit(1,local,bad,false);}));
  CHECK(map.mapFromLocal().isApprox(I) && map.state().pos_end.isZero());
  map.commit(1,StatesGroup(),I,false);
  return 0;
}
}  // namespace

int main() {
  int errors=checkScanRetry();
  errors+=checkInvalidState();
  CHECK(!errors);
  using namespace Eigen;
  const M3D C = AngleAxisd(M_PI/2, V3D::UnitZ()).toRotationMatrix();
  StatesGroup local;
  local.pos_end = V3D(2,0,0);
  local.rot_end = AngleAxisd(.2,V3D::UnitY()).toRotationMatrix();
  local.vel_end = V3D::UnitX();
  local.bias_a = V3D(1,2,3);
  local.gravity = V3D(1,0,-9);
  local.cov.setIdentity();
  local.cov(3,13) = local.cov(13,3) = .2;
  local.cov(0,7) = local.cov(7,0) = .1;
  Isometry3d pose = Isometry3d::Identity();
  pose.linear() = C*local.rot_end;
  pose.translation() = V3D(8,9,10);
  for (bool left : {false,true}) {
    yh_livo::CorridorMapping map(.15);
    map.commit(1,local,pose,left);
    const auto& s = map.state();
    CHECK(s.pos_end.isApprox(pose.translation()) && s.rot_end.isApprox(pose.linear()));
    CHECK((map.mapFromLocal()*local.pos_end).isApprox(s.pos_end));
    CHECK(s.vel_end.isApprox(V3D::UnitY()) && s.gravity.isApprox(C*local.gravity));
    CHECK(s.bias_a == local.bias_a && s.bias_g == local.bias_g);
    CHECK(std::abs(s.cov(4,13)-.2)<1e-10 && std::abs(s.cov(left?1:0,8)-.1)<1e-10);
    CHECK(s.cov.isApprox(s.cov.transpose()) && local.cov(3,13)==.2);
    PointCloudXYZI input;
    PointType p{};
    p.x=1; p.intensity=2; input.push_back(p); input.push_back(p);
    Isometry3d extr = Isometry3d::Identity();
    extr.linear()=C; extr.translation()=V3D::UnitY();
    const auto scan=map.insert(1,input,extr,true);
    CHECK(scan.size()==2 && map.cloud().size()==1);
    CHECK(scan[0].getVector3fMap().cast<double>().isApprox(pose*(extr*V3D::UnitX()),1e-6));
    bool rejected=false;
    try { map.insert(1,input,extr,true); } catch(const std::logic_error&) { rejected=true; }
    CHECK(rejected);
    rejected=false;
    try { map.commit(1,local,pose,left); } catch(const std::logic_error&) { rejected=true; }
    CHECK(rejected);
    pose.translation().x()+=2;
    map.commit(2,local,pose,left);
    CHECK(map.insert(2,input,extr,false).empty() && map.cloud().size()==1);
    CHECK(map.cloud()[0].getVector3fMap()==scan[0].getVector3fMap());
    Isometry3d bad=pose;
    bad.linear()(0,0)=NAN;
    rejected=false;
    try { map.commit(3,local,bad,left); } catch(const std::invalid_argument&) { rejected=true; }
    CHECK(rejected && map.state().pos_end==pose.translation());
  }
}
