#include "scan_voxel_grid.h"
#include "test_support.h"
#include <limits>

namespace {
using Point=pcl::PointXYZINormal;
using Cloud=pcl::PointCloud<Point>;

Point point(float x,float y,float z,float id) {
  Point p{};
  p.x=x;p.y=y;p.z=z;p.intensity=id;
  p.normal_x=1.f;p.normal_y=0.f;p.normal_z=0.f;p.curvature=id+1.f;
  return p;
}

void MeasuredReturnAndSwitch() {
  Cloud::Ptr scan(new Cloud);
  scan->header.frame_id="lidar";
  scan->push_back(point(.125f,.5f,.5f,1));
  scan->push_back(point(.625f,.5f,.5f,2));
  yh_livo::ScanVoxelGrid filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(1,1,1);
  Cloud out;
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].x==.375f);
  filter.setClosestToCenter(true);
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].x==.625f);
  REQUIRE(out[0].intensity==2 && out[0].curvature==3 && out[0].normal_x==1);
  REQUIRE(out.header.frame_id=="lidar");
  filter.setClosestToCenter(false);
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].x==.375f);
}

void FloorBoundariesAndOrder() {
  Cloud::Ptr scan(new Cloud);
  scan->push_back(point(0,0,1,6));
  scan->push_back(point(-1,0,0,2));
  scan->push_back(point(1,0,0,4));
  scan->push_back(point(-1.125f,0,0,1));
  scan->push_back(point(-5,1,0,5));
  scan->push_back(point(0,0,0,3));
  scan->push_back(point(-.125f,.5f,.5f,7));
  yh_livo::ScanVoxelGrid filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(1,1,1);
  filter.setClosestToCenter(true);
  Cloud out;
  filter.filter(out);
  REQUIRE(out.size()==6);
  REQUIRE(out[0].intensity==1 && out[1].intensity==7);
  for(int i=2;i<6;++i) REQUIRE(out[i].intensity==i+1);
  filter.setMinimumPointsNumberPerVoxel(2);
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].intensity==7);
}

void AnisotropicDistanceAndTie() {
  Cloud::Ptr scan(new Cloud);
  // The y offset is smaller in cell units but larger in metres.
  scan->push_back(point(.5f,2.5f,.5f,1));
  scan->push_back(point(.75f,2.f,.5f,2));
  scan->push_back(point(.25f,2.f,.5f,3));
  yh_livo::ScanVoxelGrid filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(1,4,1);
  filter.setClosestToCenter(true);
  Cloud out;
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].intensity==2);
  std::swap((*scan)[1],(*scan)[2]);
  filter.filter(out);
  REQUIRE(out.size()==1 && out[0].intensity==3);
}

void InvalidAndWideScan() {
  Cloud::Ptr scan(new Cloud);
  scan->push_back(point(std::numeric_limits<float>::quiet_NaN(),0,0,1));
  scan->push_back(point(0,0,std::numeric_limits<float>::infinity(),2));
  yh_livo::ScanVoxelGrid filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(.25f,.25f,.25f);
  filter.setClosestToCenter(true);
  Cloud out;
  filter.filter(out);
  REQUIRE(out.empty() && out.is_dense && out.width==0 && out.height==1);
  scan->push_back(point(1e10f,0,0,3));
  scan->push_back(point(-1e10f,0,0,4));
  filter.filter(out);
  REQUIRE(out.size()==2 && out[0].intensity==4 && out[1].intensity==3);
  scan->push_back(point(1e25f,0,0,5));
  bool overflow=false;
  try { filter.filter(out); }
  catch(const std::overflow_error&) { overflow=true; }
  REQUIRE(overflow);
}
} // namespace

int main(int argc,char** argv) {
  return test_support::run(argc,argv,{
    {"MeasuredReturnAndSwitch",MeasuredReturnAndSwitch},
    {"FloorBoundariesAndOrder",FloorBoundariesAndOrder},
    {"AnisotropicDistanceAndTie",AnisotropicDistanceAndTie},
    {"InvalidAndWideScan",InvalidAndWideScan}
  });
}
