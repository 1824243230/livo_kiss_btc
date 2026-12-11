#include "loop_map_export.h"
#include "test_support.h"
#include <pcl/io/pcd_io.h>
#include <cstdlib>
#include <future>

using namespace sa_loop;
using namespace std::chrono_literals;
namespace {
struct Files {
  Files() {
    char pattern[] = "/tmp/sa-livo-map-export-XXXXXX";
    const char* created = mkdtemp(pattern);
    if (!created) throw std::runtime_error("cannot create temporary directory");
    directory = created;
    local = directory/"input.pcd";
    output = directory/"optimized_map.pcd";
    Cloud points;
    pcl::PointXYZI point;
    point.x = 1; point.y = 2; point.z = 3; point.intensity = 42;
    points.push_back(point);
    REQUIRE(pcl::io::savePCDFileBinary(local.string(),points)==0);
  }
  ~Files() { std::error_code error; std::filesystem::remove_all(directory,error); }
  MapSnapshot snapshot(unsigned version) const {
    MapSnapshot result;
    result.header.seq = version;
    Pose pose = Pose::Identity();
    pose.translation().x() = version;
    result.submaps.push_back({local.string(),pose,false});
    return result;
  }
  std::filesystem::path directory, local, output;
};

void latestMapFullyWritten() {
  Files files;
  std::promise<void> first, resume;
  auto release = resume.get_future();
  std::vector<unsigned> published;
  LoopMapExporter exporter(files.output,.2,[&](const auto& header,const Cloud& map){
    if (header.seq==1) {
      first.set_value();
      REQUIRE(release.wait_for(5s)==std::future_status::ready);
    }
    Cloud disk;
    REQUIRE(pcl::io::loadPCDFile(files.output.string(),disk)==0);
    REQUIRE(map.size()==1 && disk.size()==1);
    REQUIRE(map.front().x==1+header.seq && disk.front().x==map.front().x);
    REQUIRE(disk.front().intensity==42);
    published.push_back(header.seq);
  });
  exporter.submit(files.snapshot(1));
  REQUIRE(first.get_future().wait_for(5s)==std::future_status::ready);
  exporter.submit(files.snapshot(2));
  exporter.submit(files.snapshot(3));
  auto finished=std::async(std::launch::async,[&]{exporter.finish();});
  const auto while_blocked=finished.wait_for(25ms);
  resume.set_value();
  finished.get();
  REQUIRE(while_blocked==std::future_status::timeout);
  REQUIRE((published==std::vector<unsigned>{1,3}));
  REQUIRE(!std::filesystem::exists(files.output.string()+".part"));
}

void writerErrorPreservesMap() {
  Files files;
  std::filesystem::copy_file(files.local,files.output);
  // A directory at the temporary filename forces the actual PCD writer to fail.
  std::filesystem::create_directory(files.output.string()+".part");
  bool published=false, failed=false;
  LoopMapExporter exporter(files.output,.2,[&](const auto&,const Cloud&){published=true;});
  exporter.submit(files.snapshot(7));
  try { exporter.finish(); } catch(const std::exception&) { failed=true; }
  REQUIRE(failed && !published);
  Cloud previous;
  REQUIRE(pcl::io::loadPCDFile(files.output.string(),previous)==0);
  REQUIRE(previous.size()==1 && previous.front().x==1);
}
}

int main(int argc,char** argv) {
  return test_support::run(argc,argv,{{"LatestMapFullyWritten",latestMapFullyWritten},
    {"WriterErrorPreservesMap",writerErrorPreservesMap}});
}
