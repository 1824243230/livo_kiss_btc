#include "offline_export.h"
#include <fstream>
#include "loop_map_export.h"
#include "test_support.h"
#include <pcl/io/pcd_io.h>
#include <cstdlib>
#include <future>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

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

namespace offline_export_test {
using namespace sa_offline;
struct Motion {
  Recording r;
  Solution solution;
  Motion() {
    r.input.stop=1200000000;
    r.input.calibration="unit";
    r.rig.max_range=40;
    r.rig.imu_lidar.translation()=Vec3(.1,-.2,.05);
    for(int i=0;i<=100;i++)
      r.imu.push_back({100000000+i*10000000LL,Vec3(0,0,.2),-r.rig.gravity});
    for(int i=0;i<3;++i) {
      sa_offline::State s;
      s.stamp=s.header=i==0 ? 100000000 : i==1 ? 500000000 : 1100000000;
      s.tum=i==0 ? "0.100000000" : i==1 ? "0.500000000" : "1.100000000";
      s.v=Vec3(1.2,0,0); s.admitted=i!=1;
      if(i==2) {
        s.p.x()=1.4; s.q=Quat(Eigen::AngleAxisd(.7,Vec3::UnitZ()));
      }
      r.frames.push_back(s);
      if(i!=1) solution.states.push_back(s);
    }
    sa_offline::Report report;
    report.converged=true;
    solution.iterations.push_back(report);
    r.scans={{90000000,{}},{600000000,{}}};
    for(int t:{0,280000000,430000000})
      r.scans[0].points.push_back({{3,.1f,0},1,t});
    for(int t:{26000000,490000000,510000000})
      r.scans[1].points.push_back({{2,1,0},1,t});
    r.points=6;
  }
};

void RedeskewAtPointTime() {
  Motion m;
  int seen=0;
  auto counts=reconstruct(m.r,m.solution,[&](const Source& source,Time stamp,const Vec3& world,float){
    const double u=(stamp-100000000)*1.e-9;
    const Vec3 raw=source.stamp==90000000 ? Vec3(3,.1,0) : Vec3(2,1,0);
    const Vec3 reference=Vec3(1.2*u+.2*u*u*(3-2*u),0,0)+
        Eigen::AngleAxisd(.7*u,Vec3::UnitZ())*(raw+Vec3(.1,-.2,.05));
    REQUIRE((world-reference).norm()<1.e-4);
    ++seen;
  });
  REQUIRE(seen==3 && counts.scans.size()==2);
  REQUIRE(counts.scans[0].early==1 && counts.scans[0].restricted==1 && counts.scans[0].kept==1);
  REQUIRE(counts.scans[1].late==1 && counts.scans[1].kept==2 && counts.frames[1].kept==0);
  Motion cuts;
  cuts.r.scans={{100000000,{{{2,1,0},1,0},{{2,1,0},1,400000000},{{2,1,0},1,1000000000}}}};
  auto byCut=reconstruct(cuts.r,cuts.solution,[](const Source&,Time t,const Vec3&,float){
    REQUIRE(t==500000000);
  });
  REQUIRE(byCut.frames[1].restricted==1 && byCut.frames[2].kept==1 && byCut.scans[0].late==1);
  m.r.input.stop=1110000000;
  bool denied=false;
  try {reconstruct(m.r,m.solution,[](const Source&,Time,const Vec3&,float){});}
  catch(const std::exception&) {denied=true;}
  REQUIRE(denied);
  // Two approved instants supply the same voxel. A weak posterior still
  // blocks reinstatement until both states bracketing the sample are trusted.
  Motion review;
  auto extra=review.r.frames.back();
  extra.stamp=extra.header=700000000;
  review.r.frames.insert(review.r.frames.begin()+2,extra);
  review.r.scans={{100000000,{}}};
  for(int offset:{0,400000000,400000000,700000000,700000000,700000000}) {
    const double u=offset*1.e-9;
    const Vec3 world(3.12,.1,.1);
    const Vec3 raw=Eigen::AngleAxisd(-.7*u,Vec3::UnitZ())*
                   (world-Vec3(1.2*u+.2*u*u*(3-2*u),0,0))-Vec3(.1,-.2,.05);
    review.r.scans.front().points.push_back({raw.cast<float>(),1,offset});
  }
  auto replay=[&]{
    return reconstruct(review.r,review.solution,[](const Source&,Time,const Vec3&,float){}).frames.at(1);
  };
  REQUIRE(replay().restricted==1);
  review.solution.iterations.back().trusted={100000000,1100000000};
  REQUIRE(replay().rechecked==1);
}

void PublishCompleteMapOnly() {
  Files files;
  Motion m;
  const auto old=files.directory/"old";
  auto& input=m.r.input;
  input.paths["trajectory"]=files.directory/"raw.tum";
  {
    std::ofstream out(input.paths["trajectory"]);
    for(const auto& frame:m.r.frames) out<<frame.tum<<" 0 0 0 0 0 0 1\n";
  }
  input.hashes["trajectory"]=sha256(input.paths["trajectory"]);
  for(int i=0;i<800;++i)
    m.r.scans[1].points.push_back({{3.f+(i%30)*.5f,(i/30)*.5f,.2f*(i%7)},10,120000000});
  m.r.points+=800;
  publish(m.r,m.solution,old);
  const auto before=sha256(old/"offline_summary.yaml");
  const auto cloud=sha256(old/"optimized_map.pcd");
  verify(old);
  const auto target=files.directory/"new";
  auto reject=[&](auto op) {
    bool caught=false;
    try {op();} catch(const std::exception&) {caught=true;}
    REQUIRE(caught && !std::filesystem::exists(target));
    REQUIRE(sha256(old/"offline_summary.yaml")==before && sha256(old/"optimized_map.pcd")==cloud);
  };
  bool reached=false;
  reject([&]{publish(m.r,m.solution,target,[&](const Path&){reached=true;throw std::runtime_error("interrupted");});});
  REQUIRE(reached);
  reject([&]{publish(m.r,m.solution,old);});
  reject([&]{publish(m.r,m.solution,target,[](const Path& staged){
    std::ofstream(staged/"optimized_map.pcd.yaml",std::ios::app)<<"gravity: [0,0,0]\n";
  });});
  m.r.scans.clear(); m.r.points=0;
  reject([&]{publish(m.r,m.solution,target);});
}
void GuardedExport() {
  Files files;
  Motion m;
  auto& r=m.r;
  auto& input=r.input;
  input.paths["trajectory"]=files.directory/"raw.tum";
  {
    std::ofstream out(input.paths["trajectory"]);
    for(const auto& frame:r.frames) out<<frame.tum<<" 0 0 0 0 0 0 1\n";
  }
  input.hashes["trajectory"]=sha256(input.paths["trajectory"]);
  r.profile={"C1",sha256Bytes("{\"variant\":\"C1\"}")};
  r.origin.first=10000000; r.origin.last=50000000; r.origin.minimum=4; r.origin.duration=.04;
  for(int i=9;i>=1;i--) r.imu.insert(r.imu.begin(),{i*10000000,Vec3::Zero(),-r.rig.gravity});
  calibrateImu(r);
  m.solution.iterations.front().inertial=1;
  m.solution.iterations.front().plane=4;
  const auto first=m.solution.iterations.front();
  m.solution.iterations.push_back(first);
  for(int i=0;i<800;++i)
    r.scans[1].points.push_back({{3.f+(i%30)*.5f,(i/30)*.5f,.2f*(i%7)},10,120000000});
  r.points+=800;
  r.rig.max_range=150;
  for(Time stamp:{700000000,800000000,900000000}) {
    Scan scan{stamp,{}};
    for(int i=0;i<48;i++) {
      const double u=(stamp-100000000)*1.e-9;
      const Vec3 world(35.1+.15*(i/3%4),1.1+.15*(i/12),1.1+(i%3?.05:0));
      const Vec3 raw=Eigen::AngleAxisd(-.7*u,Vec3::UnitZ())*
                     (world-Vec3(1.2*u+.2*u*u*(3-2*u),0,0))-Vec3(.1,-.2,.05);
      scan.points.push_back({raw.cast<float>(),10,0});
      ++r.points;
    }
    r.scans.push_back(scan);
  }
  const auto target=files.directory/"new";
  publish(r,m.solution,target);
  REQUIRE(std::filesystem::exists(target/"holdout.csv"));
  const auto cli=std::filesystem::read_symlink("/proc/self/exe").parent_path()/"offline_mapping";
  auto checkProcess=[&] {
    const auto id=fork();
    REQUIRE(id>=0);
    if(!id) {execl(cli.c_str(),cli.c_str(),"--verify",target.c_str(),nullptr); _exit(127);}
    int status;
    REQUIRE(waitpid(id,&status,0)==id && WIFEXITED(status));
    return WEXITSTATUS(status);
  };
  REQUIRE(checkProcess()==0);
  std::ifstream held(target/"holdout.csv");
  std::string line;
  std::getline(held,line);
  size_t count=0;
  while(std::getline(held,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    Time source,reference;
    size_t index;
    double residual;
    REQUIRE(bool(row>>source>>index>>reference>>residual));
    REQUIRE(source!=reference && index%3 && std::abs(residual-.05)<1.e-4);
    ++count;
  }
  REQUIRE(count==96);
  auto restored=readKeyframes(target);
  Curve replay(restored,r.imu,r.rig.gravity);
  size_t checked=0;
  reconstruct(r,m.solution,[&](const Source& src,Time stamp,const Vec3& world,float) {
    if(src.stamp<700000000) return;
    const size_t i=src.index;
    const Vec3 reference(35.1+.15*(i/3%4),1.1+.15*(i/12),1.1+(i%3?.05:0));
    const auto pose=replay.at(stamp);
    const auto& point=r.scans.at(2+(src.stamp-700000000)/100000000).points.at(i);
    REQUIRE((world-reference).norm()<1.e-4);
    REQUIRE((pose.p+pose.q*(r.rig.imu_lidar*point.xyz.cast<double>())-world).norm()<1.e-4);
    ++checked;
  });
  REQUIRE(checked==144);
  const auto digest=sha256(target/"optimized_map.pcd");
  auto reject=[&](const Solution& s,const std::string& name) {
    bool refused=false;
    auto dir=files.directory/name;
    try {publish(r,s,dir);} catch(const std::exception&) {refused=true;}
    REQUIRE(refused && !std::filesystem::exists(dir));
    REQUIRE(sha256(target/"optimized_map.pcd")==digest);
    REQUIRE(sha256(input.paths["trajectory"])==input.hashes["trajectory"]);
  };
  auto changed=m.solution;
  changed.iterations[0].laser_support[700000000]={false,true};
  reject(changed,"overlap");
  changed=m.solution;
  changed.iterations.back().inertial=0;
  reject(changed,"disconnected");
  auto original=r.scans;
  r.scans.resize(3);
  r.points-=96;
  reject(m.solution,"self_only");
  r.scans=original; r.points+=96;
  for(size_t j=2;j<r.scans.size();j++) for(size_t i=0;i<48;i++)
    if(i%3) r.scans[j].points[i].xyz.z()+=.60f;
  reject(m.solution,"residual");
  r.scans=original;
  const auto interrupted=files.directory/"interrupted";
  bool reached=false;
  try {publish(r,m.solution,interrupted,[&](const Path&){reached=true;throw std::runtime_error("interrupt");});}
  catch(const std::exception&) {}
  REQUIRE(reached && !std::filesystem::exists(interrupted));
  std::ofstream(target/"holdout.csv",std::ios::app)<<"corrupt\n";
  REQUIRE(checkProcess()==1);
}

} // namespace offline_export_test

int main(int argc,char** argv) {
  return test_support::run(argc,argv,{{"RedeskewAtPointTime",offline_export_test::RedeskewAtPointTime},
    {"PublishCompleteMapOnly",offline_export_test::PublishCompleteMapOnly},
    {"GuardedExport",offline_export_test::GuardedExport},
    {"LatestMapFullyWritten",latestMapFullyWritten},
    {"WriterErrorPreservesMap",writerErrorPreservesMap}});
}
