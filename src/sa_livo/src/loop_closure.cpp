#include "loop_closure.h"
#include "loop_map_export.h"
#include "btc_place_index.h"
#include <btc.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/String.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_broadcaster.h>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <chrono>
#include <algorithm>
#include <cstdlib>

namespace sa_loop {
namespace {
using Clock=std::chrono::steady_clock;
double milliseconds(Clock::time_point t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}
ros::Time stamp(double t){ros::Time value;value.fromSec(t);return value;}
geometry_msgs::Pose poseMessage(const Pose &p) {
  geometry_msgs::Pose m;const Eigen::Quaterniond q(p.linear());
  m.position.x=p.translation().x();m.position.y=p.translation().y();m.position.z=p.translation().z();
  m.orientation.x=q.x();m.orientation.y=q.y();m.orientation.z=q.z();m.orientation.w=q.w();return m;
}
void require(bool condition,const std::string &message){if(!condition) throw std::invalid_argument(message);}
}
LoopConfig loadLoopConfig(const ros::NodeHandle &node,const std::string &out,bool offline) {
  LoopConfig c;c.output_dir=out;c.offline=offline;
  node.param("loop_closure/enabled",c.enabled,false);
  node.param("loop_closure/btc_enabled",c.btc_enabled,true);
  node.param("loop_closure/multi_source_en",c.multi_source_en,false);
  node.param("loop_closure/btc_config",c.btc_config,std::string());
  node.param("loop_closure/btc_place_config",c.btc_place_config,std::string());
  node.param("loop_closure/queue_limit",c.queue_limit,32);
  node.param("loop_closure/submap_seconds",c.submap_seconds,1.0);
  node.param("loop_closure/submap_distance",c.submap_distance,2.0);
  node.param("loop_closure/submap_angle_deg",c.submap_angle_deg,20.0);
  node.param("loop_closure/voxel",c.voxel,.2);
  node.param("loop_closure/exclusion_seconds",c.exclusion_seconds,30.0);
  node.param("loop_closure/min_btc_score",c.min_btc_score,.5);
  node.param("loop_closure/min_triangles",c.min_triangles,6);
  node.param("loop_closure/consistency_distance",c.consistency_distance,.5);
  node.param("loop_closure/consistency_angle_deg",c.consistency_angle_deg,5.0);
  node.param("loop_closure/max_anchor_distance_m",c.max_anchor_distance_m,0.);
  node.param("loop_closure/proximity_radius_m",c.proximity_radius_m,0.);
  require(std::isfinite(c.proximity_radius_m) && c.proximity_radius_m>=0., "Invalid loop proximity radius");
  require(std::isfinite(c.max_anchor_distance_m) && c.max_anchor_distance_m>=0.,
          "Invalid loop anchor distance");
  node.param("loop_closure/btc_similarity",c.btc_similarity,-1.);
  node.param("loop_closure/btc_side_tolerance",c.btc_side_tolerance,-1.);
  node.param("loop_closure/btc_track_seconds",c.btc_track_seconds,0.);
  node.param("loop_closure/dense_btc",c.dense_btc,false);
  node.param("loop_closure/btc_common_axes",c.btc_common_axes,false);
  node.param("loop_closure/dense_corner_proposals",c.dense_corner_proposals,false);
  require(c.dense_btc || (!c.btc_common_axes && !c.dense_corner_proposals),
          "Common BTC axes and dense corner proposals require independent dense verification");
  node.param("loop_closure/gravity_sigma_deg",c.gravity_sigma_deg,0.);
  require(c.btc_similarity==-1. || (c.btc_similarity>0 && c.btc_similarity<=1),"Invalid BTC similarity");
  require(c.btc_side_tolerance==-1. || (c.btc_side_tolerance>0 && c.btc_side_tolerance<=1),"Invalid BTC side tolerance");
  require(c.btc_track_seconds>=0 && std::isfinite(c.btc_track_seconds) &&
          c.gravity_sigma_deg>=0 && std::isfinite(c.gravity_sigma_deg),"Invalid loop tracking configuration");
  node.param("loop_closure/radius",c.verification.radius,.3);
  node.param("loop_closure/min_overlap",c.verification.min_overlap,.35);
  node.param("loop_closure/max_rmse",c.verification.max_rmse,.15);
  node.param("loop_closure/min_eigen_ratio",c.verification.min_eigen_ratio,1e-4);
  require(c.queue_limit>0 && c.queue_limit<=4096,"Invalid loop queue_limit");
  for(double v:{c.submap_seconds,c.submap_distance,c.submap_angle_deg,c.voxel,
      c.exclusion_seconds,c.consistency_distance,c.consistency_angle_deg,
      c.verification.radius,c.verification.max_rmse,c.verification.rotation_length})
    require(std::isfinite(v)&&v>0,"Loop parameters must be finite and positive");
  require(c.min_triangles>=3 && c.min_btc_score>=0 && c.min_btc_score<=1 &&
      c.verification.min_overlap>0 && c.verification.min_overlap<=1 &&
      c.verification.min_eigen_ratio>0 && c.verification.min_eigen_ratio<1,"Invalid loop validation threshold");
  if(c.enabled && c.btc_enabled) require(!c.btc_config.empty(),"loop_closure/btc_config is required");
  return c;
}
struct LoopClosureBackend::Impl {
  LoopConfig cfg;
  BtcDescManager btc;
  PoseGraph graph;
  Eigen::Vector3d gravity_direction=Eigen::Vector3d::Zero();
  Eigen::Matrix3d level_from_world=Eigen::Matrix3d::Identity();
  std::vector<Eigen::Matrix3d> descriptor_axes;
  double gravity_sigma_rad=0.;
  std::vector<Matrix6> pose_covariances;
  size_t optimized_nodes=0;
  struct Frame {double time;Pose raw;};
  std::vector<Frame> frames;
  std::vector<AccelerationSample> auxiliary_imu;
  Eigen::Vector3d refined_gravity=Eigen::Vector3d::Zero();
  std::vector<std::string> clouds;
  struct AnchorClock { int64_t header, correction; bool complete; };
  struct Submap {
    double stamp;
    Pose anchor;
    Matrix6 covariance;
    AnchorClock clock;
    size_t missing_frames=0, withheld_frames=0;
    Cloud::Ptr cloud;
    std::vector<int64_t> scan_ids;
  };
  struct FrameEvent {
    Frame frame;
    std::unique_ptr<Submap> closed;
  };
  struct ClosedSubmap {
    size_t last_frame;
    std::unique_ptr<Submap> data;
  };
  // The submitter transforms incoming points to the anchor frame in input
  // order. Only a closed, voxel-filtered submap travels to the graph worker.
  std::unique_ptr<Submap> collecting;
  Cloud collecting_points;
  double last_submitted=-1, last_time=-1;
  Matrix6 previous_cov=Matrix6::Identity();
  AnchorClock anchor_clock{-1,0,true};
  std::vector<AnchorClock> anchor_clocks;
  struct Evidence {
    bool btc=false,nearest=false,geometry3d=false,tracking=false,geometry_verified=false;
    size_t forward_cells=0,reverse_cells=0;
    bool independent_verified=false;
  };
  struct Pending {int source=-1,target=-1;Pose correction=Pose::Identity();GraphEdge edge;
    double score=0;size_t triangles=0;Verification verification;
    Evidence evidence;
    LoopSupport support;
  };
  std::vector<std::vector<int64_t>> scan_ids;
  std::vector<GraphEdge> measured_loops;
  std::vector<LoopSupport> measured_support;
  std::vector<std::vector<SupportBlock>> occupancy;

  std::vector<Pending> pending;
  Pending last_descriptor;

  std::string retrieval_mode="original";
  size_t accepted=0,rejected=0,skipped=0,withheld=0,max_queue=0;
  std::mutex mutex;std::condition_variable condition;
  std::deque<ClosedSubmap> queue;
  bool stopping=false;
  std::once_flag join_once;
  std::exception_ptr failure;
  std::thread worker;
  std::ofstream loops,timings,online,selections;
  bool export_research_ablation=false, accuracy_graph=false;
  double accuracy_loop_weight=1.;
  std::string edge_weighting;
  int weak_budget=0;
  bool consensus_seed=false, independent_nearest=false;
  std::ofstream candidate_trials,source_proposals;
  ros::Publisher path_pub,map_pub,odom_pub,status_pub,markers_pub;
  std::unique_ptr<LoopMapExporter> map_export;
  tf2_ros::TransformBroadcaster tf;
  Impl(const LoopConfig &c,const ros::NodeHandle &node):cfg(c) {
    require(cfg.enabled,"Backend constructed while disabled");
    require(cfg.queue_limit>0 && cfg.queue_limit<=4096,"Invalid loop queue_limit");
    // The environment is scoped to the diagnostic launch. A shared ROS master
    // may retain private parameters from an earlier launch of /laserMapping.
    const auto* research_output=std::getenv("SA_LIVO_ABLATION_OUTPUT");
    if(cfg.offline && research_output && cfg.output_dir==research_output)
      ros::NodeHandle("~").param("evaluation/research_ablation",export_research_ablation,false);
    const auto* study_output=std::getenv("SA_LIVO_ACCURACY_OUTPUT");
    if(cfg.offline && study_output && cfg.output_dir==study_output) {
      ros::NodeHandle("~").param("evaluation/accuracy_graph",accuracy_graph,false);
      ros::NodeHandle("~").param("evaluation/loop_weight",accuracy_loop_weight,1.);
      if(accuracy_graph) ros::NodeHandle("~").param("evaluation/loop_retrieval",retrieval_mode,std::string("original"));
      require(retrieval_mode=="original" || retrieval_mode=="similarity_060" || retrieval_mode=="nearest" ||
              retrieval_mode=="combined","invalid research retrieval strategy");
      require(accuracy_loop_weight>0 && accuracy_loop_weight<=1,"invalid research loop weight");
    }
    if(accuracy_graph) {
      ros::NodeHandle("~").param("evaluation/edge_weighting",edge_weighting,std::string());
      ros::NodeHandle("~").param("evaluation/weak_btc_budget",weak_budget,0);
      ros::NodeHandle("~").param("evaluation/btc_consensus",consensus_seed,false);
      ros::NodeHandle("~").param("evaluation/independent_nearest",independent_nearest,false);
      require(weak_budget>=0 && weak_budget<=2,"invalid weak BTC budget");
    }
    require(!cfg.multi_source_en || edge_weighting.empty(),
            "Frozen graph weighting cannot replace multi-source support checks");
    std::string file=cfg.btc_config;ConfigSetting settings;
    if(cfg.btc_enabled) load_config_setting(file,settings);
    if(!accuracy_graph) {
      if(cfg.btc_similarity>0) settings.similarity_threshold_=cfg.btc_similarity;
      if(cfg.btc_side_tolerance>0) settings.rough_dis_threshold_=cfg.btc_side_tolerance;
      if(cfg.dense_btc) {weak_budget=2;consensus_seed=true;}
    }
    if(retrieval_mode!="original") settings.similarity_threshold_=.60;
    settings.skip_near_num_=0;settings.icp_threshold_=cfg.min_btc_score;
    btc.config_setting_=settings;btc.min_time_separation_=cfg.exclusion_seconds;
    std::filesystem::create_directories(cfg.output_dir+"/submaps");
    loops.open(cfg.output_dir+"/loops.csv");timings.open(cfg.output_dir+"/backend_timing.csv");
    online.open(cfg.output_dir+"/online_trajectory.tum");
    selections.open(cfg.output_dir+"/selections.csv");
    selections<<"source,target,proposal,rank,decision,seed_method,measured_anchor_distance_m\n";
    if(accuracy_graph && retrieval_mode=="combined") {
      source_proposals.open(cfg.output_dir+"/source_proposals.csv");
      if(!source_proposals) throw std::runtime_error("cannot open source proposal trace");
      source_proposals<<"query,target,source,rank,tx,ty,tz,qx,qy,qz,qw\n"<<std::setprecision(17);
    }
    if(accuracy_graph && (weak_budget || consensus_seed)) {
      candidate_trials.open(cfg.output_dir+"/candidate_trials.csv");
      if(!candidate_trials) throw std::runtime_error("Cannot open candidate trial trace");
      candidate_trials<<"source,target,rank,weak,distinct_corners,seed_method,seed_x,seed_y,seed_z,seed_qx,seed_qy,seed_qz,seed_qw,decision,icp_passes\n"<<std::setprecision(17);
    }
    if(!loops || !timings || !online || !selections) throw std::runtime_error("Cannot open backend outputs");
    loops<<"source,target,timestamp,btc_score,triangles,overlap_forward,overlap_reverse,rmse,eigen_ratio,accepted,btc,nearest,geometry3d,btc_tracking,geometry_verified,forward_cells,reverse_cells,independent_verified,reason\n";
    timings<<"submap,timestamp,extraction_ms,query_ms,verification_ms,optimization_ms,queue,skipped_frames\n";
    ros::NodeHandle nh(node);
    path_pub=nh.advertise<nav_msgs::Path>("/loop_closure/path",1,true);
    map_pub=nh.advertise<sensor_msgs::PointCloud2>("/loop_closure/map",1,true);
    map_export=std::make_unique<LoopMapExporter>(cfg.output_dir+"/optimized_map.pcd", cfg.voxel,
      [publisher=map_pub](const std_msgs::Header& header, const Cloud& map) {
        sensor_msgs::PointCloud2 message;
        pcl::toROSMsg(map,message);
        message.header=header;
        publisher.publish(message);
      });
    odom_pub=nh.advertise<nav_msgs::Odometry>("/loop_closure/odometry",10);
    status_pub=nh.advertise<std_msgs::String>("/loop_closure/status",1,true);
    markers_pub=nh.advertise<visualization_msgs::MarkerArray>("/loop_closure/markers",1,true);
    worker=std::thread([this]{run();});
  }
  std::string cloudPath(int id) const {return cfg.output_dir+"/submaps/"+std::to_string(id)+".pcd";}
  Cloud::Ptr loadCloud(int id) const {
    Cloud::Ptr cloud(new Cloud);
    if(pcl::io::loadPCDFile(clouds.at(id),*cloud)<0) throw std::runtime_error("Cannot read submap");
    return cloud;
  }
  void exportBtcPlaces() const {
    if(cfg.btc_place_config.empty() || graph.nodes.empty()) return;
    const std::string map_path=cfg.output_dir+"/optimized_map.pcd";
    sa_localization::BtcPlaceWriter writer(map_path+".btc",cfg.btc_place_config);
    const Pose T_lidar_imu=cfg.T_imu_lidar.inverse();
    for(size_t i=0;i<graph.nodes.size();++i) {
      if(!anchor_clocks.at(i).complete) continue;
      // The mapping backend anchors clouds at the IMU, while the localization
      // query is accumulated at the LiDAR. Use the same sensor axes for BTC.
      const auto local=loadCloud(i);
      sa_localization::Cloud lidar;
      lidar.reserve(local->size());
      for(const auto& point:*local) {
        const Eigen::Vector3d p=T_lidar_imu*point.getVector3fMap().cast<double>();
        lidar.emplace_back(p.x(),p.y(),p.z());
      }
      writer.add(i,graph.nodes[i].optimized*cfg.T_imu_lidar,lidar);
    }
    if(writer.finish(map_path))
      ROS_INFO("[ BTC ] saved fixed-map place index %s.btc",map_path.c_str());
    else
      ROS_WARN("[ BTC ] no complete submap yielded triangles, saved PCD without a place index");
  }
  void logLoop(int i,int j,double score,size_t triangles,const Verification &v,bool pass,const std::string &reason,const Evidence& e) {
    loops<<std::setprecision(12)<<i<<','<<j<<','<<graph.nodes.at(i).stamp<<','<<score<<','<<triangles<<','
        <<v.overlap_forward<<','<<v.overlap_reverse<<','<<v.rmse<<','<<v.eigen_ratio<<','<<pass<<','
        <<e.btc<<','<<e.nearest<<','<<e.geometry3d<<','<<e.tracking<<','<<e.geometry_verified<<','
        <<e.forward_cells<<','<<e.reverse_cells<<','<<e.independent_verified<<','<<reason<<'\n';
    if(!pass) ++rejected;
  }
  // Compare occupied 1 m cubes in a common orientation, without using the
  // estimated positions to rank or exclude places. The winning voxel overlap
  // proposes coincident origins. Dense registration must measure the offset.
  void proposeGeometry(int id,const Cloud& cloud,std::vector<BtcCandidate>& candidates) {
    const auto& query=graph.nodes.at(id);
    occupancy.emplace_back();
    auto& key=occupancy.back();
    for(const auto& point:cloud) {
      const Eigen::Vector3d p=query.raw.linear()*point.getVector3fMap().cast<double>();
      if(!p.allFinite() || p.cwiseAbs().maxCoeff()>1e9) continue;
      key.push_back({int64_t(std::floor(p.x())),int64_t(std::floor(p.y())),int64_t(std::floor(p.z()))});
    }
    std::sort(key.begin(),key.end());
    key.erase(std::unique(key.begin(),key.end()),key.end());
    if(key.empty()) return;
    double best=0.;
    int target=-1;
    for(int j=0;j<id;++j) {
      if(query.stamp-graph.nodes[j].stamp<cfg.exclusion_seconds || !anchor_clocks[j].complete) continue;
      const auto& historical=occupancy[j];
      size_t overlap=0;
      auto a=key.begin();
      auto b=historical.begin();
      while(a!=key.end() && b!=historical.end()) {
        if(*a<*b) ++a;
        else if(*b<*a) ++b;
        else {++overlap;++a;++b;}
      }
      double score=2.*overlap/(key.size()+historical.size());
      if(score>=cfg.verification.min_overlap && score>best) {target=j;best=score;}
    }
    if(target<0) return;
    BtcCandidate proposal;
    proposal.target=target;
    proposal.seed_method="occupancy_3d";
    proposal.transform.second=graph.nodes[target].raw.linear().transpose()*query.raw.linear();
    candidates.push_back(std::move(proposal));
  }

  // In normalized common coordinates, one voxel of systematic uncertainty
  // contributes at most the inverse variance of a uniform quantization error.
  double informationCap() const {return 12./(cfg.voxel*cfg.voxel);}

  // Each solve starts from the unscaled evidence, so adding a loop never
  // shrinks earlier measurements twice. Failed solves leave the graph intact.
  bool commitLoops(const std::vector<const Pending*>& additions) {
    PoseGraph trial=graph;
    for(auto* p:additions) {
      trial.edges.push_back(p->edge);
      if(cfg.multi_source_en) {
        measured_loops.push_back(p->edge);
        measured_support.push_back(p->support);
      }
    }
    if(cfg.multi_source_en) {
      const auto info=limitLoopInformation(measured_loops,trial.nodes,measured_support,
          cfg.verification.rotation_length,informationCap());
      size_t i=0;
      for(auto& edge:trial.edges) if(edge.loop) edge.information=info.at(i++);
    }
    if(trial.optimize(gravity_direction,gravity_sigma_rad)) {
      graph=std::move(trial);
      return true;
    }
    if(cfg.multi_source_en) {
      measured_loops.resize(measured_loops.size()-additions.size());
      measured_support.resize(measured_support.size()-additions.size());
    }
    return false;
  }

  void processSubmap(const Submap& submap) {
    const double anchor_time=submap.stamp;
    const Pose& anchor=submap.anchor;
    const Matrix6& anchor_cov=submap.covariance;
    const bool withheld_only=submap.withheld_frames && submap.cloud->empty();
    const bool submap_dropped=submap.missing_frames!=0 || withheld_only;
    withheld+=submap.withheld_frames;
    skipped+=submap.missing_frames;
    const int id=graph.nodes.size();
    Pose optimized=graph.nodes.empty()?anchor:graph.nodes.back().optimized*graph.nodes.back().raw.inverse()*anchor;
    graph.nodes.push_back({anchor_time,anchor,optimized});
    if(submap_dropped) last_descriptor.source=-1;
    anchor_clocks.push_back(submap.clock);
    if(cfg.multi_source_en) scan_ids.push_back(submap.scan_ids);
    if(withheld_only) anchor_clocks.back().complete=false;
    pose_covariances.push_back(anchor_cov);
    if(id) {
      GraphEdge edge;edge.a=id-1;edge.b=id;edge.measurement=graph.nodes[id-1].raw.inverse()*anchor;
      edge.information=odometryInformation(graph.nodes[id-1].raw,anchor,previous_cov,anchor_cov);
      graph.edges.push_back(edge);
    }
    previous_cov=anchor_cov;
    const auto& cloud=submap.cloud;
    clouds.push_back(cloudPath(id));
    // PCL cannot write an empty PCD. A valid zero-point header is written explicitly.
    if(cloud->empty()) {
      std::ofstream out(clouds.back());out<<"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 0\nHEIGHT 1\nPOINTS 0\nDATA ascii\n";
    } else if(pcl::io::savePCDFileBinary(clouds.back(),*cloud)<0) throw std::runtime_error("Cannot write submap");
    btc.frame_times_.push_back(anchor_time);
    std::vector<BTC> descriptors;
    auto start=Clock::now();
    // Explicitly missing input clouds are kept out of retrieval.
    Cloud::Ptr description_cloud=submap_dropped ? Cloud::Ptr(new Cloud) : cloud;
    if(cfg.btc_common_axes && !accuracy_graph) {
      // Signed BTC heights and the voxel/projection grids need a consistent
      // direction as the handheld IMU turns. Keep all translations local.
      const Eigen::Matrix3d axes=level_from_world*anchor.linear();
      descriptor_axes.push_back(axes);
      Cloud::Ptr oriented(new Cloud);
      Eigen::Matrix4f rotation=Eigen::Matrix4f::Identity();
      rotation.topLeftCorner<3,3>()=axes.cast<float>();
      pcl::transformPointCloud(*description_cloud,*oriented,rotation);
      description_cloud=oriented;
    }
    if(cfg.btc_enabled) btc.GenerateBtcDescs(description_cloud,id,descriptors);
    double extraction=milliseconds(start);start=Clock::now();
    std::vector<BtcCandidate> candidates;
    BtcSearchTrace trace;
    if (cfg.btc_enabled && !withheld_only && retrieval_mode!="nearest")
      candidates=btc.RankedCandidates(descriptors,cfg.min_triangles,candidate_trials.is_open()?&trace:nullptr,
                                      -1,weak_budget,consensus_seed,cfg.dense_corner_proposals && !accuracy_graph);
    for(const auto& row:trace.candidates) if(!row.rejection.empty())
      candidate_trials<<id<<','<<row.target<<",0,1,"<<row.distinct_corners<<",none,,,,,,,,"<<row.rejection<<",0\n";
    const size_t btc_count=candidates.size();
    const bool proximity = !accuracy_graph && cfg.proximity_radius_m>0.;
    const bool cloud_proposal = independent_nearest || proximity;
    if ((proximity || retrieval_mode=="nearest" || retrieval_mode=="combined") &&
        (cloud_proposal ? !submap_dropped : !descriptors.empty())) {
      int target=-1;
      double nearest=proximity ? cfg.proximity_radius_m*cfg.proximity_radius_m : std::numeric_limits<double>::infinity();
      for (int j=0;j<id;++j) {
        if(anchor_time-graph.nodes[j].stamp<cfg.exclusion_seconds || !anchor_clocks.at(j).complete) continue;
        double d=(anchor.translation()-graph.nodes[j].raw.translation()).squaredNorm();
        if(d<nearest) {nearest=d;target=j;}
      }
      if(target>=0 && cloud_proposal) {
        BtcCandidate local;local.target=target;
        if(proximity) local.seed_method="odometry_neighborhood";
        Pose seed=graph.nodes[target].raw.inverse()*anchor;
        local.transform={seed.translation(),seed.linear()};
        candidates.push_back(std::move(local));
      } else if (target>=0) {
        auto local=btc.RankedCandidates(descriptors,cfg.min_triangles,nullptr,target);
        if (!local.empty()) candidates.push_back(std::move(local.front()));
      }
    }
    // Between descriptor hits, predict a search seed from the last measured BTC
    // transform. Only consider the short stretch of history supported by that
    // hit. A tracked match cannot extend this window or seed another track.
    const size_t tracked_index=candidates.size();
    int tracked=-1;
    if(cfg.btc_enabled && !accuracy_graph && cfg.dense_btc && !submap_dropped && last_descriptor.source>=0 &&
       anchor_time-graph.nodes[last_descriptor.source].stamp<=cfg.btc_track_seconds) {
      const Pose predicted=last_descriptor.correction*anchor;
      double best_squared=16.; // outside a 4 m revisit neighborhood, reacquire with BTC
      for(int j=0;j<id;++j) {
        if(!anchor_clocks[j].complete || anchor_time-graph.nodes[j].stamp<cfg.exclusion_seconds ||
           std::abs(graph.nodes[j].stamp-graph.nodes[last_descriptor.target].stamp)>cfg.btc_track_seconds) continue;
        const double d=(predicted.translation()-graph.nodes[j].raw.translation()).squaredNorm();
        if(d<best_squared) {best_squared=d;tracked=j;}
      }
      if(tracked>=0) {
        BtcCandidate local;local.target=tracked;local.seed_method="relative_odometry_from_btc";
        const Pose seed=graph.nodes[tracked].raw.inverse()*predicted;
        local.transform={seed.translation(),seed.linear()};
        candidates.push_back(std::move(local));
      }
    }
    const size_t geometry_index=candidates.size();
    if(cfg.multi_source_en) {
      if(submap_dropped) occupancy.emplace_back();
      else proposeGeometry(id,*cloud,candidates);
    }
    double query=milliseconds(start),verification_ms=0,optimization_ms=0;
    bool did_optimize=false;
    std::vector<Pending> current;
    LoopSelection selection;
    bool ambiguous=false;
    for(size_t k=0;k<candidates.size();++k) {
      const auto source=k<btc_count?LoopSource::Btc:LoopSource::Nearest;
      const bool tracking=tracked>=0 && k==tracked_index;
      const bool geometry=k==geometry_index;
      const bool nearby=proximity && source==LoopSource::Nearest && !tracking && !geometry;
      Evidence evidence{source==LoopSource::Btc,source==LoopSource::Nearest && !tracking && !geometry,geometry,tracking};
      if(!cfg.multi_source_en && (tracking || nearby) && selection.done(LoopSource::Btc)) continue;
      auto& c=candidates[k];
      const auto seed=c.transform;
      if(source_proposals.is_open()) {
        const Eigen::Quaterniond q(seed.second);
        source_proposals<<id<<','<<c.target<<','<<(source==LoopSource::Btc?"btc":"nearest")<<','
            <<(source==LoopSource::Btc?k+1:1)<<','<<seed.first.x()<<','<<seed.first.y()<<','<<seed.first.z()
            <<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';
      }
      double measured_anchor_distance=-1.;
      auto record=[&](const std::string& reason) {
        if(candidate_trials.is_open() && source==LoopSource::Btc) {
          const Eigen::Quaterniond q(seed.second);
          candidate_trials<<id<<','<<c.target<<','<<k+1<<','<<c.weak<<','<<c.distinct_corners<<','<<c.seed_method
                         <<','<<seed.first.x()<<','<<seed.first.y()<<','<<seed.first.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<reason<<','<<c.icp_passes<<'\n';
        }
        selections<<id<<','<<c.target<<','<<(source==LoopSource::Btc?"btc":(tracking?"btc_tracking":geometry?"geometry3d":"nearest"))<<','
                  <<(source==LoopSource::Btc?k+1:1)<<','<<reason<<','<<c.seed_method<<',';
        if(measured_anchor_distance>=0.) selections<<std::setprecision(12)<<measured_anchor_distance;
        selections<<'\n';
      };
      if (!cfg.multi_source_en && selection.done(source)) { record("after_selection");continue; }
      const int j=c.target;
      start=Clock::now();
      Pose T=Pose::Identity();
      Verification v;
      if(geometry || tracking || (source==LoopSource::Nearest && cloud_proposal)) {
        T.linear()=c.transform.second;T.translation()=c.transform.first;
        const Pose initial=T;
        v=measureCloudEdge(*cloud,*loadCloud(j),anchor_clocks.at(id).complete,anchor_clocks.at(j).complete,
                           initial,cfg.verification,T,c.icp_passes,!tracking && !nearby);
        evidence.geometry_verified=v.accepted;
        // Without a descriptor vote, reject jumps beyond the local voxel
        // and require the measured origins to remain in the revisit radius.
        if(nearby && v.accepted) {
          v.checkAnchorDistance(T.translation().norm(),cfg.proximity_radius_m);
          if(v.accepted && (T.translation()-initial.translation()).norm()>cfg.voxel) {
            v.accepted=false;v.reason="proximity_innovation";
          }
        }
      } else {
        const bool dense=cfg.multi_source_en || (cfg.dense_btc && !accuracy_graph);
        const bool ok=dense ? btc.PrepareDenseSeed(id,c) : btc.RefineCandidate(id,c);
        T.linear()=c.transform.second;T.translation()=c.transform.first;
        if(!descriptor_axes.empty())
          T=descriptorToAnchorMeasurement(T,descriptor_axes.at(j),descriptor_axes.at(id));
        if(c.triangles.size()<size_t(cfg.min_triangles)) v.reason="triangles";
        else if(!ok) v.reason="icp_failed";
        else if(dense) {
          const Pose initial=T;
          v=measureCloudEdge(*cloud,*loadCloud(j),anchor_clocks[id].complete,anchor_clocks[j].complete,
                             initial,cfg.verification,T,c.icp_passes,false);
        } else v=verifyRegistration(*cloud,*loadCloud(j),*btc.plane_cloud_vec_[id],*btc.plane_cloud_vec_[j],T,cfg.verification);
        evidence.geometry_verified=v.accepted;
      }
      if(v.accepted) {
        // The registration maps the query anchor origin into the historical
        // anchor frame. Distant views may share walls without revisiting a place.
        measured_anchor_distance=T.translation().norm();
        v.checkAnchorDistance(measured_anchor_distance,cfg.max_anchor_distance_m);
      }
      if(v.accepted && !consistentOdometry(graph.nodes[j].raw,anchor,pose_covariances[j],anchor_cov,T)) {
        v.accepted=false;v.reason="odometry_innovation";
      }
      LoopSupport support;
      if(cfg.multi_source_en && v.accepted) {
        const Pose base=graph.nodes.front().raw.inverse()*graph.nodes[j].raw;
        auto check=verifyDisjointSupport(*cloud,*loadCloud(j),base*T,base,T,cfg.verification);
        evidence.forward_cells=check.count[0];
        evidence.reverse_cells=check.count[1];
        evidence.independent_verified=check.reason=="verified";
        if(!evidence.independent_verified) {v.accepted=false;v.reason=check.reason;}
        else {
          v.information=check.information;
          support.cells=std::move(check.cells);
          support.scan_ids=scan_ids.at(j);
          support.scan_ids.insert(support.scan_ids.end(),scan_ids[id].begin(),scan_ids[id].end());
          auto& ids=support.scan_ids;
          std::sort(ids.begin(),ids.end());
          ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
        }
      }
      verification_ms+=milliseconds(start);
      if(!v.accepted) {record(v.reason);logLoop(id,j,c.score,c.triangles.size(),v,false,v.reason,evidence);continue;}
      if (!cfg.multi_source_en && !selection.consider(source,j,v.accepted,true)) {record("duplicate_endpoint");continue;}
      if(cfg.multi_source_en && !current.empty()) {
        auto& first=current.front();
        if(first.target==j && independentClosure(first.edge.measurement,T.inverse(),.2,3.)) {
          first.evidence.btc|=evidence.btc;
          first.evidence.nearest|=evidence.nearest;
          first.evidence.geometry3d|=evidence.geometry3d;
          first.evidence.tracking|=evidence.tracking;
          record("merged");
        } else {
          const Pose correction=graph.nodes[j].raw*T*anchor.inverse();
          const bool conflict=first.target==j || !consistentCorrections(first.correction,correction,
              anchor.translation(),cfg.consistency_distance,cfg.consistency_angle_deg);
          ambiguous|=conflict;
          const std::string reason=conflict?"conflicting_pose":"after_selection";
          record(reason);
          logLoop(id,j,c.score,c.triangles.size(),v,false,reason,evidence);
        }
        continue;
      }
      record("selected");
      Pose correction=graph.nodes[j].raw*T*anchor.inverse();
      GraphEdge edge;edge.a=j;edge.b=id;edge.measurement=T;edge.loop=true;
      edge.information=v.information*accuracy_loop_weight;
      if((cfg.multi_source_en || cfg.dense_btc || nearby) && !accuracy_graph) {
        // Normals computed from overlapping voxel neighborhoods are correlated.
        // Keep a voxel-scale systematic uncertainty even when H counts thousands of points.
        const double position_variance=cfg.voxel*cfg.voxel/12.;
        Matrix6 systematic=Matrix6::Identity()*position_variance;
        systematic.topLeftCorner<3,3>()/=std::pow(cfg.verification.rotation_length,2);
        const Matrix6 information=edge.information;
        edge.information=(Matrix6::Identity()+information*systematic).partialPivLu().solve(information);
        edge.information=(.5*(edge.information+edge.information.transpose())).eval();
      }
      Pending next{id,j,correction,edge,c.score,c.triangles.size(),v,evidence,std::move(support)};
      if(!accuracy_graph && cfg.dense_btc && source==LoopSource::Btc) last_descriptor=next;
      current.push_back(std::move(next));
    }
    if(ambiguous) {
      const auto& p=current.front();
      logLoop(p.source,p.target,p.score,p.triangles,p.verification,false,"conflicting_pose",p.evidence);
      current.clear();
      last_descriptor.source=-1;
    }
    for(const auto& next:current) {
      auto log=[&](const Pending& p,bool accepted,const std::string& reason) {
        logLoop(p.source,p.target,p.score,p.triangles,p.verification,accepted,reason,p.evidence);
      };
      std::vector<const Pending*> confirmed;
      for(const auto& prev:pending)
        if(prev.source==id-1 && consistentCorrections(prev.correction,next.correction,anchor.translation(),
                                                    cfg.consistency_distance,cfg.consistency_angle_deg))
          confirmed.push_back(&prev);
      if(confirmed.empty()) {log(next,false,"pending_consistency");continue;}
      std::vector<const Pending*> additions;
      for(const auto* prev:confirmed)
        if(!hasLoop(prev->target,prev->source)) additions.push_back(prev);
      if(!hasLoop(next.target,id)) additions.push_back(&next);
      start=Clock::now();
      if(commitLoops(additions)) {
        optimized_nodes=graph.nodes.size();
        did_optimize=true;
        accepted+=additions.size();
        log(next,true,"accepted");
        for(const auto* p:additions) if(p!=&next) log(*p,true,"confirmed_by_next_submap");
      } else log(next,false,"optimization_failed");
      optimization_ms+=milliseconds(start);
    }
    if(candidates.empty()) logLoop(id,-1,0,0,Verification{},false,submap.missing_frames?"realtime_overflow":withheld_only?"no_admitted_points":"no_candidate",Evidence{});
    pending=std::move(current);
    if(cfg.btc_enabled) btc.AddBtcDescs(descriptors);
    size_t queued;
    {std::lock_guard<std::mutex> lock(mutex);queued=queue.size();}
    timings<<id<<','<<std::setprecision(12)<<anchor_time<<','<<extraction<<','<<query<<','<<verification_ms<<','<<optimization_ms<<','<<queued<<','<<skipped<<'\n';
    if(did_optimize) publishGraph(true);
    publishStatus(queued,false);
  }
  bool hasLoop(int a,int b) const {
    return std::any_of(graph.edges.begin(),graph.edges.end(),[=](const GraphEdge &e){return e.loop&&e.a==a&&e.b==b;});
  }
  std::unique_ptr<Submap> sealSubmap() {
    collecting->cloud=voxelFilter(collecting_points,cfg.voxel);
    collecting_points.clear();
    return std::move(collecting);
  }
  std::unique_ptr<Submap> collect(const FrontendSnapshot &s) {
    if(s.stamp<=last_submitted || !std::isfinite(s.stamp) || !validPose(s.pose))
      throw std::runtime_error("Invalid/nonmonotonic frontend snapshot");
    if(last_submitted<0 && (cfg.gravity_sigma_deg>0. || cfg.btc_common_axes) && !accuracy_graph) {
      require(s.gravity.allFinite() && s.gravity.norm()>1., "Missing inertial gravity for loop graph");
      gravity_direction=s.gravity.normalized();
      if(cfg.btc_common_axes)
        level_from_world=Eigen::Quaterniond::FromTwoVectors(-gravity_direction,Eigen::Vector3d::UnitZ()).toRotationMatrix();
      gravity_sigma_rad=cfg.gravity_sigma_deg*M_PI/180.;
    }
    last_submitted=s.stamp;
    if(!collecting)
      collecting.reset(new Submap{s.stamp,s.pose,s.covariance,{s.header_ns,s.correction_ns,true}});
    const Pose& anchor=collecting->anchor;
    if(!s.admitted) ++collecting->withheld_frames;
    else if(s.cloud) {
      if(cfg.multi_source_en && !s.cloud->empty())
        collecting->scan_ids.insert(collecting->scan_ids.end(),s.scan_ids.begin(),s.scan_ids.end());
      Pose relative=anchor.inverse()*s.pose;
      for(const auto &p:*s.cloud) {
        pcl::PointXYZI q=p;Eigen::Vector3d v=relative*p.getVector3fMap().cast<double>();
        if(!v.allFinite()) continue;q.x=v.x();q.y=v.y();q.z=v.z();collecting_points.push_back(q);
      }
    } else {collecting->clock.complete=false;++collecting->missing_frames;}
    if(s.stamp-collecting->stamp>=cfg.submap_seconds ||
        (s.pose.translation()-anchor.translation()).norm()>=cfg.submap_distance ||
        Eigen::AngleAxisd(anchor.linear().transpose()*s.pose.linear()).angle()>=cfg.submap_angle_deg*M_PI/180)
      return sealSubmap();
    return {};
  }
  void consume(const FrameEvent& event) {
    const auto& frame=event.frame;
    last_time=frame.time;
    if(event.closed) processSubmap(*event.closed);
    Pose correction=graph.nodes.empty()?Pose::Identity():graph.nodes.back().optimized*graph.nodes.back().raw.inverse();
    Pose corrected=correction*frame.raw;writePose(online,frame.time,corrected);
    nav_msgs::Odometry odom;odom.header.stamp=stamp(frame.time);odom.header.frame_id=cfg.map_frame;
    odom.child_frame_id="aft_mapped";odom.pose.pose=poseMessage(corrected);odom_pub.publish(odom);
    geometry_msgs::TransformStamped t;t.header=odom.header;t.child_frame_id=cfg.odom_frame;
    auto p=poseMessage(correction);t.transform.translation.x=p.position.x;t.transform.translation.y=p.position.y;
    t.transform.translation.z=p.position.z;t.transform.rotation=p.orientation;tf.sendTransform(t);
  }
  void publishStatus(size_t queued,bool done) {
    size_t maxq;{std::lock_guard<std::mutex> lock(mutex);maxq=max_queue;}
    std_msgs::String msg;std::ostringstream s;
    s<<"{\"submaps\":"<<graph.nodes.size()<<",\"loop_edges\":"<<accepted<<",\"nonaccepted_events\":"<<rejected
      <<",\"queue_unit\":\"submaps\",\"queue\":"<<queued<<",\"max_queue\":"<<maxq<<",\"skipped_frames\":"<<skipped<<",\"withheld_frames\":"<<withheld<<",\"finished\":"<<(done?"true":"false")<<"}";
    msg.data=s.str();status_pub.publish(msg);
  }
  void publishGraph(bool with_map) {
    nav_msgs::Path path;path.header.frame_id=cfg.map_frame;path.header.stamp=stamp(std::max(0.0,last_time));
    for(const auto &n:graph.nodes) {geometry_msgs::PoseStamped p;p.header=path.header;p.header.stamp=stamp(n.stamp);p.pose=poseMessage(n.optimized);path.poses.push_back(p);}
    path_pub.publish(path);
    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker lines;lines.header=path.header;lines.ns="accepted_loops";lines.id=0;
    lines.type=visualization_msgs::Marker::LINE_LIST;lines.action=visualization_msgs::Marker::ADD;
    lines.pose.orientation.w=1;lines.scale.x=.08;lines.color.r=1;lines.color.a=1;
    for(const auto &e:graph.edges) if(e.loop) {lines.points.push_back(poseMessage(graph.nodes[e.a].optimized).position);lines.points.push_back(poseMessage(graph.nodes[e.b].optimized).position);}
    markers.markers.push_back(lines);markers_pub.publish(markers);
    if(with_map) {
      MapSnapshot snapshot;
      snapshot.header=path.header;
      snapshot.submaps.reserve(clouds.size());
      for(size_t i=0;i<clouds.size();++i) {
        snapshot.submaps.push_back({clouds[i],graph.nodes[i].optimized,!cfg.btc_enabled || btc.plane_cloud_vec_[i]->empty()});
      }
      map_export->submit(std::move(snapshot));
    }
  }
  void exportAblations() const {
    const auto folder=std::filesystem::path(cfg.output_dir)/"ablation";
    std::filesystem::create_directory(folder);
    const auto solve=[&](const std::string& name,const GraphEdge* single,bool all) {
      PoseGraph trial;
      trial.nodes=graph.nodes;
      for(auto& node:trial.nodes) node.optimized=node.raw;
      for(const auto& edge:graph.edges)
        if(!edge.loop || all || &edge==single) trial.edges.push_back(edge);
      if(!trial.optimize()) throw std::runtime_error("Offline ablation optimization failed: "+name);
      std::ofstream track(folder/(name+".tum"));
      for(const auto& frame:frames) writePose(track,frame.time,trial.correctionAt(frame.time)*frame.raw);
      track.close();
      if(!track) throw std::runtime_error("Cannot write ablation: "+name);
    };
    solve("none",nullptr,false);
    for(const auto& edge:graph.edges)
      if(edge.loop) solve("single_"+std::to_string(edge.a)+"_"+std::to_string(edge.b),&edge,false);
    solve("all",nullptr,true);
  }
  void refineWithAuxiliaryImu() {
    if(auxiliary_imu.empty() || !cfg.offline || accuracy_graph || export_research_ablation) return;
    std::vector<TimedPose> track;
    track.reserve(frames.size());
    for(const auto& f:frames) track.push_back({f.time,graph.correctionAt(f.time)*f.raw});
    const auto result=refineInertialAnchors(track,auxiliary_imu,graph.nodes);
    if(!result.reason.empty()) {
      ROS_WARN("[ Mapping ] auxiliary IMU refinement skipped: %s",result.reason.c_str());
      return;
    }
    // A reversed sensor axis also gives a plausible gravity magnitude. Check
    // the direction before modifying any pose or exporting the new gravity.
    if(!(gravity_direction.dot(result.gravity.normalized())>=std::cos(10.*M_PI/180.))) {
      ROS_WARN("[ Mapping ] auxiliary IMU disagrees with primary gravity or primary gravity is unavailable");
      return;
    }
    std::ofstream audit(cfg.output_dir+"/inertial_refinement.csv");
    audit<<"id,stamp,dx,dy,dz,tilt_rad\n"<<std::setprecision(17);
    for(size_t i=0;i<graph.nodes.size();++i) {
      auto& n=graph.nodes[i];
      const auto& pose=result.anchors.at(i);
      const Eigen::Vector3d d=pose.translation()-n.optimized.translation();
      audit<<i<<','<<n.stamp<<','<<d.x()<<','<<d.y()<<','<<d.z()<<','
           <<Eigen::AngleAxisd(pose.linear()*n.optimized.linear().transpose()).angle()<<'\n';
      n.optimized=pose;
    }
    audit.close();
    if(!audit) throw std::runtime_error("cannot write inertial refinement audit");
    refined_gravity=result.gravity;
    ROS_INFO("[ Mapping ] refined %zu anchors using %zu auxiliary IMU samples",
             graph.nodes.size(),auxiliary_imu.size());
  }
  void exportResults() {
    // Residuals on nodes appended after the last loop (including IMU tilt)
    // have not participated in an incremental solve. Finalize the same graph
    // before exporting either the corrected trajectory or the optimized map.
    if(!accuracy_graph && optimized_nodes>0 && optimized_nodes<graph.nodes.size()) {
      if(!graph.optimize(gravity_direction,gravity_sigma_rad))
        throw std::runtime_error("Final loop graph optimization failed");
      optimized_nodes=graph.nodes.size();
    }
    if(!edge_weighting.empty()) {
      std::ofstream audit(cfg.output_dir+"/edge_support.csv");
      weightFrozenLoops(graph,[&](int id){return anchor_clocks.at(id).complete?loadCloud(id):Cloud::Ptr{};},cfg.verification,edge_weighting,accuracy_loop_weight,audit);
      accepted=std::count_if(graph.edges.begin(),graph.edges.end(),[](const auto& e){return e.loop;});
    }
    if(accuracy_graph) {
      std::ofstream out(cfg.output_dir+"/graph_snapshot.txt");
      out << std::setprecision(17) << graph.nodes.size() << ' ' << graph.edges.size() << '\n';
      const auto pose=[&](const Pose& p) {
        const Eigen::Quaterniond q(p.linear());
        out << ' ' << p.translation().transpose() << ' ' << q.coeffs().transpose();
      };
      for(const auto& n:graph.nodes) {out << n.stamp; pose(n.raw); out << '\n';}
      for(const auto& e:graph.edges) {
        out << e.a << ' ' << e.b << ' ' << int(e.loop); pose(e.measurement);
        for(int r=0;r<6;++r) for(int c=0;c<6;++c) out << ' ' << e.information(r,c);
        out << '\n';
      }
      out.close();
      if(!out) throw std::runtime_error("cannot seal graph snapshot");
    }
    if(cfg.multi_source_en) {
      std::ofstream out(cfg.output_dir+"/loop_information.csv");
      out<<"source,target,scan_count,support_blocks,cap,raw_trace,weighted_trace\n"<<std::setprecision(17);
      size_t i=0;
      for(const auto& e:graph.edges) if(e.loop) {
        const auto& support=measured_support.at(i);
        out<<e.b<<','<<e.a<<','<<support.scan_ids.size()<<','<<support.cells.size()<<','
           <<informationCap()<<','<<measured_loops.at(i).information.trace()<<','<<e.information.trace()<<'\n';
        ++i;
      }
      out.close();
      if(!out) throw std::runtime_error("Cannot write loop information audit");
    }
    if(export_research_ablation) exportAblations();
    refineWithAuxiliaryImu();
    std::ofstream trajectory(cfg.output_dir+"/optimized_trajectory.tum"),nodes(cfg.output_dir+"/submaps.csv"),edges(cfg.output_dir+"/graph_edges.csv");
    if(!trajectory || !nodes || !edges) throw std::runtime_error("Cannot export graph");
    for(const auto &f:frames) writePose(trajectory,f.time,graph.correctionAt(f.time)*f.raw);
    nodes<<"id,timestamp,raw_x,raw_y,raw_z,optimized_x,optimized_y,optimized_z,"
           "stamp_schema,stamp_ns,stamp_source,header_ns,correction_ns,clock_domain,cloud_complete\n";
    for(size_t i=0;i<graph.nodes.size();++i) {
      const auto& n=graph.nodes[i];
      const auto& clock=anchor_clocks.at(i);
      nodes<<std::setprecision(12)<<i<<','<<n.stamp;
      for(int k=0;k<3;++k) nodes<<','<<n.raw.translation()(k);
      for(int k=0;k<3;++k) nodes<<','<<n.optimized.translation()(k);
      if(clock.header>=0)
        nodes<<",2,"<<clock.header+clock.correction<<",cam0_header,"<<clock.header<<','<<clock.correction;
      else
        nodes<<",2,"<<stamp(n.stamp).toNSec()<<",graph_snapshot_double,,";
      nodes<<",imu,"<<int(clock.complete)<<'\n';
    }
    edges<<"a,b,loop,tx,ty,tz,qx,qy,qz,qw\n";
    for(const auto &e:graph.edges){Eigen::Quaterniond q(e.measurement.linear());edges<<e.a<<','<<e.b<<','<<e.loop;for(int k=0;k<3;++k)edges<<','<<e.measurement.translation()(k);edges<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';}
    publishGraph(true);
    map_export->finish();
    exportBtcPlaces();
    publishStatus(0,true);
    std::ofstream summary(cfg.output_dir+"/backend_summary.json");
    summary<<"{\"submaps\":"<<graph.nodes.size()<<",\"loop_edges\":"<<accepted<<",\"skipped_frames\":"<<skipped<<",\"withheld_frames\":"<<withheld<<",\"queue_unit\":\"submaps\",\"max_queue\":"<<max_queue<<",\"frames\":"<<frames.size()<<",\"optimized_nodes\":"<<optimized_nodes<<",\"finished\":true}\n";
  }
  void run() {
    try {
      size_t next_frame=0;
      while(true) {
        FrameEvent event;
        {
          std::unique_lock<std::mutex> lock(mutex);
          condition.wait(lock,[&]{return stopping || next_frame<frames.size();});
          if(failure) return;
          if(next_frame==frames.size()) break;
          event.frame=frames[next_frame];
          if(!queue.empty() && queue.front().last_frame==next_frame) {
            event.closed=std::move(queue.front().data);
            queue.pop_front();
            condition.notify_all();
          }
          ++next_frame;
        }
        consume(event);
      }
      // Once stopping is set, submit can no longer touch the partial submap.
      if(collecting) processSubmap(*sealSubmap());
      exportResults();
    } catch(...) {std::lock_guard<std::mutex> lock(mutex);failure=std::current_exception();stopping=true;condition.notify_all();}
  }
};
LoopClosureBackend::LoopClosureBackend(const LoopConfig &c,const ros::NodeHandle &n):impl_(new Impl(c,n)){}
LoopClosureBackend::~LoopClosureBackend(){try{finish();}catch(const std::exception &e){ROS_ERROR("Loop backend finalization: %s",e.what());}}
void LoopClosureBackend::submit(const FrontendSnapshot &input) {
  auto &p=*impl_;std::unique_lock<std::mutex> lock(p.mutex);
  p.condition.wait(lock,[&]{return p.queue.size()<size_t(p.cfg.queue_limit)||p.stopping;});
  if(p.failure) std::rethrow_exception(p.failure);
  if(p.stopping) throw std::runtime_error("Submit to stopped loop backend");
  try {
    auto submap=p.collect(input);
    if(submap) {
      p.queue.push_back({p.frames.size(),std::move(submap)});
      p.max_queue=std::max(p.max_queue,p.queue.size());
    }
    // The worker reads this trajectory one frame at a time, including before
    // the first submap closes. The cloud queue holds no per-frame point clouds.
    p.frames.push_back({input.stamp,input.pose});
  } catch(...) {
    p.failure=std::current_exception();
    p.stopping=true;
    p.condition.notify_all();
    throw;
  }
  lock.unlock();p.condition.notify_all();
}
void LoopClosureBackend::setAuxiliaryImu(std::vector<AccelerationSample> samples) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if(impl_->stopping) throw std::runtime_error("Auxiliary IMU after loop shutdown");
  impl_->auxiliary_imu=std::move(samples);
}
Eigen::Vector3d LoopClosureBackend::refinedGravity() const {
  return impl_->refined_gravity;
}
void LoopClosureBackend::finish() {
  auto &p=*impl_;
  {std::lock_guard<std::mutex> lock(p.mutex);p.stopping=true;p.condition.notify_all();}
  std::call_once(p.join_once,[&]{if(p.worker.joinable()) p.worker.join();});
  if(p.failure) std::rethrow_exception(p.failure);
}
} // namespace sa_loop
