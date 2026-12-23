#include "loop_geometry.h"
#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>

namespace sa_loop {
namespace {
Planes::Ptr localPlanes(const Cloud& cloud,double radius) {
  Planes::Ptr planes(new Planes);
  auto points=voxelFilter(cloud,.12);
  if(points->size()<8) return planes;
  pcl::KdTreeFLANN<pcl::PointXYZI> tree;
  tree.setInputCloud(points);
  std::vector<int> ids;
  std::vector<float> distances;
  for(const auto& p:*points) {
    int count=tree.radiusSearch(p,std::max(.4,radius*2),ids,distances,20);
    if(count<6) continue;
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(int id:ids) mean+=points->at(id).getVector3fMap().cast<double>();
    mean/=count;
    Eigen::Matrix3d scatter=Eigen::Matrix3d::Zero();
    for(int id:ids) {
      Eigen::Vector3d delta=points->at(id).getVector3fMap().cast<double>()-mean;
      scatter+=delta*delta.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ev(scatter);
    if(ev.info()!=Eigen::Success || ev.eigenvalues()[1]<1e-5 ||
       ev.eigenvalues()[0]>.12*ev.eigenvalues()[1]) continue;
    pcl::PointXYZINormal plane{};
    plane.getVector3fMap()=p.getVector3fMap();
    plane.getNormalVector3fMap()=ev.eigenvectors().col(0).cast<float>();
    planes->push_back(plane);
  }
  return planes;
}

bool alignPlanes(const Planes& source,const Planes& target,
                 pcl::KdTreeFLANN<pcl::PointXYZINormal>& tree,double radius,Pose& estimate) {
  std::vector<int> ids(1);
  std::vector<float> distances(1);
  for(int iteration=0;iteration<15;++iteration) {
    Matrix6 H=Matrix6::Zero();
    Eigen::Matrix<double,6,1> b=Eigen::Matrix<double,6,1>::Zero();
    for(const auto& p:source) {
      Eigen::Vector3d rotated=estimate.linear()*p.getVector3fMap().cast<double>();
      Eigen::Vector3d xyz=rotated+estimate.translation();
      pcl::PointXYZINormal search{};search.getVector3fMap()=xyz.cast<float>();
      if(tree.nearestKSearch(search,1,ids,distances)!=1 || distances[0]>radius*radius) continue;
      const auto& q=target.at(ids[0]);
      Eigen::Vector3d n=q.getNormalVector3fMap().cast<double>();
      if(std::abs(n.dot(estimate.linear()*p.getNormalVector3fMap().cast<double>()))<.85) continue;
      double error=n.dot(xyz-q.getVector3fMap().cast<double>());
      Eigen::Matrix<double,6,1> j;j<<rotated.cross(n),n;
      double weight=1./std::max(1.,std::abs(error)/.10);
      H+=weight*j*j.transpose();b+=weight*j*error;
    }
    Eigen::LDLT<Matrix6> ldlt(H);
    if(ldlt.info()!=Eigen::Success || ldlt.vectorD().minCoeff()<=1e-8) return false;
    Eigen::Matrix<double,6,1> dx=ldlt.solve(-b);
    if(!dx.allFinite() || dx.head<3>().norm()>.5 || dx.tail<3>().norm()>1.) return false;
    double angle=dx.head<3>().norm();
    if(angle>1e-12) estimate.linear()=Eigen::AngleAxisd(angle,dx.head<3>()/angle)*estimate.linear();
    estimate.translation()+=dx.tail<3>();
    if(dx.norm()<1e-5) break;
  }
  return validPose(estimate);
}
}

Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured) {
  int attempts=0;
  return measureCloudEdge(source,target,source_complete,target_complete,seed,cfg,measured,attempts);
}

Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured,int& attempts) {
  return measureCloudEdge(source,target,source_complete,target_complete,seed,cfg,measured,attempts,true);
}

Verification measureCloudEdge(const Cloud& source,const Cloud& target,bool source_complete,
    bool target_complete,const Pose& seed,const VerificationConfig& cfg,Pose& measured,int& attempts,bool perturb_yaw) {
  attempts=0;
  Verification best;
  if(!source_complete || !target_complete) {best.reason="incomplete_cloud";return best;}
  if(!validPose(seed)) {best.reason="invalid_seed";return best;}
  auto sp=localPlanes(source,cfg.radius),tp=localPlanes(target,cfg.radius);
  if(sp->empty() || tp->empty()) {best.reason="no_planes";return best;}
  pcl::KdTreeFLANN<pcl::PointXYZINormal> tree;
  tree.setInputCloud(tp);
  best.reason="unobservable";
  for(double yaw:{0.,.05,-.05}) {
    if(yaw!=0. && !perturb_yaw) break;
    ++attempts;
    Pose estimate=seed;
    estimate.linear()=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())*seed.linear();
    if(!alignPlanes(*sp,*tp,tree,2*cfg.radius,estimate)) continue;
    auto result=verifyRegistration(source,target,*sp,*tp,estimate,cfg);
    if(result.accepted && (!best.accepted || result.rmse<best.rmse)) {
      best=result;measured=estimate;
    } else if(!best.accepted) best=result;
  }
  return best;
}
}
