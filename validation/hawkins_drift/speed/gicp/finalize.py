from pathlib import Path
p=Path(__file__).parent
f=p/'gicp_target_search.h'
s=f.read_text().replace('#include <limits>','#include <limits>\n#include <stdexcept>')
s=s.replace('  std::vector<Bounds> boxes;\n  std::vector<Vec> ordered;\n  explicit TargetLayout(const Tree& tree):boxes(tree.nodes.size()),ordered(tree.indices.size()) {','  explicit TargetLayout(const Tree& tree):owner(&tree),boxes(tree.nodes.size()),ordered(tree.indices.size()) {')
s=s.replace('  const Bounds& build','  friend class GicpTargetSearch;\n  const Tree* owner;\n  std::vector<Bounds> boxes;\n  std::vector<Vec> ordered;\n  const Bounds& build')
s=s.replace('std::numeric_limits<double>::infinity())) {}','std::numeric_limits<double>::infinity())) {\n    if(layout_ && layout_->owner!=&tree_)throw std::invalid_argument("GICP layout belongs to another tree");\n  }')
f.write_text(s)
s=(p/'boxes.cpp').read_text()
a=s.index('  std::vector<Sample> samples(source.size());')
b=s.index('  out.overlap =',a)
s=s[:a]+'''  auto inspect=[&](size_t i,std::vector<int>& indices,std::vector<float>& distances) {
    Sample sample;
    sample.rotated=out.T_map_lidar.linear()*source[i].getVector3fMap().cast<double>();
    const Eigen::Vector3d p=sample.rotated+out.T_map_lidar.translation();
    const int n=tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),12,indices,distances);
    if(n==0 || distances[0]>config_.correspondence_distance*config_.correspondence_distance)return sample;
    sample.distance=distances[0];
    if(!check_observability || n<6)return sample;
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(int j=0;j<n;++j)mean+=target[indices[j]].getVector3fMap().cast<double>();
    mean/=n;
    Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
    for(int j=0;j<n;++j) {
      const Eigen::Vector3d d=target[indices[j]].getVector3fMap().cast<double>()-mean;
      covariance+=d*d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if(eig.info()!=Eigen::Success || eig.eigenvalues().sum()<1e-9 ||
       eig.eigenvalues()[0]>.1*eig.eigenvalues().sum())return sample;
    sample.normal=eig.eigenvectors().col(0);
    return sample;
  };
  auto accumulate=[&](size_t i,const Sample& sample) {
    if(sample.distance<0.)return;
    ++out.inliers;
    squared_error+=sample.distance;
    scale2+=source[i].getVector3fMap().cast<double>().squaredNorm();
    if(sample.normal.isZero(0.))return;
    Eigen::Matrix<double,6,1> jacobian;
    jacobian<<sample.rotated.cross(sample.normal),sample.normal;
    plane_information+=jacobian*jacobian.transpose();
  };
  if(context.target->layout && config_.threads>1) {
    // The fixed target is immutable. Parallelise independent 12-neighbour
    // plane fits but sum in input order for the original gates and covariance.
    std::vector<Sample> samples(source.size());
#pragma omp parallel num_threads(config_.threads)
    {
      std::vector<int> indices(12);
      std::vector<float> distances(12);
#pragma omp for schedule(static)
      for(size_t i=0;i<source.size();++i)samples[i]=inspect(i,indices,distances);
    }
    for(size_t i=0;i<samples.size();++i)accumulate(i,samples[i]);
  } else {
    std::vector<int> indices(12);
    std::vector<float> distances(12);
    for(size_t i=0;i<source.size();++i)accumulate(i,inspect(i,indices,distances));
  }
''' +s[b:]
(p/'kiss_relocalizer.cpp').write_text(s)
