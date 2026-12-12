from pathlib import Path
p=Path(__file__).parent
s=(p/'gicp_target_search.h').read_text()
s=s.replace('class GicpTargetSearch {','''// Read-only acceleration for the fixed target. Retain the original tree's
// split and leaf order, including tie breaking, and bound empty branches
// by the points actually in the subtree rather than just one split plane.
struct TargetLayout {
  using Tree=small_gicp::UnsafeKdTree<small_gicp::PointCloud>;
  using Vec=Eigen::Vector4d;
  struct Bounds {Vec lo,hi;};
  std::vector<Bounds> boxes;
  std::vector<Vec> ordered;
  explicit TargetLayout(const Tree& tree):boxes(tree.nodes.size()),ordered(tree.indices.size()) {
    if(!boxes.empty())build(tree,tree.root);
  }
private:
  const Bounds& build(const Tree& tree,size_t index) {
    const auto& node=tree.nodes[index];
    auto& box=boxes[index];
    if(node.left==small_gicp::INVALID_NODE) {
      box.lo.setConstant(std::numeric_limits<double>::infinity());box.hi=-box.lo;
      for(auto i=node.node_type.lr.first;i<node.node_type.lr.last;++i) {
        ordered[i]=small_gicp::traits::point(tree.points,tree.indices[i]);
        box.lo=box.lo.cwiseMin(ordered[i]);
        box.hi=box.hi.cwiseMax(ordered[i]);
      }
    } else {
      const auto& a=build(tree,node.left);
      const auto& b=build(tree,node.right);
      box.lo=a.lo.cwiseMin(b.lo);box.hi=a.hi.cwiseMax(b.hi);
    }
    return box;
  }
};

class GicpTargetSearch {''')
s=s.replace('double max_distance_sq)','double max_distance_sq, const TargetLayout* layout=nullptr)').replace(': tree_(tree.kdtree),',': layout_(layout),tree_(tree.kdtree),')
s=s.replace('    search(tree_.root, query, *index, *distance_sq);','''    if(layout_)search<true>(tree_.root,query,*index,*distance_sq);
    else search<false>(tree_.root,query,*index,*distance_sq);''')
s=s.replace('  void search(small_gicp','  template<bool Packed>\n  void search(small_gicp')
s=s.replace('        const double candidate_distance = (small_gicp::traits::point(tree_.points, candidate) - query).squaredNorm();','''        const Eigen::Vector4d& pt=Packed?layout_->ordered[i]:small_gicp::traits::point(tree_.points,candidate);
        const double candidate_distance=(pt-query).squaredNorm();''')
s=s.replace('    search(left_first ? node.left : node.right, query, index, distance_sq);\n    if (offset * offset < distance_sq)\n      search(left_first ? node.right : node.left, query, index, distance_sq);','''    search<Packed>(left_first ? node.left : node.right, query, index, distance_sq);
    if(offset*offset>=distance_sq)return;
    const auto far=left_first?node.right:node.left;
    if constexpr(Packed) {
      const auto& box=layout_->boxes[far];
      if((box.lo-query).cwiseMax(query-box.hi).cwiseMax(0.).squaredNorm()>=distance_sq)return;
    }
    search<Packed>(far,query,index,distance_sq);''')
s=s.replace('  const small_gicp::UnsafeKdTree<small_gicp::PointCloud>& tree_;','  const TargetLayout* layout_;\n  const small_gicp::UnsafeKdTree<small_gicp::PointCloud>& tree_;')
(p/'gicp_target_search.h').write_text(s)
s=(p/'kiss_relocalizer.cpp').read_text()
s=s.replace('  pcl::KdTreeFLANN<pcl::PointXYZ> validation;', '  pcl::KdTreeFLANN<pcl::PointXYZ> validation;\n  std::unique_ptr<TargetLayout> layout;')
s=s.replace('Cloud::ConstPtr map)\n      :resolution','Cloud::ConstPtr map,bool fixed=false)\n      :resolution')
s=s.replace('    points=data.first;tree=data.second;validation.setInputCloud(cloud);','    points=data.first;tree=data.second;validation.setInputCloud(cloud);\n    if(fixed)layout=std::make_unique<TargetLayout>(tree->kdtree);')
s=s.replace('registration.rejector.max_dist_sq);','registration.rejector.max_dist_sq,context.target->layout.get());').replace('std::make_shared<detail::RefinementTarget>(config_,map.cloud_)','std::make_shared<detail::RefinementTarget>(config_,map.cloud_,true)')
a=s.index('  std::vector<int> indices(12);')
b=s.index('  out.overlap =',a)
s=s[:a]+'''  struct Sample {
    double distance=-1.;
    Eigen::Vector3d rotated;
    Eigen::Vector3d normal=Eigen::Vector3d::Zero();
  };
  std::vector<Sample> samples(source.size());
  const bool parallel=context.target->layout && config_.threads>1;
#pragma omp parallel if(parallel) num_threads(config_.threads)
  {
    std::vector<int> indices(12);
    std::vector<float> distances(12);
#pragma omp for schedule(static)
    for(size_t i=0;i<source.size();++i) {
      auto& sample=samples[i];
      sample.rotated=out.T_map_lidar.linear()*source[i].getVector3fMap().cast<double>();
      const Eigen::Vector3d p=sample.rotated+out.T_map_lidar.translation();
      const int n=tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),12,indices,distances);
      if(n==0 || distances[0]>config_.correspondence_distance*config_.correspondence_distance)continue;
      sample.distance=distances[0];
      if(!check_observability || n<6)continue;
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
          eig.eigenvalues()[0]>.1*eig.eigenvalues().sum())continue;
      sample.normal=eig.eigenvectors().col(0);
    }
  }
  // Preserve scalar accumulation order for all gates and covariance.
  for(size_t i=0;i<samples.size();++i) {
    const auto& sample=samples[i];
    if(sample.distance<0.)continue;
    ++out.inliers;
    squared_error+=sample.distance;
    scale2+=source[i].getVector3fMap().cast<double>().squaredNorm();
    if(sample.normal.isZero(0.))continue;
    Eigen::Matrix<double,6,1> jacobian;
    jacobian<<sample.rotated.cross(sample.normal),sample.normal;
    plane_information+=jacobian*jacobian.transpose();
  }
''' +s[b:]
(p/'kiss_relocalizer.cpp').write_text(s)
