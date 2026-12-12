// Azimuth coverage alone cannot determine whether six independent twists
// are observable. Use disjoint local plane patches in the actual matched
// cloud and the loop verification's default eigenvalue ratio.
inline bool fullRank(const Cloud& matched) {
  struct Patch {
    Vec3 sum=Vec3::Zero();
    Eigen::Matrix3d outer=Eigen::Matrix3d::Zero();
    double count=0;
  };
  std::map<std::array<int,3>,Patch> bins;
  double meanRange=0.;
  for(const XYZ& x:matched) {
    const Vec3 p=x.cast<double>();
    const auto v=(p/1.15).array().floor().cast<int>().eval();
    auto& bin=bins[{v.x(),v.y(),v.z()}];
    bin.sum+=p;
    bin.outer.noalias()+=p*p.transpose();
    ++bin.count;
    meanRange+=p.norm();
  }
  if(matched.empty() || !(meanRange>0.))return false;
  meanRange/=double(matched.size());
  Eigen::MatrixXd info=Eigen::MatrixXd::Zero(6,6);
  int count=0;
  for(const auto& [key,bin]:bins) {
    if(bin.count<12)continue;
    const Vec3 c=bin.sum/bin.count;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(bin.outer/bin.count-c*c.transpose());
    const auto& lam=eig.eigenvalues();
    if(eig.info()!=Eigen::Success || lam[1]<.004 || lam[0]>std::min(.0015,.08*lam[1]))continue;
    const Vec3 n=eig.eigenvectors().col(0);
    Eigen::Matrix<double,6,1> h;
    h<<c.cross(n)/meanRange,n;
    info.noalias()+=h*h.transpose();
    ++count;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> spectrum(info,Eigen::EigenvaluesOnly);
  const auto& ev=spectrum.eigenvalues();
  if(spectrum.info()!=Eigen::Success || !(ev[5]>0.))return false;
  std::cerr<<" planes="<<count<<" ratio="<<ev[0]/ev[5];
  return ev[0]>=1.e-4*ev[5];
}
