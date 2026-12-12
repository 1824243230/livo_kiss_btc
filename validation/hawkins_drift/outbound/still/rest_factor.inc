// One independent shared pose per stationary span. Each covered state
// contributes once. There is no repeated edge to an arbitrarily chosen
// "ground truth" keyframe and no extra residual on the mean gyroscope.
struct StopRotation {
  double sigma;
  template<class T> bool operator()(const T* q,const T* reference,T* out) const {
    Eigen::Map<V<T>> r(out);
    r=(Rotation<T>(reference).conjugate()*Rotation<T>(q)).vec()*T(2./sigma);
    return true;
  }
};
struct StopPosition {
  double sigma;
  template<class T> bool operator()(const T* p,const T* reference,T* out) const {
    Eigen::Map<V<T>> r(out);
    r=(Vector<T>(p)-Vector<T>(reference))/T(sigma);
    return true;
  }
};
struct StopVelocity {
  double sigma;
  template<class T> bool operator()(const T* v,T* out) const {
    Eigen::Map<V<T>> r(out);
    r=Vector<T>(v)/T(sigma);
    return true;
  }
};
struct StopPose {
  stop::Span indices;
  Quat q=Quat::Identity();
  Vec3 p=Vec3::Zero();
  // Refresh the nuisance pose after every weak-direction projection,
  // in the same projective gauge as the accepted state trajectory.
  void refresh(const std::vector<State>& states) {
    const auto [first,last]=indices;
    Eigen::Matrix4d M=Eigen::Matrix4d::Zero();
    p.setZero();
    for(size_t i=first;i<=last;++i) {
      const auto& s=states.at(i);
      M.noalias()+=s.q.coeffs()*s.q.coeffs().transpose();
      p+=s.p;
    }
    p/=double(last-first+1);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(M);
    if(eig.info()!=Eigen::Success)throw std::runtime_error("invalid motionless state span");
    q.coeffs()=eig.eigenvectors().col(3);
  }
};
