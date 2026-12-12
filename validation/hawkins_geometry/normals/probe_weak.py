exec((work/'bounds.py').read_text())
alter('struct InitialGyro {', '''struct Region {
  const std::vector<State>* reference;
  const JointWindow* w;
  double strength;
  template<class T> bool operator()(T const* const* x,T* out) const {
    const int k=w->modes.cols();
    Eigen::Map<Eigen::Matrix<T,Eigen::Dynamic,1>> result(out,k);
    result.setZero();
    for(size_t i=0;i<=w->last-w->first;++i) {
      const auto& a=reference->at(i+w->first);
      const Q<T> d=Rotation<T>(x[i*5])*a.q.conjugate().cast<T>();
      for(int j=0;j<5;j++) {
        V<T> step;
        if(!j) step=d.vec()*T(d.w()<T(0)?-2.:2.);
        else step=Vector<T>(x[5*i+j])-(j==1?a.p:j==2?a.v:j==3?a.bg:a.ba).cast<T>();
        step/=T(physicalStep[j]);
        result+=w->modes.middleRows<3>(15*i+3*j).transpose().cast<T>()*step;
      }
    }
    auto weak=result.tail(k-w->nullity);
    const T norm=weak.norm();
    if(norm<=T(weakLimit)) weak.setZero(); else weak*=T(1)-T(weakLimit)/norm;
    result*=T(strength);
    return true;
  }
};
struct InitialGyro {''')
alter('report.windows=linearize(graph,states,blocks);','''report.windows=linearize(graph,states,blocks);
    for(auto& w:report.windows) if(w.modes.cols()) {
      auto* penalty=new ceres::DynamicAutoDiffCostFunction<Region,8>(new Region{&reference,&w,variantSwitch.find("strong")!=std::string::npos?10.:2.});
      std::vector<double*> params;
      for(size_t i=w.first;i<=w.last;i++) {
        auto& a=states[i];
        penalty->AddParameterBlock(4); params.push_back(a.q.coeffs().data());
        for(auto* item:{&a.p,&a.v,&a.bg,&a.ba}) {
          penalty->AddParameterBlock(3); params.push_back(item->data());
        }
      }
      penalty->SetNumResiduals(w.modes.cols());
      graph.AddResidualBlock(penalty,nullptr,params);
    }''')
