  if(guarded) {
    for(const auto& span:stop::detect(*replay,states))stops.push_back({span});
    for(auto& latent:stops) {
      latent.refresh(states);
      graph.AddParameterBlock(latent.q.coeffs().data(),4,new ceres::EigenQuaternionManifold);
      graph.AddParameterBlock(latent.p.data(),3);
      order->AddElementToGroup(latent.q.coeffs().data(),0);
      order->AddElementToGroup(latent.p.data(),0);
      const auto [first,last]=latent.indices;
      const double distance=.022/std::sqrt(6.);
      const double rotation=1.3/(std::min(rig.fx,rig.fy)*std::sqrt(18.));
      std::cerr<<"stationary-keyframes "<<first<<".."<<last<<" stamps "
               <<states[first].stamp<<".."<<states[last].stamp
               <<" sigma_translation="<<distance<<" sigma_rotation="<<rotation<<"\n";
      for(size_t j=first;j<=last;++j) {
        auto& state=states[j];
        const double interval=(states[j+1].stamp-states[j-1].stamp)*.5e-9;
        blocks[3].push_back(graph.AddResidualBlock(new ceres::AutoDiffCostFunction<StopRotation,3,4,4>(
            new StopRotation{rotation}),nullptr,state.q.coeffs().data(),latent.q.coeffs().data()));
        blocks[3].push_back(graph.AddResidualBlock(new ceres::AutoDiffCostFunction<StopPosition,3,3,3>(
            new StopPosition{distance}),nullptr,state.p.data(),latent.p.data()));
        blocks[3].push_back(graph.AddResidualBlock(new ceres::AutoDiffCostFunction<StopVelocity,3,3>(
            new StopVelocity{distance/interval}),nullptr,state.v.data()));
      }
    }
  }
  auto stopCost=[&] {
    if(blocks[3].empty())return 0.;
    ceres::Problem::EvaluateOptions options;
    options.residual_blocks=blocks[3];
    double value=0.;
    if(!graph.Evaluate(options,&value,nullptr,nullptr,nullptr) || !std::isfinite(value))
      throw std::runtime_error("invalid stationary motion prior");
    return value;
  };
  const double initialStop=stopCost();
