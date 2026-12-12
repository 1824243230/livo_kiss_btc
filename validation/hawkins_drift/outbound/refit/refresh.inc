      // Every pose has been projected and regauged. Re-fit only the
      // landmarks on the original observation graph at those fixed poses.
      // No association, measurement or loss is changed. Preserve the gauge.
      const Vec3 unrefined=cost();
      for(auto& state:states)
        for(double* block:{state.q.coeffs().data(),state.p.data(),state.v.data(),state.bg.data(),state.ba.data()})
          graph.SetParameterBlockConstant(block);
      ceres::Solver::Options local_options;
      local_options.num_threads=1;
      local_options.linear_solver_type=ceres::SPARSE_NORMAL_CHOLESKY;
      local_options.sparse_linear_algebra_library_type=ceres::EIGEN_SPARSE;
      local_options.max_num_iterations=16;
      local_options.function_tolerance=1.e-9;
      ceres::Solver::Summary local_summary;
      ceres::Solve(local_options,&graph,&local_summary);
      for(auto& state:states)
        for(double* block:{state.q.coeffs().data(),state.p.data(),state.v.data(),state.bg.data(),state.ba.data()})
          if(block!=root.p.data())graph.SetParameterBlockVariable(block);
      if(!local_summary.IsSolutionUsable())continue;
      const Vec3 after_refit=cost();
      if(std::abs(after_refit[0]-unrefined[0])>1.e-7)
        throw std::runtime_error("fixed inertial state changed during landmark refit");
      std::cerr<<"conditional-refit step="<<step<<" initial="<<report.initial.transpose()
               <<" unrefined="<<unrefined.transpose()<<" refitted="<<after_refit.transpose()
               <<" iterations="<<local_summary.iterations.size()<<"\n";
