alter('const Eigen::VectorXd proposal=constrain(correction(states,reference),report.windows);','''const Eigen::VectorXd raw=correction(states,reference);
    const Eigen::VectorXd limited=constrain(raw,report.windows);
    const Eigen::VectorXd proposal=variantSwitch.find("bundle")!=std::string::npos?raw:limited;
    std::cerr<<"displacement="<<raw.norm()<<" removed="<<(raw-limited).norm()<<" initial="<<report.initial.transpose()<<"\\n";''')
alter('report.step=step; accepted=true; break;', '''const auto after=cost();
      std::cerr<<"step="<<step<<" cost="<<after.transpose()<<"\\n";
      if(variantSwitch.find("pair")!=std::string::npos) {
        if(after[1]+after[2]>report.initial[1]+report.initial[2]+1.e-7) continue;
      } else if(after[1]>report.initial[1]+1.e-7 || after[2]>report.initial[2]+1.e-7) continue;
      report.step=step; accepted=true; break;''')
alter('#include <algorithm>', '#include <algorithm>\n#include <iostream>')
