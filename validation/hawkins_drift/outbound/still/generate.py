from pathlib import Path
import difflib
work=Path(__file__).resolve().parent
root=work.parents[3]
source=root/'src/sa_livo/src/offline/offline_factors.cpp'
f=orig=source.read_text()
def sub(a,b):
 global f
 assert f.count(a)==1,(a,f.count(a))
 f=f.replace(a,b)
sub('#include "offline_mapping.h"','#include "offline_mapping.h"\n#include "rest_gate.h"')
sub('  ceres::Problem graph;', '  std::vector<StopPose> stops;\n  ceres::Problem graph;')
sub('struct InitialGyro {',(work/'rest_factor.inc').read_text()+'\nstruct InitialGyro {')
sub('using Blocks=std::array<std::vector<ceres::ResidualBlockId>,3>;', 'using Blocks=std::array<std::vector<ceres::ResidualBlockId>,4>;')
sub('  for(size_t i=0;i<states.size();i++) index[states[i].q.coeffs().data()]=i;', '''  for(size_t i=0;i<states.size();i++) {
    index[states[i].q.coeffs().data()]=i;
    index[states[i].p.data()]=i;
    index[states[i].v.data()]=i;
  }''')
sub('    m.offset=gyro?9:0;', '''    // Type 3 is a kinematic prior. It cannot add rank to the measured
    // spectrum. The pose shared by the stop is eliminated in each window.
    const auto& state=states[m.frame];
    const size_t field0=parameters.front()==state.v.data()?2:parameters.front()==state.p.data()?1:0;
    m.offset=gyro?9:type==3?3*field0:0;''')
sub('    const size_t variables=parameters.size()-(type?1:0);','    const size_t variables=type==3?1:parameters.size()-(type?1:0);')
sub('      const size_t field=gyro?3:col%5;', '      const size_t field=gyro?3:type==3?field0:col%5;')
sub('    if(type) {','    if(type && variables<parameters.size()) {')
sub('  report.initial=cost();',(work/'rest_calls.inc').read_text()+'  report.initial=cost();')
sub('      double value;\n      if(!graph.Evaluate({},&value', '''      for(auto& latent:stops)latent.refresh(states);
      double value;
      if(!graph.Evaluate({},&value''')
sub('         value>report.initial.sum()+1.e-7) continue;', '''         value>report.initial.sum()+initialStop+1.e-7) continue;
      if(!stops.empty()) {
        const double currentStop=stopCost();
        if(currentStop>initialStop+1.e-7 || value-currentStop>report.initial.sum()+1.e-7)continue;
      }''')
sub('  report.cost=cost();','''  report.cost=cost();
  if(!stops.empty())std::cerr<<"stationary_cost "<<initialStop<<" -> "<<stopCost()<<"\\n";''')
(work/'offline_factors.cpp').write_text(f)
patch=''.join(difflib.unified_diff(orig.splitlines(True),f.splitlines(True),'a/src/sa_livo/src/offline/offline_factors.cpp','b/src/sa_livo/src/offline/offline_factors.cpp'))
patch+=''.join(difflib.unified_diff([], (work/'rest_gate.h').read_text().splitlines(True),'/dev/null','b/src/sa_livo/src/offline/rest_gate.h'))
(work/'stationary.patch').write_text(patch)
