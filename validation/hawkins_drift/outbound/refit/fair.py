from pathlib import Path
import difflib
work=Path(__file__).resolve().parent
root=work.parents[3]
source=root/'src/yh_livo/src/offline/offline_factors.cpp'
orig=source.read_text()
s=orig.replace('#include <array>','#include <array>\n#include <iostream>')
def sub(key,new):
 global s
 assert s.count(key)==1,key
 s=s.replace(key,new)
profile=(work/'refresh.inc').read_text()
profile=profile[profile.index('      const Vec3 unrefined'):].replace('if(!local_summary.IsSolutionUsable())continue;','if(!local_summary.IsSolutionUsable())return false;')
profile=profile.replace('const Vec3 after_refit=cost();','after_refit=cost();')
sub('  ceres::Solver::Options options;', '''  // Both reduced costs use fixed inertial states, identical associations
  // and losses. Restore the original landmarks before the joint proposal.
  auto profileGeometry=[&](double step,Vec3& after_refit)->bool {
''' +profile+'''      return true;
  };
  Vec3 initialProfile=report.initial;
  if(guarded) {
    if(!profileGeometry(0.,initialProfile))
      throw std::runtime_error("invalid initial conditional geometry");
    for(size_t i=0;i<old_planes.size();++i)bundle.planes[i].correction=old_planes[i];
    for(size_t i=0;i<old_tracks.size();++i)bundle.tracks[i].world=old_tracks[i];
    if((cost()-report.initial).norm()>1.e-7)
      throw std::runtime_error("failed to restore joint-landmark initial state");
  }
  ceres::Solver::Options options;''')
sub('      double value;\n      if(!graph.Evaluate({},&value', '''      Vec3 trialProfile;
      if(!profileGeometry(step,trialProfile))continue;
      if(trialProfile[1]>initialProfile[1]+1.e-7 ||
         trialProfile[2]>initialProfile[2]+1.e-7 ||
         trialProfile.sum()>initialProfile.sum()+1.e-7) {
        ++report.geometry_rejected;
        continue;
      }
      double value;
      if(!graph.Evaluate({},&value''')
patch=''.join(difflib.unified_diff(orig.splitlines(True),s.splitlines(True),'a/src/yh_livo/src/offline/offline_factors.cpp','b/src/yh_livo/src/offline/offline_factors.cpp'))
(work/'fair.patch').write_text(patch)
(work/'offline_factors.cpp').write_text(s.replace('options.num_threads=2;','options.num_threads=1;'))
