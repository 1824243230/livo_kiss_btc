#!/bin/bash
set -eu
d=validation/observability_evidence
src=src/sa_livo
{
  echo '#include "saif.h"'
  echo '#include <iostream>'
  echo 'using V3D=Eigen::Vector3d;'
  echo '#define REQUIRE(x) if(!(x)){ std::cerr << #x << " failed" << std::endl; exit(1); }'
  sed -n '3,/^void RejectInvalidPriorAndReplayLegacy/{ /^void RejectInvalidPriorAndReplayLegacy/!p; }' "$src/tests/estimation_result_test.cpp"
  echo '} int main() {DirectionalSupport(); NormalizedSupportInvariant(); LongLeverArmSupport(); std::cout<<"All direction tests passed\\n";}'
} > "$d/lever.cpp"
g++-9 -std=c++17 -I /usr/include/eigen3 -I "$src/include" "$d/lever.cpp" -Ldevel/lib -Wl,-rpath,"$PWD/devel/lib" -lsaif -o "$d/lever"
"$d/lever"
