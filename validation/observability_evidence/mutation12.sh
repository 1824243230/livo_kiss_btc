#!/bin/bash
set -eu
d=validation/observability_evidence
src=src/yh_livo
sed 's/U.transpose()\*L.transpose()\*rhs/U.transpose()*rhs/' "$src/src/frontend/saif.cpp" > "$d/broken-saif.cpp"
{
  echo '#include "saif.h"'
  echo '#include <iostream>'
  echo 'using V3D=Eigen::Vector3d;'
  echo '#define REQUIRE(x) if(!(x)){ std::cerr << #x << " failed" << std::endl; exit(1); }'
  sed -n '3,/^void RejectInvalidPriorAndReplayLegacy/{ /^void RejectInvalidPriorAndReplayLegacy/!p; }' "$src/tests/estimation_result_test.cpp"
  echo '} int main() {NormalizedSupportInvariant();}'
} > "$d/invariant.cpp"
g++-9 -std=c++17 -I /usr/include/eigen3 -I "$src/include" -c "$d/invariant.cpp" -o "$d/invariant.o"
g++-9 "$d/invariant.o" -Ldevel/lib -Wl,-rpath,"$PWD/devel/lib" -lsaif -o "$d/original"
"$d/original"
echo 'original passed'
g++-9 -std=c++17 -I /usr/include/eigen3 -I "$src/include" "$d/broken-saif.cpp" "$d/invariant.o" -o "$d/mutated"
if "$d/mutated"; then exit 1; fi
echo 'mutation detected'
