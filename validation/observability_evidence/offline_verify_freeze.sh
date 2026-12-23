#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash; source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH" OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
bin=devel/lib/yh_livo
e=validation/observability_evidence
export ROS_HOME="$PWD/$e/offline_ros"
mkdir -p "$ROS_HOME"
while ! grep -q 'Built target offline_mapping$' "$e"/offline_freeze_build.log; do
  if grep -q 'error:' "$e"/offline_freeze_build.log; then exit 1; fi
  sleep 1
done
sed 's/hawkins_vlp16_mei/incorrect_rig/' "$e"/provisional2.json > "$e"/negative.json
sed 's/1517157350904154062/1517157350901140000/' "$e"/provisional2.json > "$e"/cross.json
sed 's/"bag": "fe0dc/"bag": "dbbad/' "$e"/provisional2.json > "$e"/sha.json
for m in negative cross sha; do
  if "$bin"/offline_mapping --manifest "$e"/"$m".json --inspect; then echo 'negative case failed'; exit 1; fi
done
/usr/bin/time -v "$bin"/offline_mapping --manifest "$e"/provisional2.json --output "$e"/provisional2-map
"$bin"/offline_mapping --verify "$e"/provisional2-map
cmp <(awk '{print $1}' "$e"/provisional2-map/raw_trajectory.tum) <(awk '{print $1}' "$e"/provisional2-map/optimized_trajectory.tum)
while ! grep -q 'Built target loop_pipeline_test$' "$e"/offline_freeze_build.log; do
  if grep -q 'error:' "$e"/offline_freeze_build.log; then exit 1; fi
  sleep 1
done
for x in UniqueObservationSupport RejectBrokenIntervals NoLoopJointRecovery PreserveTurnsAndNullspace; do
  "$bin"/loop_pipeline_test --case "$x"
done
(cd build/yh_livo && ctest -V --output-on-failure -R '^(loop_map_export_test)$')
