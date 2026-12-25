#!/bin/bash
# Isolated ROS master for each mapping pass or external 1x localization replay.
set -eo pipefail
OUT="$(cd "$(dirname "$0")" && pwd)"
cd "$OUT/../.."
export ROS_HOME="$PWD/.ros" ROS_IP=127.0.0.1 OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$PWD/scripts:$PYTHONPATH"
set -u
run_ros() {
  /usr/bin/python3 src/yh_livo/tests/run_ros_test.py --timeout 1200 -- "$@"
}
case "$1" in
  full|outbound|off)
    tag="$1"
    bag=livo
    loop=true
    if [[ "$tag" == outbound ]]; then bag=outbound; fi
    if [[ "$tag" == off ]]; then loop=false; fi
    folder="$OUT/$tag"
    test -x devel/lib/yh_livo/fastlivo_mapping
    test -s "$OUT/input/$bag.bag"
    mkdir "$folder"
    args=(yh_livo mapping_livo_loop.launch "params_file:=$OUT/sensor.yaml"
        "camera_params_file:=$OUT/camera.yaml" "direct_bag_path:=$OUT/input/$bag.bag"
        "output_dir:=$folder/mapping" "loop_enabled:=$loop" "seq_name:=hawkins_$tag"
        calibration_id:=hawkins_vlp16_mei)
    roslaunch --dump-params "${args[@]}" > "$folder/params.yaml"
    { time run_ros roslaunch "${args[@]}"; } > "$folder/mapping.log" 2>&1
    grep -F '[ DIRECT BAG ] finished:' "$folder/mapping.log"
    test -s "$folder/mapping/raw_trajectory.tum"
    if [[ "$loop" == true ]]; then
      cat "$folder/mapping/backend_summary.json"
      test -s "$folder/mapping/optimized_map.pcd.yaml"
    fi
    ;;
  localize)
    run_ros /usr/bin/python3 "$OUT/localize.py" "${@:2}"
    ;;
  *) echo 'Expected outbound, full, off, or localize PLAN'; exit 1 ;;
esac
