#!/usr/bin/env bash
# Replay a local NCD 2021 ROS 1 bag in SA-LIVO.
set -euo pipefail

usage() {
  echo 'Usage: bash run_ncd_direct.sh {easy|medium} [--output DIR] [--save-pcd] [--loop]'
}

case "${1:-}" in
  easy|quad-easy) sequence=easy; bag_name=2021-07-01-10-37-38-quad-easy ;;
  medium|quad-medium) sequence=medium; bag_name=2021-07-01-11-31-35_0-quad-medium ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
shift

output=
save_pcd=false
loop_enabled=false
while (( $# )); do
  case "$1" in
    --output)
      if (( $# < 2 )) || [[ -z "$2" || "$2" == --* ]]; then
        echo '--output requires a directory' >&2
        exit 2
      fi
      output="$2"
      shift 2
      ;;
    --save-pcd) save_pcd=true; shift ;;
    --loop) loop_enabled=true; shift ;;
    *) usage >&2; exit 2 ;;
  esac
done

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
bag="$workspace/dataset/$bag_name/$bag_name.bag"
package="$workspace/src/sa_livo"
if [[ ! -s "$bag" ]]; then
  echo "Bag missing or empty: $bag" >&2
  exit 1
fi
if [[ ! -f /opt/ros/noetic/setup.bash || ! -f "$workspace/devel/setup.bash" ||
      ! -x "$workspace/devel/lib/sa_livo/fastlivo_mapping" ]]; then
  echo "ROS Noetic and a built SA-LIVO workspace are required: $workspace" >&2
  exit 1
fi

# ROS and catkin setup scripts may read unset variables.
set +u
source /opt/ros/noetic/setup.bash
source "$workspace/devel/setup.bash"
set -u

if [[ -n "$output" ]]; then
  mkdir -p -- "$(dirname -- "$output")"
  mkdir -- "$output"
else
  output_root="$package/Log/ncd_direct"
  mkdir -p -- "$output_root"
  output="$(mktemp -d "$output_root/$sequence.XXXXXXXX")"
fi
output="$(cd "$output" && pwd)"
seq_name="ncd_${sequence}_$(date -u +%Y%m%dT%H%M%S%N)_$$"
launch_log="$output/launch.log"

echo "Replaying $bag"
echo "Output: $output"
if ! ROS_LOG_DIR="$output/ros" roslaunch --skip-log-check sa_livo ncd.launch \
    camera:=cam0 "direct_bag_path:=$bag" "output_dir:=$output" use_sim_time:=false \
    "loop_enabled:=$loop_enabled" "save_pcd:=$save_pcd" "seq_name:=$seq_name" \
    > "$launch_log" 2>&1; then
  echo "ROS launch failed. See $launch_log" >&2
  exit 1
fi

# A required node can fail without a nonzero roslaunch exit code.
if ! grep -aFq 'process has finished cleanly' "$launch_log" ||
   ! grep -aEq '\[ DIRECT BAG \] finished: imu=[1-9][0-9]* lidar=[1-9][0-9]* img=[1-9][0-9]*' "$launch_log" ||
   [[ ! -s "$output/raw_trajectory.tum" ]]; then
  echo "Replay did not produce a complete trajectory. See $launch_log" >&2
  exit 1
fi

if "$save_pcd"; then
  # The front-end PCD exporter names its products using evo/seq_name.
  products=(all_raw_points.pcd all_raw_points.pcd.yaml
            all_downsampled_points.pcd all_downsampled_points.pcd.yaml)
  for product in "${products[@]}"; do
    file="$package/Log/PCD/${seq_name}_$product"
    if [[ ! -s "$file" ]]; then
      echo "Missing front-end PCD output: $file. See $launch_log" >&2
      exit 1
    fi
  done
  for product in "${products[@]}"; do
    mv -- "$package/Log/PCD/${seq_name}_$product" "$output/${product#all_}"
  done
fi
if "$loop_enabled" &&
   [[ ! -s "$output/optimized_trajectory.tum" || ! -s "$output/optimized_map.pcd" ||
      ! -s "$output/optimized_map.pcd.yaml" || ! -s "$output/backend_summary.json" ]]; then
  echo "Missing loop-closure output. See $launch_log" >&2
  exit 1
fi
echo "Completed: $output"
