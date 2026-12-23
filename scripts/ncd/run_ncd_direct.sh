#!/usr/bin/env bash
# Replay the local NCD 2021 Quad bags in SA-LIVO.
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: run_ncd_direct.sh {easy|medium|both} [--output DIR] [--camera cam3|cam0] [--eval] [--save-pcd] [--loop]
  easy, medium   Replay one sequence (quad-easy and quad-medium are aliases).
  both           Replay easy, then medium, in separate output subdirectories.
  --output DIR   Create a new result directory (default: src/yh_livo/Log/ncd_direct/<unique run>).
  --camera ID    Use cam3 (the supplied calibration) or cam0 (front right).
  --eval         Score the front end (ape.txt) and, with --loop, the optimized trajectory (optimized_ape.txt).
  --save-pcd     Export the raw and downsampled front-end maps.
  --loop         Enable loop closure and save the optimized trajectory and map.
USAGE
}

case "${1:-}" in
  easy|quad-easy) sequences=(easy) ;;
  medium|quad-medium) sequences=(medium) ;;
  both) sequences=(easy medium) ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
shift

output=
camera=cam3
evaluate=false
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
    --camera)
      case "${2:-}" in
        cam0|cam3) camera="$2"; shift 2 ;;
        *) echo '--camera requires cam3 or cam0' >&2; exit 2 ;;
      esac
      ;;
    --eval) evaluate=true; shift ;;
    --save-pcd) save_pcd=true; shift ;;
    --loop) loop_enabled=true; shift ;;
    *) usage >&2; exit 2 ;;
  esac
done

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd "$script_dir/../.." && pwd)"
package="$workspace/src/yh_livo"
if [[ ! -f /opt/ros/noetic/setup.bash || ! -f "$workspace/devel/setup.bash" ||
      ! -x "$workspace/devel/lib/yh_livo/fastlivo_mapping" ]]; then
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
  label="${sequences[0]}"
  if (( ${#sequences[@]} == 2 )); then label=both; fi
  output_root="$package/Log/ncd_direct"
  mkdir -p -- "$output_root"
  output="$(mktemp -d "$output_root/$label.XXXXXXXX")"
fi
output="$(cd "$output" && pwd)"

run_sequence() {
  local sequence="$1" result="$2" bag_name
  case "$sequence" in
    easy) bag_name=2021-07-01-10-37-38-quad-easy ;;
    medium) bag_name=2021-07-01-11-31-35_0-quad-medium ;;
  esac
  local data_dir="$workspace/dataset/$bag_name"
  local bag="$data_dir/$bag_name.bag" gt="$data_dir/gt-nc-quad-$sequence.csv"
  if [[ ! -s "$bag" ]]; then
    echo "Bag missing or empty: $bag" >&2
    return 1
  fi
  if "$evaluate" && [[ ! -s "$gt" ]]; then
    echo "Ground truth missing or empty: $gt" >&2
    return 1
  fi

  local seq_name="ncd_${sequence}_${camera}_$(date -u +%Y%m%dT%H%M%S%N)_$$"
  local launch_log="$result/launch.log"
  echo "Replaying $bag ($camera)"
  echo "Output: $result"
  if ! ROS_LOG_DIR="$result/ros" roslaunch --skip-log-check yh_livo ncd.launch \
      "camera:=$camera" "direct_bag_path:=$bag" "output_dir:=$result" use_sim_time:=false \
      "loop_enabled:=$loop_enabled" "save_pcd:=$save_pcd" "seq_name:=$seq_name" \
      > "$launch_log" 2>&1; then
    echo "ROS launch failed. See $launch_log" >&2
    return 1
  fi

  # A required node can fail without a nonzero roslaunch exit code.
  if ! grep -aFq 'process has finished cleanly' "$launch_log" ||
     ! grep -aEq '\[ DIRECT BAG \] finished: imu=[1-9][0-9]* lidar=[1-9][0-9]* img=[1-9][0-9]*' "$launch_log" ||
     [[ ! -s "$result/raw_trajectory.tum" ]]; then
    echo "Replay did not produce a complete trajectory. See $launch_log" >&2
    return 1
  fi

  if "$save_pcd"; then
    local product
    local products=(all_raw_points.pcd all_raw_points.pcd.yaml
                    all_downsampled_points.pcd all_downsampled_points.pcd.yaml)
    for product in "${products[@]}"; do
      if [[ ! -s "$package/Log/PCD/${seq_name}_$product" ]]; then
        echo "Missing front-end PCD output: $product. See $launch_log" >&2
        return 1
      fi
    done
    for product in "${products[@]}"; do
      mv -- "$package/Log/PCD/${seq_name}_$product" "$result/${product#all_}"
    done
  fi
  if "$loop_enabled" &&
     [[ ! -s "$result/optimized_trajectory.tum" || ! -s "$result/optimized_map.pcd" ||
        ! -s "$result/optimized_map.pcd.yaml" || ! -s "$result/backend_summary.json" ]]; then
    echo "Missing loop-closure output. See $launch_log" >&2
    return 1
  fi
  if "$evaluate"; then
    echo "Front-end trajectory APE"
    /usr/bin/python3 "$script_dir/eval_ncd_ape.py" "$result/raw_trajectory.tum" "$gt" | tee "$result/ape.txt"
    if "$loop_enabled"; then
      echo "Loop-optimized trajectory APE"
      /usr/bin/python3 "$script_dir/eval_ncd_ape.py" "$result/optimized_trajectory.tum" "$gt" | tee "$result/optimized_ape.txt"
    fi
  fi
  echo "Completed: $result"
}

for sequence in "${sequences[@]}"; do
  result="$output"
  if (( ${#sequences[@]} > 1 )); then
    result="$output/$sequence"
    mkdir -- "$result"
  fi
  run_sequence "$sequence" "$result"
done
