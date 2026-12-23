#!/usr/bin/env bash
# Invoke from the project root, with an unused result directory.
set -e
source devel/setup.bash
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:?result root required}"
camera="${2:-cam0}"
cfg="$PWD/src/yh_livo/config"
case "$camera" in
  cam0) camfile=camera_ncd.yaml; rig=ncd2021_c1 ;;
  cam3) camfile=camera_ncd_cam3.yaml; rig=ncd2021_c1_cam3 ;;
  *) exit 2 ;;
esac
for seq in easy medium; do
  case "$seq" in
    easy) bag=2021-07-01-10-37-38-quad-easy ;;
    medium) bag=2021-07-01-11-31-35_0-quad-medium ;;
  esac
  for mode in native directional robust; do
    d="$out/${seq}_${camera}/$mode"
    mkdir -p "$(dirname "$d")"
    mkdir "$d"
    echo "$(date -Ins) $seq $camera $mode"
    args=(yh_livo mapping_livo_loop.launch "params_file:=$cfg/ncd.yaml" "camera_params_file:=$cfg/$camfile"
          "calibration_id:=$rig" "direct_bag_path:=$PWD/dataset/$bag/$bag.bag" "output_dir:=$d"
          "seq_name:=benchmark_${seq}_${camera}_${mode}" loop_enabled:=false img_rate_hz:=0
          record_observations:=true save_pcd:=false use_sim_time:=false)
    if [[ $mode != native ]]; then
      profile=super_livo
      if [[ $mode == robust ]]; then profile=robust_livo; fi
      args+=("frontend_profile_file:=$here/ncd_directional.yaml" "refinement_profile_file:=$cfg/hilti_exp18_$profile.yaml")
    fi
    printf '%q ' roslaunch --skip-log-check "${args[@]}" > "$d/command.sh"
    printf '\n' >> "$d/command.sh"
    roslaunch --dump-params "${args[@]}" > "$d/params.yaml"
    date -Ins > "$d/start.txt"
    code=0
    /usr/bin/python3 src/yh_livo/tests/run_ros_test.py --timeout 1200 -- roslaunch --skip-log-check "${args[@]}" > "$d/launch.log" 2>&1 || code=$?
    date -Ins > "$d/finish.txt"
    echo "$code" > "$d/exit_code.txt"
    for file in imu.txt mat_pre.txt mat_out.txt; do
      if [[ -s src/yh_livo/Log/$file ]]; then gzip -c "src/yh_livo/Log/$file" > "$d/$file.gz"; fi
    done
    if [[ $code != 0 ]] || ! grep -aq 'process has finished cleanly' "$d/launch.log" || ! grep -aq 'DIRECT BAG.*finished:' "$d/launch.log"; then
      echo "Incomplete $d"; tail -15 "$d/launch.log"; continue
    fi
    grep -a 'DIRECT BAG.*finished:' "$d/launch.log"
    wc -l "$d/raw_trajectory.tum"
    /usr/bin/python3 -B dataset/ncd/eval_ncd_ape.py "$d/raw_trajectory.tum" "dataset/ground_truth/gt-nc-quad-$seq.csv" --rig "$here/../provenance/halo.urdf.xacro" > "$d/ape.txt" 2>&1 || echo 'review APE'
    cat "$d/ape.txt"
  done
done
