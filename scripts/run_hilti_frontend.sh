#!/usr/bin/env bash
# Run each variant in its own ROS master. Keep the bag and sensor clocks unchanged.
set -e
cd "$(dirname "$0")/.."
source devel/setup.bash
set -uo pipefail
mode=${1:-livo}
case "$mode" in
  livo) lio=false ;;
  lio)  lio=true ;;
  *) echo "Usage: $0 [livo|lio] [control|closest|neighbors|retry|combined|all|recommended|robust] ..." >&2; exit 2 ;;
esac
if (( $# )); then shift; fi
if (( $# == 0 )); then set -- control closest neighbors retry combined all; fi
bag="$PWD/dataset/Hilti-2021_exp18_corridor_lower_gallery_2/exp18_corridor_lower_gallery_2.bag"
out=${OUTPUT_DIR:-"$PWD/src/sa_livo/Log/hilti_frontend_${mode}_$(date +%Y%m%d_%H%M%S)"}
mkdir -p "$out"
out="$(realpath "$out")"
dirs=()
for name in "$@"; do
  closest=false neighbors=false retry=false
  case "$name" in
    control) ;;
    recommended) ;;
    robust) [[ "$mode" == livo ]] || { echo "robust requires livo" >&2; exit 2; } ;;
    closest) closest=true ;;
    neighbors) neighbors=true ;;
    retry) retry=true ;;
    combined) neighbors=true retry=true ;;
    all) closest=true neighbors=true retry=true ;;
    *) echo "Unknown variant $name" >&2; exit 2 ;;
  esac
  dest="$out/$name"
  mkdir "$dest"
  dirs+=("$dest")
  echo "Replaying $mode into $dest"
  args=(sa_livo hilti_exp18.launch "direct_bag_path:=$bag" "output_dir:=$dest"
        loop_enabled:=false record_observations:=true "lio_only:=$lio")
  if [[ "$name" == robust ]]; then
    args+=(robust_livo:=true)
  elif [[ "$name" == recommended ]]; then
    args+=(super_lio:=true)
  else
    profile="$dest/profile.yaml"
    cat > "$profile" <<EOF
preprocess:
  closest_to_center_en: $closest
lio:
  ordered_neighbors_en: $neighbors
  selective_reassoc_en: $retry
EOF
    args+=(enhanced:=true "refinement_profile_file:=$profile")
  fi
  roslaunch --dump-params "${args[@]}" > "$dest/params.yaml"
  /usr/bin/python3 src/sa_livo/tests/run_ros_test.py --timeout 900 -- \
    roslaunch --skip-log-check "${args[@]}" > "$dest/launch.log" 2>&1
  /usr/bin/python3 -B scripts/evaluate_hilti_frontend.py "$dest"
done
if (( ${#dirs[@]} > 1 )); then
  /usr/bin/python3 -B scripts/evaluate_hilti_frontend.py "${dirs[@]}"
fi
