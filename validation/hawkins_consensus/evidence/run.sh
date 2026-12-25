#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
root="$(realpath ../../..)"
work="$(mktemp -d "$PWD/mixed.XXXXXX")"
clean_mixed_probe() {
  for path in "$work"/*; do
    if [[ -f "$path" ]]; then unlink "$path"; fi
  done
  rmdir "$work"
}
trap clean_mixed_probe EXIT
rays="$root/validation/hawkins_geometry/runs/final/localization/C5/assets/outbound.rays"
cp check.cpp "$work"
for variant in baseline unsafe-control guarded; do
  cp "$root"/src/yh_livo/{src/localization/map_evidence.cpp,include/map_evidence.h} "$work"
  if [[ $variant != baseline ]]; then
    patch -s -d "$work" -p4 < "$variant.patch"
  fi
  clang++ -std=c++17 -O2 -I"$root/src/yh_livo/include" -I/usr/local/include/pcl-1.12 -I/usr/include/eigen3 $(pkg-config --cflags opencv4) "$work/check.cpp" -o "$work/probe" -L/usr/local/lib -lopencv_features2d -lopencv_core -lcrypto
  echo "$variant"
  failed=0
  "$work/probe" || failed=$?
  case "$variant" in
    baseline) test "$failed" = 1 ;;
    unsafe-control) test "$failed" = 2 ;;
    guarded) test "$failed" = 0 ;;
  esac
  "$work/probe" "$rays" > "$work/$variant.votes"
  paste "$work/baseline.votes" "$work/$variant.votes" | sort | uniq -c
  paste "$work/baseline.votes" "$work/$variant.votes" | awk '$1 != $2 && ($1 != 0 || $2 != 1){exit 1}'
done
