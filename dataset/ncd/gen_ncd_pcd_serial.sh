#!/usr/bin/env bash
# Export front-end PCDs for Quad-Easy and Quad-Medium in sequence.
set -euo pipefail

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: bash gen_ncd_pcd_serial.sh [OUTPUT_DIR]'
  exit 0
fi
if (( $# > 1 )) || [[ "${1:-}" == -* ]]; then
  echo 'Usage: bash gen_ncd_pcd_serial.sh [OUTPUT_DIR]' >&2
  exit 2
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -n "${1:-}" ]]; then
  output="$1"
  mkdir -p -- "$(dirname -- "$output")"
  mkdir -- "$output"
else
  output_root="$script_dir/../../src/sa_livo/Log/ncd_direct"
  mkdir -p -- "$output_root"
  output="$(mktemp -d "$output_root/pcd.XXXXXXXX")"
fi
output="$(cd "$output" && pwd)"

for sequence in easy medium; do
  bash "$script_dir/run_ncd_direct.sh" "$sequence" --output "$output/$sequence" --save-pcd
done
echo "Both sequences exported: $output"
