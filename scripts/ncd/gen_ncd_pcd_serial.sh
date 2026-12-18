#!/usr/bin/env bash
# Export front-end PCDs for Quad-Easy and Quad-Medium in sequence.
set -euo pipefail

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: gen_ncd_pcd_serial.sh [OUTPUT_DIR]'
  exit 0
fi
if (( $# > 1 )) || [[ "${1:-}" == -* ]]; then
  echo 'Usage: gen_ncd_pcd_serial.sh [OUTPUT_DIR]' >&2
  exit 2
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
args=(both --save-pcd)
if [[ -n "${1:-}" ]]; then args+=(--output "$1"); fi
exec bash "$script_dir/run_ncd_direct.sh" "${args[@]}"
