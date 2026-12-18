#!/usr/bin/env bash
# Rebuild metrics only from saved runs and the original references.
set -euo pipefail
cd "$(dirname "$0")/.."
export OPENBLAS_NUM_THREADS=1
for tool in score windows plot tables report check; do
  /usr/bin/python3 -B "tools/$tool.py"
done
