#!/bin/bash
set -eu
d=validation/hawkins_drift/speed
export LD_LIBRARY_PATH="$PWD/$d:$PWD/.deps/install/lib:$PWD/devel/lib:/opt/ros/noetic/lib" OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
"$d/$1" "$PWD/validation/hawkins_consensus/runs/confirmed" > "$d/$2.txt" 2>"$d/$2.log"
cat "$d/$2.log"
