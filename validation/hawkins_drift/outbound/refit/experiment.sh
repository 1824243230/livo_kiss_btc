#!/bin/bash
set -e
src=validation/hawkins_drift/outbound/refit
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH" PYTHONPATH="$PWD/scripts:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
date
/usr/bin/python3 -B "$src/build.py" "$1" >"$src/$1-build.log" 2>&1
date
/usr/bin/python3 -B "$src/trial.py" "$1-trial" "$1" > "$src/$1-trial.log" 2>&1
date
/usr/bin/python3 -B "$src/../summary.py" "$src/$1-trial"
