#!/bin/bash
set -e
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH" PYTHONPATH="$PWD/scripts:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 PYTHONDONTWRITEBYTECODE=1
date
/usr/bin/python3 -B validation/hawkins_drift/outbound/horizon/driver.py "$1"
date
