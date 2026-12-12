#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
export ROS_HOME="$PWD/validation/hawkins_frontend/.ros" ROS_IP=127.0.0.1 OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
test -s validation/hawkins_v2/input/outbound.bag
/usr/bin/python3 validation/hawkins_frontend/batch.py "$@"
