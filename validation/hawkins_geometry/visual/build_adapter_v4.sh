#!/bin/bash
set -eu
# Run in the repository root, after the project build.
here=$(dirname "$0")
g++-9 -std=c++17 -O1 -fPIC -shared -Isrc/sa_livo/include -isystem /usr/include/pcl-1.10 \
    -isystem /usr/include/eigen3 -isystem /usr/include/opencv4 "$here/catalogue_v4.cpp" \
    -Ldevel/lib -Wl,-z,defs -llocalization -lopencv_features2d -lopencv_imgproc -lopencv_core -o "${1:?output path for adapter.so}"
