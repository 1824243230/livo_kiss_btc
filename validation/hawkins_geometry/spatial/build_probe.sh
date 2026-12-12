#!/bin/bash
# Run after the regular project build, from the workspace root.
set -eo pipefail
source /opt/ros/noetic/setup.bash
export LD_LIBRARY_PATH="$PWD/devel/lib:$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
here=$(dirname "$0")
tmp=$(mktemp -d)
cleanup_probe() {
    for file in "$tmp/probe" "$tmp/near.bin"; do
        if test -f "$file"; then unlink "$file"; fi
    done
    rmdir "$tmp"
}
trap cleanup_probe EXIT
query="$1/queries/$2.pcd"
g++-9 -fno-access-control -O1 -std=c++17 -Isrc/sa_livo/include "$here/new_wall.cpp" \
    -Ldevel/lib -llocalization $(pkg-config --cflags --libs pcl_io-1.10) -o "$tmp/probe"
/usr/bin/python3 -B "$here/wall_replay.py" "$1" "$2" "$3" > "$tmp/near.bin"
"$tmp/probe" "$query" < "$tmp/near.bin"
