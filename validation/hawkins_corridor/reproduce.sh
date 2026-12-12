#!/bin/bash
# Run from a new directory under validation and preserve the original evidence.
set -eo pipefail
original="$(cd "$(dirname "$0")" && pwd)"
cd "$original/../.."
out="$(mktemp -d "$PWD/validation/hawkins_repeat_XXXXXXXX")"
echo "Replay output $out"
cp "$original"/*.py "$original"/{plans.json,replay.sh} "$out/"
mkdir "$out/input"
cp -n src/livox_ros_driver2/package_ROS1.xml src/livox_ros_driver2/package.xml
./build.sh --make-args decode_velodyne_bag rectify_mei_bag fastlivo_mapping ncd_btc_replay ncd_motion_match >"$out/build.log" 2>&1
export ROS_HOME="$PWD/.ros" ROS_IP=127.0.0.1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 MPLCONFIGDIR="$PWD/.ros/mpl"
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
bin="$PWD/devel/lib/sa_livo"
src="$PWD/bag/SubT_MRS_Hawkins_Long_Corridor_RC/Long_Corridor_Rosbag/raw_data_core_2023-07-25-03-01-44.bag"
cd "$out"
/usr/bin/python3 prepare.py
"$bin/decode_velodyne_bag" "$src" input/decoded.bag /opt/ros/noetic/share/velodyne_pointcloud/params/VLP16db.yaml --images >decode.log 2>&1
"$bin/rectify_mei_bag" input/decoded.bag input/livo.bag rectify.yaml >rectify.log 2>&1
/usr/bin/python3 check_starts.py
/usr/bin/python3 slice.py
mapfile -t segments < <(/usr/bin/python3 -c 'import json
for k,v in json.load(open("plans.json")).items(): print("%s,%s,%s"%(k,v[0],v[1]))')
/usr/bin/python3 slice.py "${segments[@]}"
for pass in outbound full off; do bash replay.sh "$pass"; done
/usr/bin/python3 score_loop.py --mapping full/mapping --output full/loop_score
/usr/bin/python3 btc_diagnostic.py
for plan in return static_0 motion_155 motion_205 motion_239; do bash replay.sh localize "$plan"; done
/usr/bin/python3 score_runs.py
/usr/bin/python3 plot.py
/usr/bin/python3 static_search.py
/usr/bin/python3 verify.py >verification.txt
cat verification.txt
