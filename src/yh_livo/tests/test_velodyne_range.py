"""End-to-end VLP-16 range filtering with one synthetic scan, no ROS master."""
import json
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

import rosbag
import rospy
from sensor_msgs.msg import Imu
from velodyne_msgs.msg import VelodynePacket, VelodyneScan


def check(executable, calibration, work):
    raw = work / 'raw.bag'
    t = rospy.Time(1234, 1000)
    scan = VelodyneScan()
    scan.header.stamp = t
    payload = bytearray(1206)
    for i in range(12):
        struct.pack_into('<HH', payload, i * 100, 0xeeff, i * 40)
        for j in range(32):
            # Distances in 2 mm units, giving 0.2, 1, 3 and 4 metres.
            struct.pack_into('<HB', payload, i * 100 + 4 + 3*j, (100, 500, 1500, 2000)[j % 4], 85)
    payload[1204:] = bytes((0x37, 0x22))
    scan.packets = [VelodynePacket(stamp=t, data=bytes(payload))]
    imu = Imu()
    imu.header.stamp = t
    with rosbag.Bag(str(raw), 'w') as bag:
        bag.write('/imu/data', imu, t)
        bag.write('/velodyne_packets', scan, t)

    for name, threshold, count, options in [
            ('legacy', 2., 192, []),
            ('near', .6, 288, ['--images', '--min-range', '0.6']),
            ('far', 3.5, 96, ['--min-range', '3.5'])]:
        dest = work / (name + '.bag')
        subprocess.run([executable, raw, dest, calibration, *options], check=True)
        stats = json.loads(Path(str(dest)+'.json').read_text())
        assert stats['range_m'] == [threshold, 150] and stats['points'] == count
        with rosbag.Bag(str(dest)) as bag:
            topic, msg, stamp = next(bag.read_messages(topics=['/velodyne_points']))
            assert msg.width == count and stamp == msg.header.stamp == t
            assert ('/imu/data' if '--images' in options else '/handsfree/imu') in bag.get_type_and_topic_info().topics

    invalid = work / 'invalid.bag'
    for x in ['0', '-1', 'nan', 'inf', '150', '1m']:
        r = subprocess.run([executable, raw, invalid, calibration, '--min-range', x])
        assert r.returncode == 2 and not invalid.exists()


if __name__ == '__main__':
    with TemporaryDirectory() as directory:
        check(sys.argv[1], sys.argv[2], Path(directory))
