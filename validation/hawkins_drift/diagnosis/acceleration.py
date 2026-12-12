"""Sensor-only consistency check on the diagnostic stream from motion/extract.py."""

import argparse
from pathlib import Path
import struct

import numpy as np
from scipy.spatial.transform import Rotation


def data(path):
    with path.open('rb') as f:
        while header := f.read(24):
            _,end,nimu,npts = struct.unpack('<QdII',header)
            imu = np.frombuffer(f.read(nimu*56),dtype='<f8').reshape(nimu,7)
            f.seek(npts*16,1)
            yield end,imu


def check(points,path):
    table = np.loadtxt(points)
    times = table[:,1]
    scans = list(data(path))
    stamps = np.array([end for end,_ in scans])
    # The .dat stream omits the launch stamp. Require a unique timestamp sequence.
    starts = [k for k in range(len(scans)-len(table)+1)
              if np.allclose(stamps[k:k+len(table)]-stamps[k],times,atol=1.e-5,rtol=0.)]
    if len(starts)!=1:
        raise ValueError('timestamp sequence ambiguous')
    start, = starts
    force = [np.linalg.norm(imu[:,1:4],axis=1).max() for _,imu in scans[start:start+len(table)]]
    R = Rotation.from_matrix([[.999991859723,-.000516138108,.004001760674],
                              [.000519624185,.999999486419,-.000870145088],
                              [-.004001309504,.000872217416,.999991614344]])
    lever = R.inv().apply([.08,.029,.03])
    inertial = table[:,2:5] - Rotation.from_quat(table[:,8:12]).apply(lever)
    speed = np.diff(inertial,axis=0) / np.diff(times)[:,None]
    acceleration = np.diff(speed,axis=0) / ((times[2:]-times[:-2])*.5)[:,None]
    mag = np.linalg.norm(acceleration,axis=1)
    # The difference of two secant velocities is a triangular integral of
    # acceleration. Divide by the spacing of the midpoints and use the
    # triangle inequality for gravity and specific force. This generous
    # sampled envelope is a diagnostic, not a guarantee between samples.
    envelope = np.maximum(force[2:],force[1:-1])+9.81
    print(points.name,'pairs',len(mag),'outside sampled envelope',int(np.sum(mag>envelope)))
    for k in np.argsort(-mag/envelope)[:5]:
        print(' t={:.3f}s estimated={:.2f} m/s² envelope={:.2f} m/s² v_x={:.2f}→{:.2f} m/s'.format(
            times[k+2],mag[k],envelope[k],speed[k,0],speed[k+1,0]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probes',type=Path,nargs='+')
    for p in parser.parse_args().probes:
        check(p,p.with_name(p.stem.split('-')[-1]+'.bin'))
