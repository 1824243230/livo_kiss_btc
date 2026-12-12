"""Print every tenth matched relative motion for a single scored batch."""

from collections import defaultdict
from pathlib import Path
import argparse
import numpy as np

from drift import load


def trace(path):
    data, _ = load(path)
    groups = defaultdict(list)
    for k in sorted(data):
        sample = data[k]
        groups[(sample['start'],sample['attempt'])].append(sample)
    fields = ('elapsed_s','ref_x','ref_y','ref_z','local_x','local_y','local_z',
              'dx_m','dy_m','dz_m','rx_deg','ry_deg','rz_deg','range_error_m')
    for (start,attempt), samples in groups.items():
        print(start,attempt,'time, ref.xyz, relative.xyz, local error.xyz, angle.error.xyz deg, radial.err')
        for index in sorted(set(range(0,len(samples),10)) | {len(samples)-1}):
            print(*np.round([samples[index][k] for k in fields],3))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    trace(parser.parse_args().run.resolve())
