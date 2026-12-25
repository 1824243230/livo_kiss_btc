#!/usr/bin/python3
"""Offline RC2 calibration, firing-time and held-out end-wall audit.

Without --runs the result is a coverage preflight only. The common reserved
set is defined before sorting by time, even when two packets overlap. A
negative chord minus wall distance is conditional on a static, common wall.
No pose, calibration or score is adjusted by this diagnostic.
"""
import argparse
from collections import Counter
import csv
import hashlib
from itertools import zip_longest
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from evaluate_hawkins import REFERENCE, load
from hawkins_recovery import ROOT, dump, require, sha

RECTIFY = ROOT / 'validation/hawkins_corridor/rectify.yaml'
LEGS = {'outbound': (95., 125., 1), 'return': (150., 185., -1)}
REFERENCE_SHA = 'e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64'
# The two endpoints of a depth comparison each have a 0.18 m fit gate.
DEPTH_GATE = .18
MIN_PAIRS = 5


def rectification_map(rect):
    """Independent MEI projection of each rectified pinhole ray."""
    mei, pin = rect['mei'], rect['virtual_camera']
    k, v = (np.reshape(c['K'], (3, 3)) for c in (mei, pin))
    row, col = np.indices((pin['height'], pin['width']))
    x, y = (col - v[0, 2])/v[0, 0], (row - v[1, 2])/v[1, 1]
    z = 1. + mei['xi'][0]*np.sqrt(1. + x*x + y*y)
    x, y = x/z, y/z
    r2 = x*x + y*y
    k1, k2, p1, p2 = mei['D']
    radial = 1. + k1*r2 + k2*r2*r2
    u = k[0, 0]*(x*radial + 2.*p1*x*y + p2*(r2 + 2.*x*x)) + k[0, 2]
    v = k[1, 1]*(y*radial + 2.*p2*x*y + p1*(r2 + 2.*y*y)) + k[1, 2]
    return u.astype(np.float32), v.astype(np.float32)


def check_calibration(config, rect, mask):
    ref, ext = config['calibration_reference'], config['extrin_calib']

    def equal(actual, expected, name):
        a, b = np.asarray(actual), np.asarray(expected)
        require(a.shape == b.shape and np.allclose(a, b, atol=1.e-10, rtol=0.), name)

    def transform(key):
        m = np.array(ref[key]['data']).reshape(4, 4)
        u, _, vt = np.linalg.svd(m[:3, :3])
        m[:3, :3] = u @ vt
        require(np.linalg.det(m[:3, :3]) > 0 and np.linalg.norm(m[:3, 3]) < 1., key)
        return m

    il = transform('laser_to_imu')
    cl = np.linalg.solve(transform('rgb_camera_to_imu'), il)
    for mat, rot, translation in [(il, 'extrinsic_R', 'extrinsic_T'), (cl, 'Rcl', 'Pcl')]:
        equal(ext[rot], mat[:3, :3].ravel(), rot)
        equal(ext[translation], mat[:3, 3], translation)
    cam, pin, mei = config['camera'], rect['virtual_camera'], rect['mei']
    raw = ref['rgb_camera']
    require(rect['calibration_confirmed'] and raw['model_type'] == 'MEI'
            and cam['model'] == 'Pinhole' and cam['scale'] == 1., 'camera model')
    for c in (cam, pin, mei):
        require((c['width'], c['height']) == (raw['image_width'], raw['image_height']) == (640, 480),
                'image resolution')
    equal([cam['d'+str(i)] for i in range(4)], np.zeros(4), 'rectified distortion')
    equal(mei['xi'], [raw['mirror_parameters']['xi']], 'MEI xi')
    equal(mei['D'], [raw['distortion_parameters'][k] for k in ('k1', 'k2', 'p1', 'p2')], 'MEI D')
    k = raw['projection_parameters']
    equal(mei['K'], [k['gamma1'], 0., k['u0'], 0., k['gamma2'], k['v0'], 0., 0., 1.], 'MEI K')
    virtual = np.array(mei['K'])
    virtual[[0, 4]] /= 1. + mei['xi'][0]
    equal(pin['K'], virtual, 'virtual camera')
    equal([cam['fx'], cam['fy'], cam['cx'], cam['cy']], virtual[[0, 4, 2, 5]], 'pinhole')
    u, v = rectification_map(rect)
    valid = (u >= 0.) & (v >= 0.) & (u < mei['width']-1) & (v < mei['height']-1)
    require(np.array_equal(mask, valid*255), 'invalid rectification mask')

    pre = config['preprocess']
    require(pre['point_filter_num'] == 3 and not pre['feature_extract_enabled']
            and not config['localization']['enabled'] and pre['lidar_type'] == 2
            and pre['blind'] == .6 and pre['scan_line'] == 16, 'unsupported RC2 sampling')
    require(pre['velodyne_time_scale'] == 1000. and rect['image_rate_hz'] == 10.
            and rect['imu_acc_scale'] == 1. and all(config['time_offset'].get(key, 0.) == 0.
            for key in ('imu_time_offset', 'img_time_offset', 'exposure_time_init')), 'clock or IMU units')
    return dict(lever_arm_m=il[:3, 3].tolist(), valid_pixels=int(valid.sum()),
                rotation_IL=il[:3, :3].tolist(), transform_CL=cl.tolist(),
                camera_K=virtual.tolist(), image_rate_hz=10, imu_offset_s=0.)


def check_firings(blocks, packet_ns, offsets, rings, ranges):
    """Trace original PointCloud2 order to VLP-16 firing times and 2 mm raw ranges."""
    raw = blocks[:, :, 4:].reshape(-1, 32, 3)
    ticks = raw[:, :, 0] + np.uint16(256)*raw[:, :, 1]
    keep = ticks >= 300
    # At azimuth wrap the decoder reuses the preceding block's step. In
    # the first block it has no preceding step and skips that block.
    az = blocks[:, :2, 2] + np.uint16(256)*blocks[:, :2, 3]
    keep[::12] &= (az[:, 1] >= az[:, 0])[:, None]
    idx = np.flatnonzero(keep)
    require(len(idx) == len(offsets), 'different decoded return count')
    require(np.array_equal(rings, idx%16//2 + 8*(idx%2)), 'ring mismatch')
    require(np.max(np.abs(ticks.ravel()[idx]*.002 - ranges)) < .001, 'range mismatch')
    # 24 firings per packet. Packet timestamps can overlap, hence checking
    # actual offsets here instead of assuming a monotone input sequence.
    expected = np.asarray(packet_ns)[idx//384] + (idx//16 % 24)*55296 + (idx%16)*2304
    error = np.max(abs(offsets.astype(float)*1.e9 - expected))
    require(error < 10. and np.all(offsets >= 0.), 'point clock mismatch')
    return float(error)


def audit_sources(scans, runs, inputs, config):
    """Audit every nominal trial, failing on the first illegal original key."""
    expected = {f'/laserMapping/{section}/{key}': value
                for section in ('extrin_calib', 'camera', 'time_offset', 'preprocess', 'localization',
                                'common', 'imu')
                for key, value in config.get(section, {}).items()}
    trials = {}
    for group in ('B0', 'B', 'S', 'G', 'V', 'I', 'J'):
        for attempt in (1, 2):
            trial = runs / f'{group}-{attempt}'
            sealed = json.loads((trial/'sealed.json').read_text())
            path = trial/'recovery_sources.csv'
            for filename in ('manifest.json', 'params.yaml', path.name):
                if (filename == path.name and group in ('B0', 'B')
                        and filename not in sealed and not path.exists()):
                    continue
                require(filename in sealed and sha(trial/filename) == sealed[filename],
                        f'{trial}: modified or unsealed {filename}')
            info = json.loads((trial/'manifest.json').read_text())
            require(info['group'] == group, f'{trial}: group')
            for key, digest in inputs.items():
                require(info['inputs'].get(key) == digest, f'{trial}: mismatched {key}')
            params = yaml.safe_load((trial/'params.yaml').read_text())
            for key, value in expected.items():
                require(params.get(key) == value, f'{trial}: changed {key}')
            require(params.get('/laserMapping/time_offset/imu_time_offset', 0.) == 0.,
                    f'{trial}: IMU time offset')
            if 'common' in config:
                mask = Path(params['/laserMapping/common/image_valid_mask'])
                require(sha(mask) == inputs['mask'], f'{trial}: mask')
            # Legacy mapping has no candidate log. Its deterministic phase
            # is established by check_calibration and the frozen preprocessor.
            if not path.exists() and group in ('B0', 'B'):
                trials[trial.name] = dict(phase=0)
                continue
            with path.open(newline='') as stream:
                rows = csv.DictReader(stream)
                require({'scan_ns', 'index', 'role'} <= set(rows.fieldnames or ()), 'source schema')
                roles = Counter()
                for row in rows:
                    stamp, index = int(row['scan_ns']), int(row['index'])
                    require(stamp in scans, f'{trial}: unknown scan {stamp}')
                    require(0 <= index < scans[stamp], f'{trial}: invalid index {stamp}/{index}')
                    require(index%3 != 2, f'{trial}: held-out leak {stamp}/{index}')
                    require(row['role'] and (group not in ('B0', 'B') or index%3 == 0),
                            f'{trial}: unregistered source role or phase')
                    roles[row['role']] += 1
                require(roles, f'{trial}: missing source evidence')
                trials[trial.name] = dict(sources=roles, sha256=sha(path))
    return dict(trials=trials, reserved=sum(n//3 for n in scans.values()))


def _wall_samples(frames):
    """Fit only independently supported 2-D patches in the farthest cluster."""
    samples, reasons, ring_hist = [], Counter(), Counter()
    for time, points, rings in frames:
        _, counts = np.unique(rings, return_counts=True)
        lines = int((counts >= 3).sum())
        ring_hist[str(lines)] += 1
        if lines < 2:
            reasons['single_ring' if lines == 1 else 'sparse'] += 1
            continue
        if len(points) < 15:
            reasons['sparse'] += 1
            continue
        center = np.mean(points, axis=0)
        _, s, vt = np.linalg.svd(points-center, full_matrices=False)
        spread = s / np.sqrt(len(points))
        normal = vt[-1] if center @ vt[-1] >= 0 else -vt[-1]
        if spread[1] < .24 or spread[2] > .08 or center @ normal < .9*np.linalg.norm(center):
            reasons['poor_plane'] += 1
            continue
        samples.append((time, points, lines, normal))
    return samples, reasons, ring_hist


def _depth_at(t, samples):
    usable = [row for row in samples if abs(row[0]-t) < .36]
    if len(usable) < 4:
        return None
    times, depths, lines, sections = np.array(usable).T
    times -= t
    if times.min() > 1.e-8 or times.max() < -1.e-8 or np.ptp(sections) > 0:
        return None
    v, z = np.polyfit(times, depths, 1)
    if abs(v) > 6. or np.max(abs(depths - v*times - z)) > DEPTH_GATE:
        return None
    return float(z), int(lines.min()), int(sections[0])


def audit_leg(leg, elapsed, positions, frames):
    """Compare fixed 99-step chords to changes of IMU-to-plane distance."""
    lo, hi, _ = LEGS[leg]
    samples, excluded_frames, hist = _wall_samples(frames)
    track, breaks, normal = [], [], None
    if samples:
        normal = np.median([sample[3] for sample in samples], axis=0)
        normal /= np.linalg.norm(normal)
        for time, points, lines, n in samples:
            if normal @ n < np.cos(np.deg2rad(10.)):
                excluded_frames['normal_change'] += 1
                breaks.append('surface_switch')
                continue
            z = float(np.median(points @ normal))
            if track:
                dt = time - track[-1][0]
                if dt > .5:
                    breaks.append('track_gap')
                elif abs(z - track[-1][1]) > 6.*dt + DEPTH_GATE:
                    breaks.append('surface_switch')
            track.append((time, z, lines, len(breaks)))

    windows, pairs, used = 0, [], set()
    excluded = Counter()
    for i in np.flatnonzero((elapsed[:-99] >= lo) & (elapsed[99:] <= hi)):
        i, j = int(i), int(i)+99
        chord = float(np.linalg.norm(positions[j]-positions[i]))
        if chord < 5.:
            continue
        windows += 1
        a, b = (_depth_at(elapsed[k], track) for k in (i, j))
        if a is None or b is None:
            excluded['coverage'] += 1
        elif a[2] != b[2]:
            excluded[breaks[a[2]]] += 1
        elif i in used or j in used:
            excluded['repeated_endpoint'] += 1
        else:
            used.update((i, j))
            change = abs(b[0]-a[0])
            pairs.append(dict(i=i, j=j, min_rings=min(a[1], b[1]), chord_m=chord,
                              wall_change_m=change, difference_m=chord-change))
    available = len(pairs) >= MIN_PAIRS
    diff = None
    if pairs:
        q = np.percentile([p['difference_m'] for p in pairs], [10, 50, 90])
        diff = dict(zip(('p10', 'median', 'p90'), q.tolist()))
    return dict(windows=windows, valid_pairs=len(pairs), available=available,
                conflict=diff['median'] < -2.*DEPTH_GATE if available else None,
                difference_m=diff, pairs=pairs, excluded_pairs=excluded,
                excluded_frames=excluded_frames, frames_by_ring_count=hist,
                fitted_frames=len(track), normal=normal.tolist() if normal is not None else None)


def wall_returns(start, cloud):
    held = cloud[2::3]
    x, y, _ = held['f0'].T
    use = (abs(x) > 10.) & (abs(y) < .22*abs(x))
    return np.column_stack((start + held['f3'][use].astype(float), held['f0'][use], held['f2'][use]))


def wall_frames(leg, points, calibration, orientation):
    lo, hi, direction = LEGS[leg]
    selected = ((points[:, 0] >= lo-.4) & (points[:, 0] <= hi+.4)
                & (points[:, 1]*direction > 0))
    p = points[selected]
    if not len(p):
        return
    p = p[np.argsort(p[:, 0], kind='stable')]
    bins = np.floor(p[:, 0]*10. + .5)
    for frame in np.split(p, np.flatnonzero(np.diff(bins))+1):
        ranges = np.linalg.norm(frame[:, 1:4], axis=1)
        patch = frame[ranges >= ranges.max() - .65]
        body = patch[:, 1:4] @ np.asarray(calibration['rotation_IL']).T + calibration['lever_arm_m']
        rotated = orientation(patch[:, 0]).apply(body)
        yield float(np.median(patch[:, 0])), rotated, patch[:, 4]


def _gyro(imu, epoch_ns):
    # No trajectory is used. The quiet interval is inherited from the
    # earlier RC2 wall study, with the frozen zero time offset.
    t = (np.array([row[0] for row in imu], np.int64) - epoch_ns)*1.e-9
    w = np.array([row[1:4] for row in imu])
    a = np.array([row[4:] for row in imu])
    quiet = (t >= 83.) & (t < 84.5)
    require(np.diff(t).min() > 0. and np.diff(t).max() < .02 and quiet.sum() > 200,
            'IMU clock coverage')
    bias = w[quiet].mean(0)
    gravity = float(np.median(np.linalg.norm(a[quiet], axis=1)))
    require(9. < gravity < 11. and np.linalg.norm(bias) < .05 and np.isfinite(a).all(),
            'IMU units or static interval')
    steps = Rotation.from_rotvec(((w[:-1]+w[1:])*.5 - bias)*np.diff(t)[:, None]).as_matrix()
    matrices = np.empty((len(t), 3, 3))
    matrices[0] = np.eye(3)
    for i, step in enumerate(steps):
        matrices[i+1] = matrices[i] @ step
    return Slerp(t, Rotation.from_matrix(matrices)), dict(
        gyro_bias_rad_s=bias.tolist(), gravity_m_s2=gravity, max_imu_gap_s=float(np.diff(t).max()))


def _scans(bag, rectify, imu, images):
    import cv2
    raw = rectify is not None
    if raw:
        # Match OpenCV 4.2's 5-bit subpixel interpolation explicitly since
        # newer remap(float) can skip quantization.
        maps = cv2.convertMaps(*rectification_map(rectify), cv2.CV_16SC2)
    lidar = '/velodyne_packets' if raw else '/velodyne_points'
    camera = '/camera_1/image_raw' if raw else '/camera_1/image_rect'
    slot = -1
    for topic, msg, record in bag.read_messages(topics=[lidar, camera, '/imu/data']):
        stamp = msg.header.stamp.to_nsec()
        require(raw or stamp == record.to_nsec(), 'mixed sensor and bag record clocks')
        if topic == lidar:
            yield stamp, msg
        elif topic == camera:
            # Match rectify_mei_bag.cpp's floating slot calculation only
            # for selection. Keep the exact nanosecond header for comparison.
            sec, nsec = divmod(stamp, 10**9)
            current = int((sec+nsec*1.e-9)*10. + 1.e-6)
            if raw and current == slot:
                continue
            require(current > slot and msg.encoding == 'bgr8' and msg.step == 1920
                    and (msg.width, msg.height) == (640, 480), 'image clock or layout')
            slot = current
            # Keep only per-frame digests while streaming the two recordings.
            data = np.frombuffer(msg.data, np.uint8).reshape(480, 640, 3)
            if raw:
                data = cv2.remap(data, *maps, cv2.INTER_LINEAR)
            images[stamp] = hashlib.sha256(data).digest()
        else:
            w, a = msg.angular_velocity, msg.linear_acceleration
            imu.append((stamp, w.x, w.y, w.z, a.x, a.y, a.z))


def _verify_images(images, corrected):
    require(images.keys() == corrected.keys(), 'rectified image clock')
    for stamp, digest in images.items():
        require(digest == corrected[stamp], f'rectified pixel mismatch at {stamp}')


def read_bags(raw_path, bag_path, rect, epoch_ns):
    import rosbag
    scans, selected = {}, []
    imu, normalized, images, corrected = [], [], {}, {}
    fields = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7),
              ('ring', 16, 4), ('time', 18, 7)]
    error, inversions, wraps, previous = 0., 0, 0, 0
    with rosbag.Bag(str(raw_path)) as raw, rosbag.Bag(str(bag_path)) as bag:
        originals = _scans(raw, rect, imu, images)
        decoded = _scans(bag, None, normalized, corrected)
        for a, b in zip_longest(originals, decoded):
            require(a and b and a[0] == b[0] and a[0] > previous, 'raw and decoded scan clock')
            stamp, scan = a
            previous, cloud = b
            require(cloud.point_step == 22 and cloud.height == 1 and not cloud.is_bigendian
                    and cloud.row_step == 22*cloud.width == len(cloud.data)
                    and [(f.name, f.offset, f.datatype) for f in cloud.fields] == fields,
                    'unexpected VLP-16 layout')
            points = np.frombuffer(cloud.data, dtype='3f4,f4,u2,f4')
            packet_ns = np.array([p.stamp.to_nsec() - stamp for p in scan.packets])
            require(packet_ns[0] == 0 and np.diff(packet_ns).min() > 0, 'raw packet clock')
            packet = np.frombuffer(b''.join(bytes(p.data) for p in scan.packets), np.uint8).reshape(-1, 1206)
            require(np.all(packet[:, -1] == 0x22), 'unexpected LiDAR model')
            device_ns = packet[:, 1200:1204].copy().view('<u4').ravel().astype(np.int64)*1000
            require(abs((packet_ns + stamp)%3600000000000 - device_ns).max() < 1000,
                    'device and packet clock mismatch')
            blocks = packet[:, :1200].reshape(-1, 12, 100)
            ranges = np.linalg.norm(points['f0'], axis=1)
            error = max(error, check_firings(blocks, packet_ns, points['f3'], points['f2'], ranges))
            inversions += int(np.count_nonzero(np.diff(points['f3']) < 0.))
            wraps += int(np.count_nonzero(blocks[:, 0, 3] > blocks[:, 1, 3]))
            scans[stamp] = cloud.width
            t = (stamp-epoch_ns)*1.e-9
            if 94. <= t <= 186.:
                selected.append(wall_returns(t, points))
    require(len(scans) == 2777 and len(imu) == 55957 and imu == normalized, 'scan or IMU identity')
    require(len(images) == 2800, 'image coverage')
    _verify_images(images, corrected)
    orientation, summary = _gyro(imu, epoch_ns)
    summary.update(max_firing_error_ns=error, overlapping_point_times=inversions,
                   skipped_wrap_blocks=wraps, scans=len(scans), points=sum(scans.values()),
                   imu_samples=len(imu), images=len(images), pixel_identical_images=len(corrected))
    return scans, np.concatenate(selected), orientation, summary


def audit(freeze, runs=None):
    import cv2
    cv2.setNumThreads(1)
    manifest = freeze / 'manifest.json'
    require(sha(manifest) == (freeze/'manifest.sha256').read_text().strip(), 'modified freeze manifest')
    info = json.loads(manifest.read_text())
    paths = {k: Path(info['paths'][k]) for k in ('bag', 'raw', 'config', 'mask')}
    digests = {k: sha(path) for k, path in paths.items()}
    for key in paths:
        require(info['inputs'][key] == digests[key], f'changed frozen {key}')
    require(sha(REFERENCE) == REFERENCE_SHA, 'different RC2 reference')
    stamps, positions, _ = load(REFERENCE, reference=True)
    rect = yaml.safe_load(RECTIFY.read_text())
    config = yaml.safe_load(paths['config'].read_text())
    calibration = check_calibration(config, rect, cv2.imread(str(paths['mask']), cv2.IMREAD_GRAYSCALE))
    scans, points, orientation, sensor = read_bags(paths['raw'], paths['bag'], rect, int(stamps[0]))
    sources = audit_sources(scans, runs, digests, config) if runs is not None else None
    elapsed = (stamps-stamps[0])*1.e-9
    legs = {leg: audit_leg(leg, elapsed, positions, wall_frames(leg, points, calibration, orientation))
            for leg in LEGS}
    return dict(inputs=dict(digests, reference=REFERENCE_SHA, rectification=sha(RECTIFY)),
                calibration=calibration, sensor=sensor, phase='PointCloud2[2::3]',
                held_out_points=sum(n//3 for n in scans.values()), sources=sources,
                legs=legs, diagnostic_available=sources is not None and all(x['available'] for x in legs.values()),
                minimum_pairs=MIN_PAIRS, conflict_threshold_m=-2.*DEPTH_GATE)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--freeze', type=Path, default=ROOT/'outputs/corridor_recovery/B0')
    parser.add_argument('--runs', type=Path, help='Root of the 14 sealed runs, omit for preflight')
    parser.add_argument('--output', type=Path, required=True, help='New report file')
    args = parser.parse_args()
    require(not args.output.exists(), 'refusing to overwrite a previous audit')
    report = audit(args.freeze, args.runs)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    dump(args.output, report)
    print(json.dumps({leg: row['valid_pairs'] for leg, row in report['legs'].items()}),
          'diagnostic_available=', report['diagnostic_available'])


if __name__ == '__main__':
    main()
