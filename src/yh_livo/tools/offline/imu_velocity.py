"""Offline IMU velocity refinement for a heading-corrected LIVO trajectory."""

import numpy as np
from scipy.linalg import solveh_banded
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation, Slerp


def _interpolate(times, stamps, samples):
    return np.column_stack([np.interp(times, stamps, x) for x in samples.T])


def _integrate(x, dt):
    steps = .5 * (x[:-1] + x[1:]) * dt[:, None]
    return np.vstack((np.zeros(3), np.cumsum(steps, axis=0)))


def _orientation(times, gyro, index, anchors):
    """Integrate body rates and distribute the orientation error between LIVO poses."""
    dt = np.diff(times)[:, None]
    angle = .5 * (gyro[:-1] + gyro[1:]) * dt
    angle += np.cross(gyro[:-1], gyro[1:]) * dt**2 / 12.  # coning correction
    increments = Rotation.from_rotvec(angle)
    # Ubuntu 20.04 ships SciPy 1.3, before the as_matrix/from_matrix rename.
    products = increments.as_matrix() if hasattr(increments, 'as_matrix') else increments.as_dcm()
    # Ordered prefix products of the incremental rotations.
    span = 1
    while span < len(products):
        products[span:] = products[:-span] @ products[span:]
        span *= 2
    matrices = np.vstack((np.eye(3)[None], products))
    integrated = (Rotation.from_matrix(matrices) if hasattr(Rotation, 'from_matrix')
                  else Rotation.from_dcm(matrices))
    correction = Slerp(times[index], anchors * integrated[index].inv())
    return correction(times) * integrated


def _position_offset(residual, duration, tau):
    """Penalize velocity changes from LIVO and acceleration changes from the IMU.

    Solve min sum dt |dv|² + tau² sum |D(dv - residual)|² / dt_mid,
    where D is a first difference. The three axes share a tridiagonal system.
    """
    weights = 2. * tau**2 / (duration[:-1] + duration[1:])
    lhs = np.zeros((2, len(duration)))
    lhs[0] = duration
    lhs[0, :-1] += weights
    lhs[0, 1:] += weights
    lhs[1, :-1] = -weights
    increments = weights[:, None] * np.diff(residual, axis=0)
    rhs = np.zeros_like(residual)
    rhs[:-1] -= increments
    rhs[1:] += increments
    dv = solveh_banded(lhs, rhs, lower=True)
    return np.vstack((np.zeros(3), np.cumsum(dv * duration[:, None], axis=0)))


def refine_velocity(raw, heading, imu, states, gravity_norm, initial_acc_norm):
    """Return corrected IMU positions (N,3) using the complete sensor history.

    raw and heading are N×8 TUM poses (seconds, xyz, xyzw) in the same clock
    as M×7 IMU samples (seconds, rad/s, m/s²). Each row of mat_out.txt
    corresponds to one raw pose. The log uses a separate time origin.
    The gravity and initial acceleration norms must match LIVO initialization.
    """
    raw, heading, imu, states = (np.asarray(x, dtype=float)
                                 for x in (raw, heading, imu, states))
    if (raw.ndim != 2 or raw.shape[1] != 8 or len(raw) < 3 or
            raw.shape != heading.shape or imu.ndim != 2 or imu.shape[1] != 7 or
            len(imu) < 2 or states.ndim != 2 or states.shape[1] < 16 or
            len(states) != len(raw)):
        raise ValueError("Inconsistent pose, IMU or state dimensions")
    if not all(np.isfinite(x).all() for x in (raw, heading, imu, states[:, 4:16])):
        raise ValueError("Non-finite trajectory, IMU or state data")
    if not all(np.isscalar(x) and np.isfinite(x) and x > 0
               for x in (gravity_norm, initial_acc_norm)):
        raise ValueError("Expected positive gravity and acceleration norms")
    t = raw[:, 0]
    duration = np.diff(t)
    stamps = imu[:, 0]
    if (not np.array_equal(t, heading[:, 0]) or np.any(duration <= 0) or
            np.any(np.diff(stamps) <= 0) or stamps[0] > t[0] or stamps[-1] < t[-1]):
        raise ValueError("Mismatched pose times, unordered samples or insufficient IMU coverage")
    # At 200 Hz four sample intervals span 20 ms. Only check gaps overlapping the poses.
    left = np.searchsorted(stamps, t[0], side='right') - 1
    right = np.searchsorted(stamps, t[-1])
    if np.max(np.diff(stamps[left:right+1])) > .020001:
        raise ValueError("IMU gap exceeds 20 ms within the trajectory")
    if not np.allclose(states[:, 4:7], raw[:, 1:4], atol=.001, rtol=0.):
        raise ValueError("mat_out.txt positions do not match the raw trajectory")
    if any(np.max(abs(np.linalg.norm(x[:, 4:], axis=1) - 1.)) > .01 for x in (raw, heading)):
        raise ValueError("Expected unit pose quaternions")

    # The union gives exact IMU integration boundaries at every trajectory stamp.
    times = np.union1d(t, stamps[left+1:right])
    idx = np.searchsorted(times, t)
    sensors = _interpolate(times, stamps, imu[:, 1:])
    biases = _interpolate(times, t, states[:, 10:16])
    gyro = sensors[:, :3] - biases[:, :3]
    force = sensors[:, 3:] * (gravity_norm / initial_acc_norm) - biases[:, 3:]
    anchors = Rotation.from_quat(raw[:, 4:])
    acceleration = _orientation(times, gyro, idx, anchors).apply(force)
    # Infer constant gravity from LIVO endpoint velocities. Both ends can be moving.
    dt = np.diff(times)
    gravity = (_integrate(acceleration, dt)[-1] - states[-1, 7:10] + states[0, 7:10])
    gravity /= t[-1] - t[0]
    correction = Rotation.from_quat(heading[:, 4:]) * anchors.inv()
    acceleration = Slerp(t, correction)(times).apply(acceleration - gravity)
    displacement = _integrate(_integrate(acceleration, dt), dt)[idx]

    base = heading[:, 1:4]
    residual = np.diff(displacement - base, axis=0) / duration[:, None]
    fast = _position_offset(residual, duration, 1.)
    slow = _position_offset(residual, duration, 4.)
    # Trust the longer integration only along a dominant local travel axis.
    # A low speed or an ambiguous principal direction attenuates its weight.
    velocity = np.gradient(base, t, axis=0)
    moment = np.einsum('ni,nj->nij', velocity, velocity)
    tensor = gaussian_filter1d(moment, 4. / np.median(duration), axis=0, mode='nearest')
    eig, vectors = np.linalg.eigh(tensor)
    axis = vectors[:, :, -1]
    gain = (eig[:, 2] - eig[:, 1]) / (eig[:, 2] + .5**2)
    component = np.sum((slow - fast) * axis, axis=1)
    result = base + fast + axis * (gain * component)[:, None]
    if not np.isfinite(result).all():
        raise ValueError("Non-finite velocity refinement result")
    return result
