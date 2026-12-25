"""Restrict ROS estimator file reads to software and this trial (Linux Landlock)."""
import ctypes as c
import os
from pathlib import Path
import sys


def restrict(out, mask):
    root = Path(__file__).resolve().parents[1]
    # Only file contents are restricted. ROS package discovery needs directory listings.
    read = 1 << 2
    libc = c.CDLL(None, use_errno=True)

    def checked(code):
        if code < 0:
            raise OSError(c.get_errno(), os.strerror(c.get_errno()))
        return code

    policy = c.c_uint64(read)
    ruleset = checked(libc.syscall(444, c.byref(policy), 8, 0))

    class Rule(c.Structure):
        _pack_ = 1
        _fields_ = [('allowed', c.c_uint64), ('fd', c.c_int32)]

    paths = ['/usr', '/lib', '/lib64', '/bin', '/opt/ros', '/proc', '/dev', '/sys', '/etc',
             '/run', root/'src', root/'devel', root/'.deps', root/'build', Path(os.environ['ROS_HOME']),
             out, mask]
    for path in paths:
        if not Path(path).exists():
            continue
        fd = os.open(path, os.O_PATH | os.O_CLOEXEC)
        try:
            checked(libc.syscall(445, ruleset, 1, c.byref(Rule(read,fd)), 0))
        finally:
            os.close(fd)
    checked(libc.prctl(38,1,0,0,0))
    checked(libc.syscall(446, ruleset, 0))
    os.close(ruleset)
    for blocked in (root/'data/Long_Corridor_Rosbag/ground_truth_path.csv', root/'scripts/evaluate_hawkins.py'):
        try:
            Path(blocked).open('rb').close()
        except PermissionError:
            continue
        raise RuntimeError('unrestricted estimator read')
    print('Landlock enforced on estimator. Reference and scoring code inaccessible.',flush=True)


if __name__ == '__main__':
    restrict(Path(sys.argv[1]),Path(sys.argv[2]))
    os.environ['PYTHONNOUSERSITE'] = '1'
    os.execvp(sys.argv[3],sys.argv[3:])
