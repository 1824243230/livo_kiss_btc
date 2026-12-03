import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tempfile
import unittest

import run_ros_test


class ProcessCleanup(unittest.TestCase):
    def test_outer_stop_cleans_mapper_child(self):
        scripts=Path(__file__).resolve().parents[3]/'scripts'
        with tempfile.TemporaryDirectory() as temporary:
            pidfile=Path(temporary)/'pid'
            child_code="import os,time; from pathlib import Path; Path(%r).write_text(str(os.getpid())); time.sleep(60)" % str(pidfile)
            code="import sys; sys.path.insert(0,sys.argv[1]); import validation_replay_worker as w; w.process([sys.executable,'-c',sys.argv[3]],sys.argv[2],60)"
            leader=subprocess.Popen([sys.executable,'-c',code,str(scripts),str(Path(temporary)/'log'),child_code],start_new_session=True)
            try:
                deadline=time.monotonic()+3
                while not pidfile.exists() and time.monotonic()<deadline:time.sleep(.01)
                self.assertTrue(pidfile.exists());child_pid=int(pidfile.read_text())
                run_ros_test.stop(leader)
                def alive():
                    try:return Path('/proc/%d/stat'%child_pid).read_text().split()[2] not in ('Z','X','x')
                    except (FileNotFoundError,ProcessLookupError):return False
                deadline=time.monotonic()+1
                while alive() and time.monotonic()<deadline:time.sleep(.01)
                self.assertFalse(alive())
            finally:
                try:os.killpg(leader.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                leader.wait()

    def test_exited_leader_does_not_leave_children(self):
        child = "import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); time.sleep(60)"
        leader = subprocess.Popen(
            [sys.executable, "-c", "import subprocess,sys; p=subprocess.Popen([sys.executable,'-c',sys.argv[1]],stdout=subprocess.DEVNULL); print(p.pid)", child],
            stdout=subprocess.PIPE, text=True, start_new_session=True)
        try:
            child_pid = int(leader.stdout.readline())
            leader.wait(timeout=3)
            run_ros_test.stop(leader)
            def alive():
                path = Path('/proc/%d/stat' % child_pid)
                # A reaped zombie can briefly appear as dead (X) before /proc disappears.
                try:return path.read_text().split()[2] not in ('Z','X','x')
                except (FileNotFoundError,ProcessLookupError):return False
            deadline = time.monotonic() + 1
            while alive() and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertFalse(alive())
        finally:
            try:
                os.killpg(leader.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            leader.stdout.close()
            leader.wait()


if __name__ == '__main__':
    unittest.main()
