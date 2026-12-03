#!/usr/bin/env python3
"""Run a test against its own ROS master; only stop processes started here."""
import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client


def stop(process):
    if process is None:
        return
    # The group can outlive its leader. Both groups are created by this wrapper.
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = .5
        return connection


def run(command, timeout):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    with tempfile.TemporaryDirectory(prefix="sa-livo-ros-test-") as temporary:
        env = os.environ.copy()
        env.update(ROS_MASTER_URI="http://127.0.0.1:%d" % port,
                   ROS_IP="127.0.0.1", ROS_HOME=temporary,
                   ROS_LOG_DIR=str(Path(temporary) / "log"))
        env.pop("ROS_HOSTNAME", None)
        env["PATH"] = "/opt/ros/noetic/bin:" + env.get("PATH", "")
        env["PYTHONPATH"] = "/opt/ros/noetic/lib/python3/dist-packages:" + env.get("PYTHONPATH", "")
        master = test = None
        try:
            with (Path(temporary) / "master.log").open("w+") as log:
                master = subprocess.Popen(["/opt/ros/noetic/bin/roscore", "-p", str(port)],
                                          env=env, stdout=log, stderr=log, start_new_session=True)
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if master.poll() is not None:
                        break
                    try:
                        with xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"], transport=TimeoutTransport()) as proxy:
                            if proxy.getPid("/validation")[0] == 1:
                                break
                    except (OSError, xmlrpc.client.Error):
                        time.sleep(.05)
                else:
                    raise RuntimeError("Isolated ROS master startup timed out")
                if master.poll() is not None:
                    log.seek(0)
                    raise RuntimeError("ROS master exited: " + log.read())
                test = subprocess.Popen(command, env=env, start_new_session=True)
                return test.wait(timeout=timeout)
        finally:
            stop(test)
            stop(master)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=180)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("a test command is required")
    try:
        raise SystemExit(run(command, args.timeout))
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        parser.exit(2, str(error) + "\n")
