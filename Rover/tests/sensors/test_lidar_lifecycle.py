"""Opt-in real Gazebo lifecycle checks; run serially in the devcontainer.

ROVER_LIDAR_RUNTIME_TESTS=1 python3 -m pytest \
    Rover/tests/sensors/test_lidar_lifecycle.py -v

Requires the display setup and built rover_control package. Tests start their own
Gazebo partitions and ROS domains. Logs are retained in pytest's temporary path.
"""
import os
import fcntl
from pathlib import Path
import pty
import re
import signal
import subprocess
import time
import termios
import uuid

import pytest

ROVER = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.skipif(
    os.environ.get("ROVER_LIDAR_RUNTIME_TESTS") != "1",
    reason="opt-in Gazebo runtime test",
)
STARTED = re.compile(r"\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]")
FINISHED = re.compile(r"\[INFO\] \[([^\]]+)\]: process has finished cleanly")
CASES = [
    "view-1", "view-2", "view-3", "view-steady", "cnc", "bridge-exit", "disabled",
    "early-disabled", "early-enabled", "early-cnc", "early-terminal",
]


@pytest.mark.parametrize("scenario", CASES)
def test_launch_lifecycle(tmp_path, scenario):
    """Require child exit evidence: launch itself can return zero after a crash."""
    env = os.environ.copy()
    # Distinct domains prevent stale DDS service discovery between rapid runs.
    env.update(ROS_DOMAIN_ID=str(180 + CASES.index(scenario)), GZ_PARTITION=f"lidar-lifecycle-{uuid.uuid4().hex}",
               ROS_LOG_DIR=str(tmp_path / "ros-logs"), TMPDIR=str(tmp_path))
    cnc = scenario in ("cnc", "early-cnc")
    disabled = scenario in ("disabled", "early-disabled")
    early = scenario.startswith("early-")
    launch = ROVER / ("launch/cnc_sim_launch.py" if cnc else "launch/simulation/view_rover_launch.py")
    command = ["ros2", "launch", str(launch)]
    if not disabled:
        command.append("lidar_enabled:=true")
    if cnc:
        command.append("input_mode:=scripted")
    log_path = tmp_path / "launch.log"
    worlds = []
    terminal = scenario == "early-terminal"
    master, slave = pty.openpty() if terminal else (None, None)

    def attach_terminal():
        os.setsid()
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)

    with log_path.open("w") as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   stdin=slave if terminal else subprocess.DEVNULL,
                                   preexec_fn=attach_terminal if terminal else None,
                                   start_new_session=not terminal)
        try:
            deadline = time.monotonic() + 75
            while True:
                output = log_path.read_text()
                ready = ("Starting Controller Manager services" in output if scenario == "disabled"
                         else "LiDAR ready: /lidar/points" in output)
                if early:
                    ready = "Rover spawned." in output
                if ready and (early or not cnc or "Active source: scripted" in output):
                    break
                assert process.poll() is None, f"Launch exited before readiness; see {log_path}"
                assert time.monotonic() < deadline, f"Startup timed out; see {log_path}"
                time.sleep(.1)
            if scenario == "view-steady":
                # Exercise teardown after sustained acquisition, beyond startup.
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    assert process.poll() is None, f"Launch exited during acquisition; see {log_path}"
                    time.sleep(.1)
            # Each launch owns a private temporary root, so this also checks
            # cleanup without depending on Gazebo's rewritten process title.
            worlds = list(tmp_path.glob("rover-sensors-*/rover_flat.sdf"))
            if not disabled:
                assert worlds, "Enabled Gazebo must use a temporary sensor world"
            if scenario == "bridge-exit":
                # LiDAR bridge is distinct from the clock bridge. Resolve its PID
                # using the logged executable command line in /proc, not order.
                bridge_pids = []
                for _, pid in STARTED.findall(output):
                    cmdline = Path(f"/proc/{pid}/cmdline")
                    if cmdline.exists() and b"__node:=rover_lidar_bridge" in cmdline.read_bytes():
                        bridge_pids.append(int(pid))
                assert len(bridge_pids) == 1
                os.kill(bridge_pids[0], signal.SIGTERM)
            elif terminal:
                # Kernel terminal delivery exercises interactive launch behavior.
                os.write(master, b"\x03")
            else:
                # Signal launch once. It forwards shutdown to its children.
                process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
        finally:
            if terminal:
                os.close(slave)
                os.close(master)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
    output = log_path.read_text()
    assert process.returncode == 0, output[-5000:]
    assert "process has died" not in output, output[-5000:]
    assert "escalating" not in output.lower(), output[-5000:]
    started = STARTED.findall(output)
    assert started
    assert {name for name, _ in started} == set(FINISHED.findall(output)), output[-5000:]
    for _, pid in started:
        assert not Path(f"/proc/{pid}").exists(), f"Child {pid} survived; see {log_path}"
    if disabled:
        assert "rover_lidar_bridge" not in output
        assert "LiDAR ready" not in output
    for world in worlds:
        assert not world.parent.exists(), f"Temporary world directory survived: {world.parent}"
