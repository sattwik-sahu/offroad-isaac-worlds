#!/usr/bin/env python3
"""Supervise an Isaac Sim process for ros2 launch.

    run_isaac.py <isaac_root>/python.sh script.py [args ...]

Isaac Sim's python.sh does not forward signals to the Kit process it starts, and a launch started from a
non-interactive shell may inherit SIGINT as *ignored*; `ros2 launch` itself may die on SIGTERM without stopping its
children. This supervisor starts the command in its own process group, re-arms SIGINT / SIGTERM / SIGHUP, and on any
of them -- or when its parent (the launch) dies -- sends SIGTERM to the whole group (spawn_sim.py exits cleanly on
SIGTERM), then SIGKILL after a grace period. Its exit code is the child's.
"""
import ctypes
import os
import signal
import subprocess
import sys
import time

GRACE_S = 20.0

if len(sys.argv) < 2:
    sys.exit(__doc__)
parent = os.getppid()
try:                                    # Linux: get SIGTERM when the parent dies, whatever the way it died
    ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)   # PR_SET_PDEATHSIG
except OSError:
    pass
child = subprocess.Popen(sys.argv[1:], start_new_session=True)


def stop(signum, _frame):
    try:
        os.killpg(child.pid, signal.SIGTERM)
    except ProcessLookupError:
        sys.exit(0)
    t0 = time.time()
    while time.time() - t0 < GRACE_S:
        if child.poll() is not None:
            break
        time.sleep(0.2)
    try:
        os.killpg(child.pid, signal.SIGKILL)       # anything left in the group (Kit helpers, a hung Kit)
    except ProcessLookupError:
        pass
    sys.exit(128 + signum)


for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, stop)
while True:
    try:
        sys.exit(child.wait(timeout=1.0))
    except subprocess.TimeoutExpired:
        if os.getppid() != parent:      # fallback for systems without PR_SET_PDEATHSIG
            stop(signal.SIGTERM, None)
