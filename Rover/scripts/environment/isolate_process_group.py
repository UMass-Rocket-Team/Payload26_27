#!/usr/bin/env python3
"""Exec a launch child outside the terminal's Ctrl+C group, preserving its PID.

ROS launch sends signals to this PID when the child's shutdown dependency ends.
There is no extra supervisor process and no change to the ROS executable.
"""
import os
import sys


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("Expected an executable and its arguments")
    if os.getpgrp() != os.getpid():
        os.setpgrp()
    os.execvp(sys.argv[1], sys.argv[1:])
