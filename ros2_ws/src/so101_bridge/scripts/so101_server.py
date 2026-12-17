#!/usr/bin/env python3
"""Launcher: runs the hardware server from the source tree or the install tree.

Run it with the LeRobot python (conda env), NOT with ROS' python:
    <conda-env>/bin/python -I src/so101_bridge/scripts/so101_server.py [--simulate]
"""
import os
import sys

here = os.path.dirname(os.path.realpath(__file__))
for cand in (os.path.join(here, "..", "server"), os.path.join(here, "so101_server_pkg")):
    if os.path.isdir(os.path.join(cand, "so101_server")):
        sys.path.insert(0, os.path.abspath(cand))
        break

from so101_server.__main__ import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
