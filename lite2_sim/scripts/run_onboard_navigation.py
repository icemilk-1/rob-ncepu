#!/usr/bin/env python3
"""ROS launch shim for the ROS-independent Python 3 controller process."""
import os
from pathlib import Path
import sys

source_root = str(Path(__file__).resolve().parents[2])
environment = dict(os.environ)
environment["AIRACE_SOURCE_ROOT"] = source_root
environment["PYTHONPATH"] = source_root + (os.pathsep + environment["PYTHONPATH"]
                                           if environment.get("PYTHONPATH") else "")
os.execve("/usr/bin/python3", ["/usr/bin/python3", "-m",
                               "lite2_sim.onboard.runtime_node"] + sys.argv[1:], environment)
