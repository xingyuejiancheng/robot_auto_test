"""Jazzy starts xacro and gz concurrently. Wait for the local SDF to be complete."""
import os
import sys
import time
import xml.etree.ElementTree as ET

if sys.argv[1:4] == ["sim", "-r", "-s"] and sys.argv[-1].endswith(".sdf"):
    for _ in range(300):
        try:
            ET.parse(sys.argv[-1])
            break
        except (FileNotFoundError, ET.ParseError):
            time.sleep(0.05)
    else:
        sys.exit("Gazebo world was not generated")
os.execv(os.environ["GZ_REAL"], ["gz", *sys.argv[1:]])
