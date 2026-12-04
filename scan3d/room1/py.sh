#!/bin/bash
# usage: py.sh script.py [args]  -> gsmap_env python, nice 10, cwd = room1
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/room1
exec nice -n 10 /home/system/scanner/gsmap_env/venv/bin/python "$@"
