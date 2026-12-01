#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/melodic/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -u worker.py "_source_root:=$PWD" "_weights:=$PWD/ball.engine" "_evidence_dir:=$PWD/evidence" _color_topic:=/camera/color/image_throttled _depth_topic:=/camera/aligned_depth_to_color/image_raw _info_topic:=/camera/color/camera_info
