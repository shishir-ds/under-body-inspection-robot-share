#!/bin/bash
# Encode the frame folders written by `VIDEO=1 XRAY=1 sim/dataset/generate_dataset.py` into mp4 (ffmpeg is on the host, not in the Isaac image).
OUT_HOST="${OUT_HOST:-$HOME/under_chassis_inspection_robot/isaac_out}"
for d in "$OUT_HOST"/scene/video_frames/*/*/; do n=$(basename "$(dirname "$d")")_$(basename "$d")
  ffmpeg -y -loglevel error -framerate 30 -i "$d/%04d.png" -c:v libx264 -pix_fmt yuv420p "$OUT_HOST/scene/$n.mp4" && echo "$OUT_HOST/scene/$n.mp4"; done
