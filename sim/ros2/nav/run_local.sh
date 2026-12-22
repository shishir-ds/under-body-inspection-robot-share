#!/bin/bash
# Local Nav2 test on a Mac: Nav2 + fake kinematic robot + the sweep, in the nav2-local image (build: docker build -f Dockerfile.local -t nav2-local .). Result in $OUT (default /tmp/nav_out).
HERE="$(cd "$(dirname "$0")" && pwd)"; OUT="${OUT:-/tmp/nav_out}"; mkdir -p "$OUT"
docker run --rm -v "$HERE":/nav -v "$OUT":/out nav2-local bash -c '
source /opt/ros/jazzy/setup.bash
python3 /nav/fake_robot.py > /tmp/fake.log 2>&1 &
/nav/nav_stack.sh > /tmp/stack.log 2>&1 &
sleep 25
python3 /nav/sweep.py /out /nav/map.pgm --ros-args -p use_sim_time:=true
for f in /tmp/nav_*.log; do echo "=== $f"; tail -25 $f; done > /out/nav_logs_tail.txt'
