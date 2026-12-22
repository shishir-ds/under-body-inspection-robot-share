#!/bin/bash
# Local autonomous test on a Mac: stand-in world + mapper + Nav2 (live map) + mission, all in the nav2-local image. Result in $OUT (default <local-path>).
HERE="$(cd "$(dirname "$0")/.." && pwd)"; OUT="${OUT:-<local-path>}"; mkdir -p "$OUT"; rm -f "$OUT"/*
docker run --rm -v "$HERE/../..":/repo -v "$OUT":/out -e OUT=/out -e SPEEDUP="${SPEEDUP:-3}" -e DRIFT="${DRIFT:-1}" -e DRIFT_SC="${DRIFT_SC:-1.01}" -e DRIFT_BIAS="${DRIFT_BIAS:-0.0004}" -e CORR="${CORR:-}" -e SAFETY="${SAFETY:-}" -e LIVE=1 -e MAP_X=0 -e MAP_Y=0 -e MAX_EXPLORE="${MAX_EXPLORE:-80}" -e REACH_M="${REACH_M:-0.45}" nav2-local bash -c '
source /opt/ros/jazzy/setup.bash; ln -sfn /repo/sim/ros2/nav /nav; cd /repo/sim/ros2/auto
python3 world_sim.py > /out/world.log 2>&1 &
python3 est_rebase.py > /out/rebase.log 2>&1 &
if [ -n "$SAFETY" ]; then python3 safety_node.py --ros-args -p use_sim_time:=true > /out/safety.log 2>&1 & fi
python3 mapper_node.py > /out/mapper.log 2>&1 &
sleep 3; /repo/sim/ros2/nav/nav_stack.sh > /out/stack.log 2>&1 &
sleep 30
python3 mission.py /out --ros-args -p use_sim_time:=true 2>&1 | tee /out/mission.log | grep -E "mission|result|Error|Trace" 
for f in /tmp/nav_*.log; do echo "=== $f"; tail -25 $f; done > /out/nav_logs_tail.txt
sleep 6; python3 eval_map.py /out/map_layers.npz /out/map_eval.json /out/map_eval.png > /dev/null; python3 eval_run.py /out'
