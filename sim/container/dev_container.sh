#!/bin/bash
# Long-lived Isaac container so RTX shader compile is paid once, not per script.
# sim/container/dev_container.sh start | run <script> [env VAR=..] | stop
set -euo pipefail
OUT_HOST="${OUT_HOST:-$HOME/under_chassis_inspection_robot/isaac_out}"   # renders, USD and logs land here (outside git; gitignored if copied in)
NAME=crawler-dev; ROBOT="$(cd "$(dirname "$0")/../.." && pwd)"
case "${1:?start|run|stop}" in
 start) mkdir -p "$OUT_HOST"; chmod 777 "$OUT_HOST"; docker rm -f $NAME >/dev/null 2>&1 || true
  docker run -d --name $NAME ${GPU_ARGS:---gpus all} --network=host --entrypoint sleep -w /tmp -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y \
   -v "$ROBOT":/robot:ro -v "$HOME/project":/project:ro -v "$OUT_HOST":/output:rw -v "$HOME/pylibs":/pylibs:ro -v "$HOME/pylibs_plot":/pylibs_plot:ro \
   -v "$HOME/IsaacLab":/isaaclab:ro -v "$HOME/pylibs_lab_deps":/pylibs_lab_deps:rw -v "$HOME/docker/isaac-sim/cache/main":/isaac-sim/.cache:rw \
   -v "$HOME/docker/isaac-sim/data":/isaac-sim/.local/share/ov/data:rw -v "$HOME/.cache/ov/hub":/var/cache/hub:rw nvcr.io/nvidia/isaac-sim:6.0.0 infinity;;
 run) shift; S="$1"; shift; docker exec -e PYTHONPATH=/project "$@" $NAME /isaac-sim/python.sh "/robot/$S";;
 stop) docker rm -f $NAME;;
esac
