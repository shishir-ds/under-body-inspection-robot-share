#!/bin/bash
# Run a script from this repo inside the Isaac Sim container (Isaac Lab mounted). Usage: sim/container/run_in_container.sh sim/<script>.py
set -euo pipefail
OUT_HOST="${OUT_HOST:-$HOME/under_chassis_inspection_robot/isaac_out}"   # renders, USD and logs land here (outside git; gitignored if copied in)
SCRIPT="${1:?script}"; shift || true
ROBOT="$(cd "$(dirname "$0")/../.." && pwd)"; NAME="${NAME:-crawler-sim}"
mkdir -p "$OUT_HOST"; chmod 777 "$OUT_HOST"
docker rm -f "$NAME" >/dev/null 2>&1 || true
docker run --name "$NAME" ${GPU_ARGS:---gpus all} --network=host --entrypoint /isaac-sim/python.sh -w /tmp \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e PYTHONPATH=/project -e URDF="${URDF:-/robot/crawler_v4/model/crawler_v4.urdf}" -e USD_DIR="${USD_DIR:-/output/crawler_v4_usd}" \
  -v "$ROBOT":/robot:ro -v "$HOME/project":/project:ro -v "$OUT_HOST":/output:rw \
  -v "$HOME/pylibs":/pylibs:ro -v "$HOME/pylibs_plot":/pylibs_plot:ro -v "$HOME/IsaacLab":/isaaclab:ro -v "$HOME/pylibs_lab_deps":/pylibs_lab_deps:rw \
  -v "$HOME/docker/isaac-sim/cache/main":/isaac-sim/.cache:rw -v "$HOME/docker/isaac-sim/data":/isaac-sim/.local/share/ov/data:rw -v "$HOME/.cache/ov/hub":/var/cache/hub:rw \
  nvcr.io/nvidia/isaac-sim:6.0.0 "/robot/$SCRIPT" "$@"
