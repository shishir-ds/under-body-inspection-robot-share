#!/bin/bash
# Start the WebRTC stream of the crawler. Usage: sim/demo/stream.sh [usd path inside the container]   (stop: docker rm -f crawler-stream)
# Auto-detects the VM public IP (it changes on every VM start) unless ISAACSIM_HOST is set. See docs/STREAMING.md.
set -euo pipefail
OUT_HOST="${OUT_HOST:-$HOME/under_chassis_inspection_robot/isaac_out}"   # renders, USD and logs land here (outside git; gitignored if copied in)
ROBOT="$(cd "$(dirname "$0")/../.." && pwd)"
export ISAACSIM_HOST="${ISAACSIM_HOST:-$(curl -s -m 3 -H 'Metadata-Flavor: Google' http://metadata.google.internal/computeMetadata/v1/instance/network-interfaces/0/access-configs/0/external-ip || true)}"
[ -n "$ISAACSIM_HOST" ] || { echo "cannot detect public IP; set ISAACSIM_HOST" >&2; exit 1; }
# newest converted USD unless one is given
USD="${1:-/output/crawler_v4_usd/$(ls -t "$OUT_HOST/crawler_v4_usd" | grep '^crawler_v4' | head -1)/crawler_v4.usda}"
mkdir -p ~/docker/isaac-sim/cache/main ~/docker/isaac-sim/data ~/.cache/ov/hub "$OUT_HOST"
docker rm -f crawler-stream >/dev/null 2>&1 || true
docker run -d --name crawler-stream --gpus all --network=host --entrypoint /isaac-sim/python.sh -w /tmp \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e ISAACSIM_HOST="$ISAACSIM_HOST" \
  -v "$ROBOT":/robot:ro -v "$OUT_HOST":/output:rw \
  -v "$HOME/docker/isaac-sim/cache/main":/isaac-sim/.cache:rw \
  -v "$HOME/docker/isaac-sim/data":/isaac-sim/.local/share/ov/data:rw -v "$HOME/.cache/ov/hub":/var/cache/hub:rw \
  nvcr.io/nvidia/isaac-sim:6.0.0 /robot/sim/demo/stream_robot.py "$USD"
echo "started; client server = $ISAACSIM_HOST, ports 49100 / 47998. First frames after a restart can take 5-10 min (shader compile)."
echo "watch: docker exec crawler-stream bash -c 'grep -E \"RtPso|1x1 layout\" \$(find /isaac-sim/kit/logs -name \"kit_*.log\"|head -1) | tail -1'"
