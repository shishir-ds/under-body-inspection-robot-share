#!/bin/bash
# Stops this VM once nothing has been running for IDLE_MIN minutes (default 10), or after MAX_MIN minutes in any case (default 600).
# "Running" = training / eval / conversion / docker / Isaac / copy jobs. Run: nohup ./autoshutdown.sh [IDLE_MIN] [MAX_MIN] &
IDLE_MIN=${1:-10}; MAX_MIN=${2:-600}; idle=0; up=0
while true; do
  if pgrep -f "[t]rain_lora.py|[e]val_hf.py|[c]onvert_hf_to_gguf|[l]lama-|[d]ocker (pull|run|exec)|[p]ython.sh|[r]sync|night_remote|[r]un_v[0-9]_remote" >/dev/null; then idle=0; else idle=$((idle+1)); fi
  up=$((up+1))
  if [ "$idle" -ge "$IDLE_MIN" ] || [ "$up" -ge "$MAX_MIN" ]; then echo "$(date) idle=$idle up=$up, shutting down" >> ~/autoshutdown.log; sudo shutdown -h now; exit; fi
  sleep 60
done
