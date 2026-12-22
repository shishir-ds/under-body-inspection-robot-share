#!/bin/bash
# Generate the dataset in short batches: one long Isaac process went bad after ~850 images (defects still drawn, but no longer labelled).
# Each batch is a fresh process and writes to its own folder <prefix>_b<K>; merge them afterwards with sim/dataset/merge_datasets.py.
# usage: sim/dataset/run_batches.sh <prefix> <batches> <images per batch> <min images per defect type per batch> <seed0> [more -e VAR=value ...]
set -u
PREFIX=${1:?prefix}; NB=${2:?batches}; B=${3:?images per batch}; MINP=${4:?min per type}; SEED0=${5:?seed}; shift 5
OUT="${OUT_HOST:-$HOME/under_chassis_inspection_robot/isaac_out}"; cd "$(dirname "$0")/../.."
for k in $(seq 1 "$NB"); do
  sim/container/dev_container.sh run sim/dataset/generate_dataset.py -e DATASET=1 -e LOOK2=1 -e N="$B" -e MIN_PER="$MINP" -e SEED=$((SEED0 + k)) -e DS_DIR="${PREFIX}_b$k" "$@" > "$OUT/${PREFIX}_b$k.log" 2>&1
  echo "[batches] batch $k exit $? ($(ls "$OUT/${PREFIX}_b$k/images" 2>/dev/null | wc -l) images)"
done
echo "[batches] all done"
