#!/bin/bash
# Runs ON the VM (started by run_auto.sh). Smoke test, then train the joint presence+box model, then score it on both benchmarks.
# Usage: ./run_remote.sh <HF_TOKEN> <WANDB_API_KEY> <run name> [--vision]     e.g. joint_frozen  /  joint_vision --vision
cd ~/vlm/train_model; export HF_TOKEN=$1 WANDB_API_KEY=$2; RUN=$3; shift 3; EXTRA="$*"; rm -f DONE FAILED
python3 train_lora.py --bundle bundle --base nvidia/Cosmos-Reason2-2B --out runs/smoke --multitask --no-wandb --smoke > smoke.log 2>&1 || { echo "smoke test failed" > FAILED; tail -20 smoke.log >> FAILED; exit 1; }
python3 train_lora.py --bundle bundle --base nvidia/Cosmos-Reason2-2B --out runs/$RUN --epochs 10 --lr 2e-4 --multitask $EXTRA > train_$RUN.log 2>&1
M=runs/$RUN/merged
python3 eval_hf.py --bundle evalbundle  --model $M --label hf_$RUN         --out results        2>&1 | grep -v Loading | tail -1
python3 eval_hf.py --bundle evalbundle2 --model $M --label hf_$RUN         --out results_bench2 2>&1 | grep -v Loading | tail -1
python3 eval_hf.py --bundle evalbundle  --model $M --label hf_${RUN}_boxes --out results --boxes 2>&1 | grep -v Loading | tail -1
touch DONE
