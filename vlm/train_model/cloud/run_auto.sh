#!/bin/bash
# Local driver: start the L4 VM (retries on stockout), upload bundle + code, run run_remote.sh detached, wait, copy results back.
# Usage: cloud/run_auto.sh <run name> [--vision]      needs work/bundle_joint.tar.gz, work/evalbundle*.tar.gz and .env (HF_TOKEN, WANDB_API_KEY)
cd "$(dirname "$0")/.."; set -a; . ./.env; set +a; Z=asia-southeast1-a; L=../local_models; RUN=${1:?run name}; shift; EXTRA="$*"
until gcloud compute instances start l4-train --zone $Z >/dev/null 2>&1; do echo "$(date) stockout, retry in 5 min"; sleep 300; done
until gcloud compute ssh l4-train --zone $Z --command "echo up" 2>/dev/null | grep -q up; do sleep 10; done
gcloud compute scp work/bundle_joint.tar.gz work/evalbundle.tar.gz work/evalbundle2.tar.gz eval_hf.py train_lora.py cloud/run_remote.sh cloud/autoshutdown.sh l4-train:~/vlm/train_model/ --zone $Z
gcloud compute scp ../prompts.py l4-train:~/vlm/ --zone $Z
gcloud compute ssh l4-train --zone $Z --command "cd ~/vlm/train_model && rm -rf bundle && tar xzf bundle_joint.tar.gz && for b in evalbundle evalbundle2; do [ -d \$b ] || tar xzf \$b.tar.gz; done && chmod +x run_remote.sh autoshutdown.sh && (nohup ./autoshutdown.sh 30 720 >/dev/null 2>&1 &) && (nohup ./run_remote.sh $HF_TOKEN $WANDB_API_KEY $RUN $EXTRA > remote.log 2>&1 &); echo launched"
for i in $(seq 1 500); do
  sleep 60; S=$(gcloud compute ssh l4-train --zone $Z --command "cd ~/vlm/train_model; ls | grep -E '^(DONE|FAILED)\$'; cat FAILED 2>/dev/null" 2>/dev/null)
  echo "$S" | grep -q '^FAILED' && { echo "$S"; exit 1; }; echo "$S" | grep -q '^DONE' && break
done
for d in results/hf_$RUN results/hf_${RUN}_boxes; do gcloud compute scp --recurse l4-train:~/vlm/train_model/$d $L/results/ --zone $Z; done
gcloud compute scp --recurse l4-train:~/vlm/train_model/results_bench2/hf_$RUN $L/results_bench2/ --zone $Z
gcloud compute scp l4-train:~/vlm/train_model/runs/$RUN/log.txt $L/results/${RUN}_train_log.txt --zone $Z
echo "ALL_DONE (model is on the VM at runs/$RUN/merged; back it up before deleting the VM)"
