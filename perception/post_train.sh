#!/bin/bash
# Waits for train.py to finish, then scores the best checkpoint three ways. Results go into the work dir from config.yaml.
# usage: perception/post_train.sh <work_dir>      (run from anywhere; start it in the background right after train.py)
set -u
W=${1:?work dir}; cd "$(dirname "$0")"; PY=../../perception_env/bin/python
until grep -q "^best val mAP" "$W/train.log" || ! ps -eo args | grep -q "[t]rain.py"; do sleep 10; done
$PY evaluate.py test > "$W/eval_test.log" 2>&1
$PY eval_real.py > "$W/eval_real.log" 2>&1
$PY eval_folders.py > "$W/eval_folders.log" 2>&1
echo done > "$W/post_train_done.txt"
