#!/bin/bash
# Runs ON the VM. Isaac render check + underbody scene with the working GPU settings. Results in ~/night3/out, DONE marker when finished.
set -u; mkdir -p ~/night3/out; exec > ~/night3/night.log 2>&1; rm -f ~/night3/DONE
step() { echo "=== $(date +%T) $*"; }
sudo ldconfig; cd ~/robot; export OUT_HOST=$HOME/night3/out; mkdir -p $OUT_HOST; chmod 777 $OUT_HOST
export GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'; D=sim/container/dev_container.sh; chmod +x $D sim/dataset/run_batches.sh
step "1. container"; $D start >/dev/null; docker exec crawler-dev bash -c 'echo graphics libs in container: $(ls /usr/lib/x86_64-linux-gnu | grep -ciE "GLX_nvidia|glcore|rtcore")'
step "2. robot USD (mass fix)"; $D run sim/scene/robot_to_usd.py > $OUT_HOST/robot_to_usd.log 2>&1; grep -E "patched|rigid bodies" $OUT_HOST/robot_to_usd.log
step "3. render probe (first render compiles shaders)"; $D run sim/scene/render_probe.py > $OUT_HOST/render_probe.log 2>&1; grep -E "\[probe\]|vkCreate|INCOMPATIBLE|Traceback" $OUT_HOST/render_probe.log | head -10 | cut -c1-200; ls $OUT_HOST/scene
step "4. underbody scene, 12 images"; sim/dataset/run_batches.sh smoke 1 12 2 1 2>&1 | tail -3; ls $OUT_HOST/smoke_b1/images 2>/dev/null | head -3
step "5. package"; cd ~/night3 && tar czf results.tgz out --exclude='*.usd' 2>/dev/null; du -sh out results.tgz
touch ~/night3/DONE; step finished
