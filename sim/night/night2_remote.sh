#!/bin/bash
# Runs ON the VM. Second attempt: install the NVIDIA graphics (Vulkan) libraries that match the compute-only driver, regenerate the patched robot USD, render probe, then 12 underbody images.
set -u; mkdir -p ~/night2/out; exec > ~/night2/night.log 2>&1; rm -f ~/night2/DONE
step() { echo "=== $(date +%T) $*"; }
step "1. graphics libraries"; sudo apt-get install -y libnvidia-gl-580-server 2>&1 | tail -3
ls /usr/share/vulkan/icd.d/ /etc/vulkan/icd.d/ 2>&1; cat /usr/share/vulkan/icd.d/nvidia_icd.json 2>/dev/null | head -8
cd ~/robot; export OUT_HOST=$HOME/night2/out; mkdir -p $OUT_HOST; chmod 777 $OUT_HOST; D=sim/container/dev_container.sh
step "2. container"; $D start
step "3. robot USD with the mass fix"; $D run sim/scene/robot_to_usd.py > $OUT_HOST/robot_to_usd.log 2>&1; grep -E "patched|usd:|rigid bodies" $OUT_HOST/robot_to_usd.log
step "4. render probe (first render compiles shaders, can take 10-20 min)"; $D run sim/scene/render_probe.py > $OUT_HOST/render_probe.log 2>&1; grep -E "probe|vkCreate|INCOMPATIBLE|Traceback" $OUT_HOST/render_probe.log | head -12
ls $OUT_HOST/scene 2>/dev/null
step "5. underbody scene, 12 images"; sim/dataset/run_batches.sh smoke 1 12 2 1 2>&1 | tail -3; ls $OUT_HOST/smoke_b1/images 2>/dev/null | head -3
step "6. package"; cd ~/night2 && tar czf results.tgz out --exclude='*.usd' 2>/dev/null; du -sh out results.tgz
touch ~/night2/DONE; step finished
