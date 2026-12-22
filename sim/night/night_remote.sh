#!/bin/bash
# Runs ON the VM (l4-train). Sets up the Isaac Sim environment from the old Isaac disk (mounted read-only at /mnt/old), then renders checks. Logs to ~/night/*.log, results in ~/night/out.
set -u; mkdir -p ~/night/out; cd ~; exec > ~/night/night.log 2>&1; rm -f ~/night/DONE ~/night/FAILED
step() { echo "=== $(date +%T) $*"; }
step "1. copy environment from the old disk"
O=<home>
for d in IsaacLab project pylibs pylibs_lab pylibs_lab_deps pylibs_plot docker; do rsync -a --info=stats0 $O/$d ~/ || echo "rsync $d failed"; done
mkdir -p ~/.cache/ov/hub ~/docker/isaac-sim/cache/main ~/docker/isaac-sim/data
step "2. repo code"
rm -rf ~/robot && mkdir ~/robot && tar xzf ~/repo_code.tgz -C ~/robot && cd ~/robot
export OUT_HOST=$HOME/night/out; mkdir -p $OUT_HOST; chmod 777 $OUT_HOST
D=sim/container/dev_container.sh; chmod +x $D sim/dataset/run_batches.sh
step "3. start Isaac container (first start compiles shaders, 10-20 min)"
$D start || { echo START_FAILED > ~/night/FAILED; exit 1; }
step "4. render probe"; $D run sim/scene/render_probe.py > $OUT_HOST/render_probe.log 2>&1; tail -3 $OUT_HOST/render_probe.log
step "5. robot import: crawler_v4"; $D run sim/demo/load_urdf_check.py > $OUT_HOST/urdf_v4.log 2>&1; tail -5 $OUT_HOST/urdf_v4.log
step "6. robot import: crawler_v5"; $D run sim/demo/load_urdf_check.py -e URDF=/robot/crawler_v5/model/crawler_v5.urdf -e USD_DIR=/output/crawler_v5_usd > $OUT_HOST/urdf_v5.log 2>&1; tail -5 $OUT_HOST/urdf_v5.log
step "7. underbody scene: 12 rendered images"; sim/dataset/run_batches.sh smoke 1 12 2 1 2>&1 | tail -3
step "8. package"; cd ~/night && tar czf results.tgz out --exclude='*.usd' 2>/dev/null; ls -la results.tgz; du -sh out
touch ~/night/DONE; step finished
