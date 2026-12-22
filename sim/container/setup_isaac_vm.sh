#!/bin/bash
# First-boot setup for Isaac Sim on an Ubuntu 22.04 GCP VM with one NVIDIA L4.
# NOT TESTED by me: commands are from memory of the official docs. Read each step before running.
# Usage:  NGC_API_KEY=<your key> ISAAC_TAG=<tag from ngc.nvidia.com> bash setup_isaac_vm.sh
set -euo pipefail
: "${NGC_API_KEY:?set NGC_API_KEY (free key from ngc.nvidia.com)}"
: "${ISAAC_TAG:?set ISAAC_TAG (latest Isaac Sim tag shown on NGC, e.g. 5.x.x)}"

echo "== 1. NVIDIA driver =="
if ! nvidia-smi >/dev/null 2>&1; then
  sudo apt-get update && sudo apt-get install -y python3 python3-pip curl
  curl -fsSL -o /tmp/install_gpu_driver.py https://raw.githubusercontent.com/GoogleCloudPlatform/compute-gpu-installation/main/linux/install_gpu_driver.py
  sudo python3 /tmp/install_gpu_driver.py
  echo "Driver installed. If nvidia-smi still fails, reboot (sudo reboot) and run this script again."
fi
nvidia-smi

echo "== 2. Docker =="
if ! command -v docker >/dev/null; then
  curl -fsSL https://get.docker.com | sudo sh
  sudo usermod -aG docker "$USER"
fi

echo "== 3. NVIDIA container toolkit =="
if ! dpkg -s nvidia-container-toolkit >/dev/null 2>&1; then
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
  sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl restart docker
fi

echo "== 4. Pull Isaac Sim (large download, 15-20 GB) =="
echo "$NGC_API_KEY" | sudo docker login nvcr.io --username '$oauthtoken' --password-stdin
sudo docker pull "nvcr.io/nvidia/isaac-sim:${ISAAC_TAG}"

echo "== 5. Folders for caches, your files and output images =="
mkdir -p ~/isaac/{cache/kit,cache/ov,cache/pip,cache/glcache,cache/computecache,logs,data,work}
cp -n ~/crawler_v4.urdf ~/isaac/work/ 2>/dev/null || true

cat <<EOF

Done. Start a shell inside the container (headless, no screen) with:

sudo docker run --name isaac-sim --entrypoint bash -it --gpus all --rm --network=host \\
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=N \\
  -v ~/isaac/cache/kit:/isaac-sim/kit/cache:rw -v ~/isaac/cache/ov:/root/.cache/ov:rw \\
  -v ~/isaac/cache/pip:/root/.cache/pip:rw -v ~/isaac/cache/glcache:/root/.cache/nvidia/GLCache:rw \\
  -v ~/isaac/cache/computecache:/root/.nv/ComputeCache:rw -v ~/isaac/logs:/root/.nvidia-omniverse/logs:rw \\
  -v ~/isaac/data:/root/.local/share/ov/data:rw -v ~/isaac/work:/work:rw \\
  nvcr.io/nvidia/isaac-sim:${ISAAC_TAG}

Inside it, check your scripts in /work. Save rendered images to /work/out so they stay on the VM disk.
To watch live you need the WebRTC streaming client and open ports, only to your own IP. See NVIDIA's docs for the current port numbers.
Stop the VM when you are done: gcloud compute instances stop nvidia-32gb-machine --zone asia-south1-b
EOF
