#!/bin/bash
# Phase 2E GPU benchmark: worker setup on pushpak-spot (Ubuntu 22.04, kernel 6.8.0-1070-azure, Tesla T4).
# Installs: NVIDIA 570-server driver (full, includes GL/EGL/Vulkan user libs) with prebuilt signed
# kernel modules, Docker Engine (docker.com repo), NVIDIA Container Toolkit. ROS 2, Gazebo Harmonic and
# ArduPilot SITL come from the same official challenge image the main VM uses (pinned by digest).
set -euxo pipefail
export DEBIAN_FRONTEND=noninteractive
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg rsync tmux jq sysstat
# 1. NVIDIA driver, graphics-capable (not the headless variant)
sudo apt-get install -y nvidia-driver-570-server linux-modules-nvidia-570-server-azure nvidia-utils-570-server
# 2. Docker Engine
sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --batch --yes --dearmor -o /etc/apt/keyrings/docker.gpg
echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu jammy stable" | sudo tee /etc/apt/sources.list.d/docker.list
# 3. NVIDIA Container Toolkit
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --batch --yes --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
sudo usermod -aG docker azureuser
# 4. Pull the official challenge image by the digest the main VM runs
sudo docker pull theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b
sudo docker tag theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b theamanansari/meity-uav-challenge:latest
echo INSTALL_DONE
