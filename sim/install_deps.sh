#!/bin/bash
# One-time system packages for the boat simulator, run INSIDE WSL Ubuntu 24.04.
# Needs sudo (asks for your password). Gazebo Harmonic itself comes from the
# ROS 2 Jazzy vendor packages that are already installed.
#
#   bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/install_deps.sh
set -euo pipefail

sudo apt-get update
# asv_wave_sim (waves + hull hydrodynamics)
sudo apt-get install -y \
    libcgal-dev libfftw3-dev rapidjson-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
    python3-colcon-common-extensions

# The simulator's Python (sim/env.sh activates it): the system packages plus the detector's runtime.
sudo apt-get install -y python3-venv python3-yaml python3-numpy python3-opencv python3-serial python3-pil
if [ ! -d "$HOME/venv-ardupilot" ]; then python3 -m venv --system-site-packages "$HOME/venv-ardupilot"; fi
"$HOME/venv-ardupilot/bin/pip" install ai-edge-litert

echo "Done."
