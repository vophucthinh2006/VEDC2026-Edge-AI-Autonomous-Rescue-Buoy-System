# Environment for the boat simulator. Source it, do not run it:
#   source /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/env.sh

SIM_DIR="${SIM_DIR:-$HOME/vedc_sim}"
VEDC_SIM_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SIM_DIR VEDC_SIM_REPO

# Gazebo Harmonic comes from the ROS 2 Jazzy vendor packages.
source /opt/ros/jazzy/setup.bash
export GZ_VERSION=harmonic
export GZ_IP=127.0.0.1

# WSLg renders on the CPU (llvmpipe) by default, far too slow for waves.
# d3d12 hands OpenGL to the Windows GPU driver.
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"   # llvmpipe on a machine without a GPU
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA

# The Python environment of the simulator (ai-edge-litert for the detector, on top of the system
# packages). Named after where it first came from, ArduPilot's install-prereqs.
if [ -f "$HOME/venv-ardupilot/bin/activate" ]; then source "$HOME/venv-ardupilot/bin/activate"; fi

# Models and worlds: ours first so they win over upstream ones of the same name.
export GZ_SIM_RESOURCE_PATH="$VEDC_SIM_REPO/models:$VEDC_SIM_REPO/worlds:\
$SIM_DIR/asv_wave_sim/gz-waves-models/models:\
$SIM_DIR/asv_wave_sim/gz-waves-models/world_models:\
$SIM_DIR/asv_wave_sim/gz-waves-models/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# System plugins: the wave / hydrodynamics plugins.
export GZ_SIM_SYSTEM_PLUGIN_PATH="$SIM_DIR/wave_ws/install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_GUI_PLUGIN_PATH="$SIM_DIR/asv_wave_sim/gz-waves/src/gui/plugins/waves_control/build${GZ_GUI_PLUGIN_PATH:+:$GZ_GUI_PLUGIN_PATH}"
if [ -f "$SIM_DIR/wave_ws/install/setup.bash" ]; then source "$SIM_DIR/wave_ws/install/setup.bash"; fi
