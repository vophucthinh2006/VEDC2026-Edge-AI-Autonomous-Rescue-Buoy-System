#!/bin/bash
# Build the wave simulation (waves + hull hydrodynamics). No sudo; run sim/install_deps.sh once before.
#   bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/build.sh
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
set -u
JOBS="${JOBS:-$(nproc)}"

build_waves() {
    echo "=== asv_wave_sim"
    # OGRE-Next ships inside the ROS vendor package, outside pkg-config's default search.
    export PKG_CONFIG_PATH="/opt/ros/jazzy/opt/gz_ogre_next_vendor/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
    mkdir -p "$SIM_DIR/wave_ws"
    cd "$SIM_DIR/wave_ws"
    colcon build --merge-install \
        --base-paths "$SIM_DIR/asv_wave_sim" \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF -DCMAKE_CXX_STANDARD=17
    echo "=== waves_control GUI plugin"
    local gui="$SIM_DIR/asv_wave_sim/gz-waves/src/gui/plugins/waves_control"
    cmake -S "$gui" -B "$gui/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
    cmake --build "$gui/build" -j"$JOBS"
}

build_waves
echo "BUILD_OK"
