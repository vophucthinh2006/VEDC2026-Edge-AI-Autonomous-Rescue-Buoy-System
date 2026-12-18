#!/bin/bash
# Start the 3D boat simulator: Gazebo (waves + buoy) with the Pi + STM32F407 boat. The Pi's runtime
# (Rasp_Pi/main.py) drives the buoy through a simulated STM32F407 (tools/stm32_board_sim.py: the
# firmware's protocol, heading PID and mixing), reads the LiDAR as the LD14's serial stream, and the
# ESP32 shore station stands in on the simulated LoRa link (tools/hw_standins.sh).
#
#   bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/run_boat.sh [--start=east,north,heading] [--headless] [--world=...]
#
#   --headless  Gazebo without its window (physics and sensors only)
#   --start=    put the buoy at east,north (m from home) facing heading (deg) first
#               STM32_PI_ARGS="..." adds options to main.py, STM32_SIM_ARGS="..." to the board
#   --world=    lake (default): open water, marker buoys, one person in the water.
#               flood: a street under water, houses, obstacles on the way, one person in the
#               water and one on a roof (worlds/vedc_flood.sdf).
#               village: the flood scene with every case in it: one person in the water, one on a
#               roof, three in the water together, three on a roof together (worlds/vedc_village.sdf).
#               central: central Vietnam, November 2025, from press reports: a village by the lagoon
#               after Typhoon Kalmaegi (roofs gone, wrecked boats, 1.2 m of water), then a hamlet
#               flooded to the eaves with people on the roofs (worlds/vedc_central.sdf).
#               two: the lake with two people 3 m apart, 32 m east and 6.5 / 9.5 m north of the
#               start (worlds/vedc_two.sdf).
#
# Logs in ~/vedc_sim/sitl_run: pi.log, stm32_sim.log, stm32_events.log; a file named "confirm" there
# is one press of the victim's confirm button.
#
# Home position: HOME_LOCATION=lat,lon,alt,heading. Default: the middle of Ho da 01,
# the largest of the Ho Da quarry lakes in the VNU-HCM campus (OpenStreetMap
# relation 3634964), 217 m from the nearest shore. The Gazebo bow faces east,
# about 265 m of open water that way, so keep heading 90.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

HOME_LOCATION="${HOME_LOCATION:-10.883438,106.796019,10,90}"
WORLD="${WORLD:-vedc_lake.sdf}"
HEADLESS=0
PI_OVERLAYS=(--overlay config/sim.yaml)
START=""
for arg in "$@"; do
    case "$arg" in
        --headless) HEADLESS=1 ;;
        --start=*)  START="${arg#--start=}" ;;
        --world=lake)  ;;
        --world=flood) WORLD="vedc_flood.sdf" ;;
        --world=two)   WORLD="vedc_two.sdf" ;;
        --world=central) WORLD="vedc_central.sdf" ;;
        --world=village) WORLD="vedc_village.sdf" ;;
        *) echo "unknown option $arg" >&2; exit 2 ;;
    esac
done

GZ_ARGS=(-v 3 -r "$WORLD")
[ "$HEADLESS" = 1 ] && GZ_ARGS=(-s "${GZ_ARGS[@]}")

echo "Starting Gazebo: gz sim ${GZ_ARGS[*]}"
gz sim "${GZ_ARGS[@]}" &
GZ_PID=$!
PI_PID=""
HW_PIDS=""
# The Gazebo server was seen to hang on SIGTERM: give it 10 s, then kill it.
trap 'echo "Stopping Gazebo"; kill $PI_PID $HW_PIDS 2>/dev/null; kill $GZ_PID 2>/dev/null
      for _ in $(seq 10); do kill -0 $GZ_PID 2>/dev/null || break; sleep 1; done
      kill -9 $GZ_PID 2>/dev/null; wait $GZ_PID 2>/dev/null' EXIT

echo "Waiting for Gazebo to load the world"
for _ in $(seq 60); do
    gz topic -l 2>/dev/null | grep -q "vedc_buoy/lidar" && break
    sleep 1
done
sleep 2

RUN="$SIM_DIR/sitl_run"
mkdir -p "$RUN"
rm -f "$RUN/confirm"
WORLD_NAME="$(sed -n 's/.*<world name="\([^"]*\)".*/\1/p' "$VEDC_SIM_REPO/worlds/$WORLD" | head -n 1)"
source "$VEDC_SIM_REPO/tools/hw_standins.sh"
start_stm32_standins "$RUN" "${HOME_LOCATION%,*,*}" "$WORLD_NAME" "$START"
echo "STM32F407 board on $RUN/stm32_pty (log: $RUN/stm32_sim.log, $RUN/stm32_events.log), ${VEDC_LIDAR_MODEL:-ld14} LiDAR on $RUN/lidar_pty"
( cd "$VEDC_SIM_REPO/../Rasp_Pi"
  exec python3 -u main.py --overlay config/boat_stm32.yaml "${PI_OVERLAYS[@]}" --overlay "$RUN/stm32_ports.yaml" ${STM32_PI_ARGS:-}
) > "$RUN/pi.log" 2>&1 &
PI_PID=$!
echo "Pi STM32 runtime (main.py) running, log: $RUN/pi.log. Ctrl+C stops everything."
wait $GZ_PID
