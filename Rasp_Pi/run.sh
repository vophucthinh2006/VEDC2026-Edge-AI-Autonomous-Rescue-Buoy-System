#!/bin/bash
# Start the Pi runtime (main.py) for the STM32F407 controller: $NAV/$HBT/$CAM packets on UART4.
#
#   ./run.sh stm32 [options of main.py]
#   ./run.sh stm32 --no-lidar
#   ./run.sh [options]                             the same ("stm32" is the only controller)
#
# Settings: config/boat_stm32.yaml on top of config/settings.yaml. boat.bat stm32 deploy (on the PC)
# writes .boat_profile. The simulator is started with sim/run_boat.sh, not from here.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

usage() { sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

case "${1:-}" in
    stm32) shift ;;
    -h|--help) usage; exit 0 ;;
    ""|-*) ;;
    *) echo "unknown controller '$1'" >&2; usage >&2; exit 2 ;;
esac
CONTROLLER=stm32
PROGRAM=main.py
KEYS="serial stm32_port stm32_baud"
OVERLAY="config/boat_$CONTROLLER.yaml"
OVERLAYS=(--overlay "$OVERLAY")
# A Raspberry Pi 5 has its own USB port names (config/pi5_system.yaml), on top of the boat's settings.
if tr -d '\0' < /proc/device-tree/model 2>/dev/null | grep -q "Raspberry Pi 5"; then
    OVERLAYS+=(--overlay config/pi5_system.yaml)
fi

if [ -f .venv/bin/activate ]; then
    # shellcheck disable=SC1091
    . .venv/bin/activate
fi

# Port and baud of this controller's config, to show them and to catch a missing UART early.
# A --config or --overlay given on the command line may point elsewhere; the program then decides.
read -r PORT BAUD < <(python3 - $KEYS "${OVERLAYS[@]}" <<'EOF'
import sys
from pathlib import Path
from utils.config import load_config
section, port, baud = sys.argv[1:4]
config = load_config(Path("config/settings.yaml"), [Path(p) for p in sys.argv[5::2]])[section]
print(config[port], config[baud])
EOF
)
echo "controller: $CONTROLLER ($PROGRAM), link: $PORT @ $BAUD, settings: ${OVERLAYS[*]}"
case " $* " in
    *" --config "*|*" --overlay "*) ;;
    *) if [[ "$PORT" == /dev/* && ! -e "$PORT" ]]; then
           echo "$PORT does not exist: enable the UART (enable_uart=1) and check the wiring" >&2
           exit 1
       fi ;;
esac

# Options given here come after the controller's overlay, so an --overlay of yours wins over it.
exec python3 -u "$PROGRAM" "${OVERLAYS[@]}" "$@"
