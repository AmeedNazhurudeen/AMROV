#!/usr/bin/env bash
# Start the stack with UUV Simulator (no 3-D window), run the reef height-hold and photo-map check, stop.  tools/run_reef_check.sh [screenshot.png]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; export DISPLAY="${DISPLAY:-:0}" AMROV_GUI_PORT="${AMROV_GUI_PORT:-8081}"
"$HERE/start_amrov.sh" mode:=uuv gui:=false world:=reef >/dev/null || exit 1
sleep 20; timeout 900 python3 "$HERE/check_reef.py" "$@"; rc=$?
"$HERE/stop_amrov.sh" >/dev/null; exit $rc
