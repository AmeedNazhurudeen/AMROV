#!/usr/bin/env bash
# Operate every page of the control screen against the UUV simulator (no window). Uses port 8081 and a throw-away data folder.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"
export AMROV_GUI_PORT=8081 AMROV_DATA_DIR="$(mktemp -d)"
"$HERE/start_amrov.sh" mode:=uuv gui:=false >/dev/null || exit 1
timeout 1500 python3 "$HERE/check_gui.py"; rc=$?
"$HERE/stop_amrov.sh" >/dev/null; rm -rf "$AMROV_DATA_DIR"; exit $rc
