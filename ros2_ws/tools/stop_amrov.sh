#!/usr/bin/env bash
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; [ -f "$WS/.amrov.pid" ] || { echo "not running"; exit 0; }
P="$(cat "$WS/.amrov.pid")"; kill -INT -- -"$P" 2>/dev/null; for _ in $(seq 1 20); do kill -0 "$P" 2>/dev/null || break; sleep 1; done
kill -KILL -- -"$P" 2>/dev/null; rm -f "$WS/.amrov.pid"; echo stopped
