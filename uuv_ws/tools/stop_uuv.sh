#!/bin/bash
# Stop exactly what start_uuv.sh started.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$WS/run/pgid" ] || { echo "nothing to stop"; exit 0; }
g="$(cat "$WS/run/pgid")"
kill -INT -- "-$g" 2>/dev/null
for _ in $(seq 20); do kill -0 -- "-$g" 2>/dev/null || break; sleep 0.5; done
kill -KILL -- "-$g" 2>/dev/null; rm -f "$WS/run/pgid"; echo "stopped"
