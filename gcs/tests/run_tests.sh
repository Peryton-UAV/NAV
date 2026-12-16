#!/usr/bin/env bash
# Builds and runs the GCS SLAM link tests, cross-checked against the drone-side Python protocol.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="$HERE/../../ros2_ws/src/peryton_nav"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# 1. Fixtures from the real Python encoder
PYTHONPATH="$PY" python3 - "$WORK" <<'PYEOF'
import json, sys
from peryton_nav.core.protocol import map_message, encode
out = sys.argv[1]
state = {"t": "state", "pose": {"x": 4.8, "y": 1.2, "z": 1.8, "yaw": 60.0},
         "health": {"state": 1, "reason": "low texture (46 features)", "std": 0.31, "features": 46, "rate": 29.5},
         "nav": {"mode": "mission", "message": "Mission: to WP2", "wp_index": 1, "target": [15.1, 7.6, 3.0]}}
open(f"{out}/state.json", "wb").write(encode(state))
# 3x2 grid, row-major from the bottom row: [free, occ, unknown], [unknown, unknown, free]
open(f"{out}/map.json", "wb").write(encode(map_message(3, 2, 0.5, -1.0, -2.0, [0, 100, -1, -1, -1, 0])))
PYEOF

# 2. Build + run the Qt test
cmake -S "$HERE" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build "$WORK/build" -j2 >/dev/null
QT_QPA_PLATFORM=offscreen FIXTURES="$WORK" CMD_OUT="$WORK/cmds.jsonl" "$WORK/build/test_slamlink"

# 3. Every command the GCS sent must pass the drone's validator
PYTHONPATH="$PY" python3 - "$WORK/cmds.jsonl" <<'PYEOF'
import sys
from peryton_nav.core.protocol import parse_command
lines = [l for l in open(sys.argv[1], "rb").read().split(b"\n") if l.strip()]
cmds = [parse_command(l)["cmd"] for l in lines]
expected = ["hello", "goto", "mission_set", "mission_start", "pause", "resume", "cancel", "return_explored",
            "nogo_set", "map_list", "map_save", "map_load", "relocalize"]
assert cmds == expected, cmds
print(f"PASS: drone accepted all {len(cmds)} GCS commands")
PYEOF
