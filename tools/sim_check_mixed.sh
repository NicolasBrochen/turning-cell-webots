#!/usr/bin/env bash
# Runs the mixed cell (worlds/mixed_cell.wbt) in Webots (fast mode, no rendering) for END simulated seconds and reports
# what the PLC, the robot, the rail and the VF-1 logged: collisions detected by the physics engine (contacts of the
# robot), grips, F/T contacts, vice handshakes, rail moves, cycle statistics, errors. Adapted copy of sim_check.sh
# (own build folder in Windows mode, so that it does not disturb a run of the turning cell).
#   tools/sim_check_mixed.sh            (END=400 by default)      exit code 1 if a collision was detected
#   SHOTS=<dir> tools/sim_check_mixed.sh   also saves the control images of controllers/mixed_shots (rendering on)
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
. "$ROOT/tools/webots_env.sh"
END=${END:-400}
if [ "$MODE" = windows ]; then
  RUN_ROOT="$(dirname "$RUN_ROOT")/tournage-mixed-build"
  rm -rf "$RUN_ROOT"
  mkdir -p "$RUN_ROOT/worlds"
  cp -r "$ROOT/controllers" "$ROOT/protos" "$RUN_ROOT/"
  rm -rf "$RUN_ROOT"/controllers/mcp_*
  find "$RUN_ROOT" -name __pycache__ -prune -exec rm -rf {} +
  printf '@echo off\r\nset "PATH=%s;%%PATH%%"\r\n"%s" %%*\r\n' "$(wslpath -w "$WIN_PY")" "$(wslpath -w "$WIN_WEBOTS")" \
    > "$RUN_ROOT/webots_run.bat"
fi
tmp="$RUN_ROOT/worlds/.sim_check_mixed.wbt"
cp "$ROOT/worlds/mixed_cell.wbt" "$tmp"
if [ -n "${SHOTS:-}" ]; then
  mkdir -p "$SHOTS" "$RUN_ROOT/shots"
  cat >> "$tmp" <<WBT
Robot {
  name "mixed_shots"
  controller "mixed_shots"
  controllerArgs [ "$(winpath "$RUN_ROOT/shots")" "$END" ]
  supervisor TRUE
}
WBT
  opts="--batch --mode=fast --stdout --stderr"
else
  cat >> "$tmp" <<WBT
Robot {
  name "sim_check"
  controller "sim_check"
  controllerArgs [ "$END" ]
  supervisor TRUE
}
WBT
  opts="--batch --mode=fast --minimize --no-rendering --stdout --stderr"
fi
log="$ROOT/.sim_check_mixed.log"
run_webots "$tmp" $opts > "$log" 2>&1 || true
rm -f "$tmp"
if [ -n "${SHOTS:-}" ]; then cp "$RUN_ROOT"/shots/*.jpg "$SHOTS"/ 2>/dev/null || true; fi
grep -E "MIXED_SHOTS|COLLISION|gripped|contact|failed|ROBOT|Crates exchanged|Traceback|Error|ERROR|WARNING|SIM_CHECK|STATS|vice|cycle done|Finished part|not found|clearance" "$log" \
  | sed 's/^\[[a-z_ ]*\] //' || true
n=$(grep -c "COLLISION" "$log" || true)
echo "== $n collision(s) in $END s (full log: .sim_check_mixed.log)"
[ "$n" -eq 0 ]
