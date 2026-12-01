#!/bin/bash
# Rebuild the PCB from the schematic: place every part, autoroute with
# Freerouting, pour the GND planes, stitch them, then run DRC.
#
#   hardware/scripts/route_all.sh [<project dir>]
#
# The project dir defaults to hardware/kicad. matter-plant-sensor.kicad_pcb
# in it is OVERWRITTEN: placement and routing are regenerated from scratch, so
# any manual edits to the board are lost (commit first, or work on a copy).
#
# Needs KiCad 9 (macOS app paths below; override with KICAD_CLI / KICAD_PY)
# and the native Freerouting CLI on PATH (brew install freerouting).
#
# Environment knobs:
#   BCOST    cost of routing on the bottom layer (default 3.0; higher keeps
#            signals on top so the bottom GND plane stays in one piece)
#   PASSES   Freerouting max passes (default 100)
#   KEEP     set to 1 to keep the work directory (DSN, SES, logs)
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
PRJ=$(cd "${1:-$HERE/../kicad}" && pwd)
NAME=matter-plant-sensor
K=${KICAD_CLI:-/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli}
P=${KICAD_PY:-/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3}
BCOST=${BCOST:-3.0}
PASSES=${PASSES:-100}
W=$(mktemp -d "${TMPDIR:-/tmp}/plant-pcb.XXXXXX")
[ "${KEEP:-0}" = 1 ] && echo "work dir: $W" || trap 'rm -rf "$W"' EXIT
NOISE="Fontconfig|wxApp|memory leak"
kpy() { "$P" -B "$@" 2>&1 | { grep -vE "$NOISE" || true; }; }

command -v freerouting >/dev/null || { echo "freerouting not found on PATH" >&2; exit 1; }

echo "== netlist + footprint audit"
"$K" sch export netlist -o "$W/board.net" "$PRJ/$NAME.kicad_sch" >/dev/null 2>&1
python3 -B "$HERE/audit.py" "$W/board.net" "$PRJ"

echo "== placement"
kpy "$HERE/build_board.py" "$W/board.net" "$PRJ"

echo "== export DSN (GND left to the planes, bottom layer cost $BCOST)"
kpy -c "import pcbnew; pcbnew.ExportSpecctraDSN(pcbnew.LoadBoard('$PRJ/$NAME.kicad_pcb'), '$W/board.dsn')"
BCOST=$BCOST DSN="$W/board.dsn" python3 -B - <<'PY'
import os, re
p = os.environ["DSN"]
s = open(p).read()
# GND is carried by the copper planes: drop it from the router's net list
s = re.sub(r'\n\s*\(net GND\n\s*\(pins[^)]*\)\n\s*\)', '', s, count=1)
s = re.sub(r'(\(class Power[^\n]*?) GND\b', r'\1', s, count=1)
c = float(os.environ["BCOST"])
ar = f"""
    (autoroute_settings
      (fanout off) (autoroute on) (postroute on) (vias on)
      (via_costs 60) (plane_via_costs 5) (start_ripup_costs 100) (start_pass_no 1)
      (layer_rule F.Cu (active on) (preferred_direction vertical)
        (preferred_direction_trace_costs 1.0) (against_preferred_direction_trace_costs 1.3))
      (layer_rule B.Cu (active on) (preferred_direction horizontal)
        (preferred_direction_trace_costs {c}) (against_preferred_direction_trace_costs {c*1.5}))
    )"""
# must go just before the via definition (at the start of structure it crashes Freerouting)
i = s.index("\n    (via ", s.index("(structure"))
open(p, "w").write(s[:i] + ar + s[i:])
PY

echo "== autoroute (Freerouting)"
(cd "$W" && freerouting -de board.dsn -do board.ses -mp "$PASSES" -mt 6 > fr.log 2>&1) || true
[ -s "$W/board.ses" ] || { echo "Freerouting produced no session; see fr.log (rerun with KEEP=1)" >&2; exit 1; }
grep -E "Auto-routing stage completed|ERROR" "$W/fr.log" | sed -E 's/.*(INFO|WARN|ERROR) *//' | cut -c1-160 | head -3 || true

echo "== GND planes, stitching, island ties"
kpy "$HERE/route_finish.py" "$PRJ/$NAME.kicad_pcb" "$W/board.ses"
kpy "$HERE/stitch_islands.py" "$PRJ/$NAME.kicad_pcb"
kpy "$HERE/fix_gnd.py" "$PRJ/$NAME.kicad_pcb"
kpy "$HERE/layerstats.py" "$PRJ/$NAME.kicad_pcb"

echo "== DRC"
"$K" pcb drc --severity-all --schematic-parity -o "$W/drc.rpt" "$PRJ/$NAME.kicad_pcb" 2>/dev/null | grep -E "Found" || true
grep -E '^\[' "$W/drc.rpt" | sed 's/\].*/]/' | sort | uniq -c || true
