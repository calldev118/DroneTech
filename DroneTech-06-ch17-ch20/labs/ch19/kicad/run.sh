#!/bin/bash
# Build PM-19 from scratch: schematic -> ERC -> netlist -> board -> DRC -> fab files.
#   bash labs/ch19/kicad/run.sh          (from the book folder; about 30 s)
#   RENDER=1 bash labs/ch19/kicad/run.sh (also the FreeCAD 3D renders; needs Xvfb)
set -e
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
K="$ROOT/tools/kicad/kicad.sh"
D="$ROOT/labs/ch19/kicad"
cd "$D/pm19"

summary() {  # print the counts in an ERC or DRC json report
  python3 - "$1" <<'PY'
import json, sys
from collections import Counter
d = json.load(open(sys.argv[1]))
v = [x for s in d.get("sheets", [{"violations": d.get("violations", [])}]) for x in s["violations"]]
c = Counter(f'{x["severity"]}:{x["type"]}' for x in v)
print(" ", sys.argv[1], "violations", len(v), dict(c) or "",
      "| unconnected", len(d.get("unconnected_items", [])),
      "| parity", len(d.get("schematic_parity", [])))
PY
}

echo "1. schematic";  "$K" python3 "$D/pm19_sch.py"
echo "2. ERC";        "$K" kicad-cli sch erc --format json --severity-all -o erc.json pm19.kicad_sch >/dev/null
summary erc.json
echo "3. netlist";    "$K" kicad-cli sch export netlist --format kicadsexpr -o pm19.net pm19.kicad_sch >/dev/null
echo "4. board";      "$K" python3 "$D/pm19_pcb.py"
echo "5. DRC";        "$K" kicad-cli pcb drc --schematic-parity --severity-all --format json -o drc.json pm19.kicad_pcb >/dev/null
summary drc.json
echo "6. fab files in labs/ch19/kicad/out"
O="$D/out"; mkdir -p "$O/gerbers"
"$K" kicad-cli pcb export gerbers -o "$O/gerbers/" \
    --layers F.Cu,B.Cu,F.Paste,F.Silkscreen,F.Mask,B.Mask,B.Silkscreen,Edge.Cuts pm19.kicad_pcb >/dev/null
"$K" kicad-cli pcb export drill --format excellon -o "$O/gerbers/" pm19.kicad_pcb >/dev/null
"$K" kicad-cli pcb export pos --side front --format csv --units mm -o "$O/pm19-pos.csv" pm19.kicad_pcb >/dev/null
"$K" kicad-cli sch export bom --fields 'Reference,Value,Footprint,${QUANTITY}' \
    --group-by Value,Footprint -o "$O/pm19-bom.csv" pm19.kicad_sch >/dev/null
"$K" kicad-cli sch export pdf -o "$O/pm19-schematic.pdf" pm19.kicad_sch >/dev/null
"$K" kicad-cli pcb export step --subst-models --include-tracks --include-pads --include-zones \
    --include-silkscreen --include-soldermask -f -o "$O/pm19.step" pm19.kicad_pcb >/dev/null
ls "$O" "$O/gerbers" | tr '\n' ' '; echo
if [ -n "$RENDER" ]; then
  echo "7. FreeCAD renders"
  XPID=
  if [ -z "$DISPLAY" ]; then          # no screen (a server): a virtual one, Xvfb :98
    Xvfb :98 -screen 0 1920x1200x24 -nolisten tcp >/dev/null 2>&1 & XPID=$!
    sleep 2; export DISPLAY=:98
  fi                                   # WSLg or a desktop: its own screen
  "$ROOT/tools/freecad/fc.sh" freecad "$D/render_fc.py" 2>/dev/null | grep saved || true
  [ -z "$XPID" ] || kill $XPID
fi
