#!/bin/bash
# Run KiCad 9 from the Debian packages unpacked in tools/kicad/root (no system install).
# Usage: tools/kicad/kicad.sh kicad-cli <args>   |   tools/kicad/kicad.sh pcbnew file.kicad_pcb
K="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
R="$K/root"
export LD_LIBRARY_PATH="$R/usr/lib/x86_64-linux-gnu:$R/usr/lib/x86_64-linux-gnu/kicad${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export HOME="$K/home" XDG_CONFIG_HOME="$K/home/.config" XDG_CACHE_HOME="$K/home/.cache" XDG_DATA_HOME="$K/home/.local/share"
export KICAD_STOCK_DATA_HOME="$R/usr/share/kicad"
export KICAD9_SYMBOL_DIR="$R/usr/share/kicad/symbols" KICAD9_FOOTPRINT_DIR="$R/usr/share/kicad/footprints"
export KICAD9_3DMODEL_DIR="$K/3dmodels" KICAD9_TEMPLATE_DIR="$R/usr/share/kicad/template"
export PYTHONDONTWRITEBYTECODE=1
# KiCad's default library tables, once (Lab 19.1's ERC needs them; see labs/ch19/README.md)
H="$K/home/.config/kicad/9.0"
for t in sym-lib-table fp-lib-table; do
  [ -f "$H/$t" ] || { mkdir -p "$H"; cp "$R/usr/share/kicad/template/$t" "$H/"; }
done
tool="$1"; shift
if [ "$tool" = python3 ]; then            # Python with KiCad's pcbnew module
  export PYTHONPATH="$R/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
  exec python3 "$@"
fi
exec "$R/usr/bin/$tool" "$@"
