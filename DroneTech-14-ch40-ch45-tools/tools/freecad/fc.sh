#!/bin/bash
# Run FreeCAD 26.3 (unpacked AppImage) with all its settings kept inside DroneTech.
#   tools/freecad/fc.sh freecadcmd script.py      # command line, no window
#   tools/freecad/fc.sh freecad file.FCStd        # the GUI (needs a display, e.g. Xvfb :99)
HERE="$(cd "$(dirname "$0")" && pwd)"
export FREECAD_USER_HOME="$HERE/home"
export XDG_CONFIG_HOME="$HERE/home/.config"
export XDG_DATA_HOME="$HERE/home/.local/share"
export XDG_CACHE_HOME="$HERE/home/.cache"
export PYTHONDONTWRITEBYTECODE=1            # no __pycache__ folders next to the lab scripts ...
mkdir -p "$FREECAD_USER_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" "$XDG_CACHE_HOME"
MARK="$FREECAD_USER_HOME/.run-start"
touch "$MARK"
"$HERE/squashfs-root/AppRun" "$@"
STATUS=$?
# ... but the FreeCAD window compiles the script it opens anyway: remove what this run made
find "$HERE/../../labs" -type d -name __pycache__ -newer "$MARK" -prune -exec rm -rf {} + 2>/dev/null
exit $STATUS
