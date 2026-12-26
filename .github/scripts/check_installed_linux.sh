#!/usr/bin/env bash
# Run inside a disposable Ubuntu container with the native package installed.
set -euo pipefail

for binary in /usr/bin/ozton-{hub,cli}; do
    linkage=$(ldd "$binary")
    echo "$linkage"
    if grep -q 'not found' <<< "$linkage"; then exit 1; fi
done

checks=$(cd "$(dirname "$0")" && pwd)
HOME=$(mktemp -d)
XDG_RUNTIME_DIR=$(mktemp -d)
export HOME XDG_RUNTIME_DIR XDG_CONFIG_HOME="$HOME/.config"
cd "$HOME"
ozton-cli --version
python3 -B "$checks/check_v5_usb.py"
python3 -B "$checks/student_workflow.py" /usr/bin/ozton-cli
test -s "Student Robot/cad/robot.ozcad/meshes.glb"
mkdir -p .config/ozton-hub
printf '{"last_project":"%s/Student Robot/ozton.json"}\n' "$HOME" >.config/ozton-hub/settings.json

# Wait for the window to be mapped and require a graceful shortcut-driven exit.
timeout 60s xvfb-run -a -s '-screen 0 1440x900x24' dbus-run-session -- bash -ec '
    ozton-hub &
    hub=$!
    window=$(xdotool search --sync --onlyvisible --name "^Ozton Hub$")
    xdotool windowfocus --sync "$window"
    xdotool key ctrl+w ctrl+q
    wait "$hub"
'

# Opening adds the project to Recents. Closing clears only the startup path.
jq -e --arg project "$HOME/Student Robot/ozton.json" \
    '.recent == [$project] and .last_project == null' .config/ozton-hub/settings.json
