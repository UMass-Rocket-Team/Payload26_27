#!/usr/bin/env bash
# Runs on the Linux desktop host, including on every Dev Container start.
set -euo pipefail
if [[ -e /.dockerenv || "${XAUTHORITY:-}" == /run/rover-display/* ]]; then
    echo 'Run this script on the Ubuntu/WSL host, not inside the Dev Container.' >&2
    echo 'VS Code runs it automatically when opening the container.' >&2
    exit 1
fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)
command -v xauth >/dev/null || { echo 'Install host utility xauth first.' >&2; exit 1; }
: "${DISPLAY:?Launch VS Code from the Ubuntu graphical desktop (DISPLAY is missing).}"
[[ "$DISPLAY" =~ ^:[0-9]+(\.[0-9]+)?$ ]] || { echo "Expected a local X11/XWayland DISPLAY, got $DISPLAY" >&2; exit 1; }
display_number=${DISPLAY#:}; display_number=${display_number%%.*}
[[ -S "/tmp/.X11-unix/X$display_number" ]] || { echo 'X11 socket is missing.' >&2; exit 1; }
auth=${XAUTHORITY:-$HOME/.Xauthority}
[[ -r "$auth" ]] || { echo "Cannot read Xauthority: $auth" >&2; exit 1; }
umask 077
runtime="$root/.devcontainer/.runtime"
mkdir -p "$runtime"
chmod 700 "$runtime"
tmp=$(mktemp "$runtime/Xauthority.XXXXXX")
trap 'rm -f "$tmp"' EXIT
# FamilyWild permits the cookie to work across the container hostname boundary.
# Only the current display's cookie is copied, never the whole desktop auth file.
records=$(xauth -f "$auth" nlist "$DISPLAY")
[[ -n "$records" ]] || { echo "No Xauthority cookie for $DISPLAY" >&2; exit 1; }
printf '%s\n' "$records" | sed 's/^..../ffff/' | xauth -f "$tmp" nmerge -
chmod 600 "$tmp"
mv -f "$tmp" "$runtime/Xauthority"
echo "Prepared private Xauthority for DISPLAY=$DISPLAY ($runtime)."
