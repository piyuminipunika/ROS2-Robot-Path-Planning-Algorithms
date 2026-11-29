#!/usr/bin/env bash

set -e

DESKTOP_FILE="$HOME/.local/share/applications/robopath-launcher.desktop"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -f "$DESKTOP_FILE" ]]; then

    if grep -Fxq "Exec=/usr/bin/python3 \"$ROOT/local_launcher/launcher.py\" %u" "$DESKTOP_FILE"; then
        rm "$DESKTOP_FILE"
        echo "Portable RoboPath Launcher removed."
    else
        echo "Another launcher configuration is registered."
        echo "No files removed."
        exit 1
    fi

else
    echo "RoboPath Launcher is not installed."
fi

if command -v update-desktop-database >/dev/null; then
    update-desktop-database "$HOME/.local/share/applications"
fi

echo "Simulation files and performance graphs were preserved."
