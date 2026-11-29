#!/usr/bin/env bash

set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

LAUNCHER="$ROOT/local_launcher/launcher.py"

APP_DIR="$HOME/.local/share/applications"

DESKTOP_FILE="$APP_DIR/robopath-launcher.desktop"

echo "=========================================="
echo "    RoboPath Local Launcher Installer"
echo "=========================================="

if [[ ! -f "$LAUNCHER" ]]; then
    echo "ERROR: Launcher file not found."
    exit 1
fi

if [[ ! -f "$ROOT/install/setup.bash" ]]; then
    echo "ERROR: Workspace is not built."
    echo "Run install.sh first."
    exit 1
fi

mkdir -p "$APP_DIR"

# Preserve existing launcher configuration

if [[ -f "$DESKTOP_FILE" ]]; then
    BACKUP="$DESKTOP_FILE.backup.$(date +%Y%m%d_%H%M%S)"
    cp "$DESKTOP_FILE" "$BACKUP"
    echo "Existing launcher backed up: $BACKUP"
fi

# Register custom protocol

cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=RoboPath Simulation Launcher
Comment=Launch ROS 2 Gazebo simulations
Exec=/usr/bin/python3 "$LAUNCHER" %u
Icon=applications-engineering
Terminal=false
NoDisplay=true
Categories=Education;Science;
MimeType=x-scheme-handler/robopath;
EOF

chmod +x "$LAUNCHER"

xdg-mime default robopath-launcher.desktop \
    x-scheme-handler/robopath

if command -v update-desktop-database >/dev/null; then
    update-desktop-database "$APP_DIR"
fi

echo ""
echo "Launcher installation completed."
echo ""
echo "Registered protocol:"
xdg-mime query default x-scheme-handler/robopath

echo ""
echo "Test using:"
echo 'xdg-open "robopath://launch/apf"'
