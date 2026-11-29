#!/usr/bin/env bash

set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

SHARED_DIR="$HOME/.local/share/robopath/launcher"
APP_DIR="$HOME/.local/share/applications"

DESKTOP_FILE="$APP_DIR/robopath-launcher.desktop"

echo "=========================================="
echo "    RoboPath Universal Launcher Installer"
echo "=========================================="

# Check A* workspace

if [[ ! -f "$ROOT/install/setup.bash" ]]; then
    echo "ERROR: A* workspace is not built."
    echo "Run install.sh first."
    exit 1
fi

if [[ ! -f "$ROOT/scripts/run_astar_demo.sh" ]]; then
    echo "ERROR: A* launch script not found."
    exit 1
fi

mkdir -p "$SHARED_DIR"
mkdir -p "$APP_DIR"

# Backup existing configuration

STAMP="$(date +%Y%m%d_%H%M%S)"

for FILE in launcher.py algorithms.json
do
    if [[ -f "$SHARED_DIR/$FILE" ]]; then
        cp "$SHARED_DIR/$FILE" \
           "$SHARED_DIR/$FILE.backup.$STAMP"
    fi
done

if [[ -f "$DESKTOP_FILE" ]]; then
    cp "$DESKTOP_FILE" \
       "$DESKTOP_FILE.backup.$STAMP"
fi

# Register A* while preserving existing algorithms

python3 - "$ROOT" "$SHARED_DIR/algorithms.json" <<'PY'

import json
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
config_file = Path(sys.argv[2])

algorithms = {}

if config_file.exists():
    algorithms = json.loads(config_file.read_text())

if not isinstance(algorithms, dict):
    raise RuntimeError("Invalid algorithm configuration")

# Preserve an existing APF registration.
# Detect the standard APF installation if needed.

apf_root = Path.home() / "robopath_distribution/APF_V1"

if "apf" not in algorithms:
    if (
        (apf_root / "install/setup.bash").is_file()
        and
        (apf_root / "scripts/run_apf_demo_v4.sh").is_file()
    ):
        algorithms["apf"] = {
            "name": "Enhanced APF V4.2",
            "workspace": str(apf_root),
            "script": "scripts/run_apf_demo_v4.sh"
        }

# Register current A* installation

algorithms["astar"] = {
    "name": "A* Path Planning V1.0",
    "workspace": str(root),
    "script": "scripts/run_astar_demo.sh"
}

temporary = config_file.with_suffix(".tmp")

temporary.write_text(
    json.dumps(algorithms, indent=4) + "\n"
)

temporary.replace(config_file)

print("Registered algorithms:")

for algorithm in algorithms:
    print(" -", algorithm)

PY

# Install shared launcher

cp "$ROOT/local_launcher/launcher.py" \
   "$SHARED_DIR/launcher.py"

chmod +x "$SHARED_DIR/launcher.py"

# Register desktop protocol

cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=RoboPath Universal Launcher
Comment=Launch RoboPath ROS 2 Gazebo simulations
Exec=/usr/bin/python3 "$SHARED_DIR/launcher.py" %u
Icon=applications-engineering
Terminal=false
NoDisplay=true
Categories=Education;Science;
MimeType=x-scheme-handler/robopath;
EOF

xdg-mime default robopath-launcher.desktop \
    x-scheme-handler/robopath

if command -v update-desktop-database >/dev/null; then
    update-desktop-database "$APP_DIR"
fi

echo ""
echo "=========================================="
echo "    LAUNCHER INSTALLATION SUCCESSFUL"
echo "=========================================="

echo ""
echo "Test using:"
echo 'xdg-open "robopath://launch/astar"'
