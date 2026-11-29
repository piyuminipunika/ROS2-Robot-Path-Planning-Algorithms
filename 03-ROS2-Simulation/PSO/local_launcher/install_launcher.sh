#!/usr/bin/env bash

set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

SHARED_DIR="$HOME/.local/share/robopath/launcher"
APP_DIR="$HOME/.local/share/applications"
DESKTOP_FILE="$APP_DIR/robopath-launcher.desktop"

echo "=========================================="
echo " RoboPath Universal Launcher V2 Installer"
echo "=========================================="

# Check PSO installation.

if [[ ! -f "$ROOT/install/setup.bash" ]]; then
    echo "ERROR: PSO workspace is not built."
    echo "Run install.sh first."
    exit 1
fi

if [[ ! -f "$ROOT/scripts/run_pso_demo.sh" ]]; then
    echo "ERROR: PSO launch script not found."
    exit 1
fi

if [[ ! -f "$ROOT/local_launcher/launcher.py" ]]; then
    echo "ERROR: Universal launcher not found."
    exit 1
fi

mkdir -p "$SHARED_DIR" "$APP_DIR"

# Backup existing launcher files.

STAMP="$(date +%Y%m%d_%H%M%S_%N)"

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

# Register PSO while preserving existing algorithms.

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

# Detect existing standard installations if not registered.

distribution = Path.home() / "robopath_distribution"

existing = {
    "apf": {
        "name": "Enhanced APF V4.2",
        "workspace": str(distribution / "APF_V1"),
        "script": "scripts/run_apf_demo_v4.sh"
    },
    "astar": {
        "name": "A* Path Planning V1.0",
        "workspace": str(distribution / "ASTAR_V1"),
        "script": "scripts/run_astar_demo.sh"
    }
}

for key, config in existing.items():

    workspace = Path(config["workspace"])

    if key not in algorithms:

        if (
            (workspace / "install/setup.bash").is_file()
            and
            (workspace / config["script"]).is_file()
        ):

            algorithms[key] = config

# Register current PSO installation.

algorithms["pso"] = {
    "name": "PSO Path Planning V1.0",
    "workspace": str(root),
    "script": "scripts/run_pso_demo.sh"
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

# Install Universal Launcher V2.

cp "$ROOT/local_launcher/launcher.py" \
   "$SHARED_DIR/launcher.py"

chmod +x "$SHARED_DIR/launcher.py"

# Register protocol handler.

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

echo
echo "=========================================="
echo " LAUNCHER V2 INSTALLATION SUCCESSFUL"
echo "=========================================="

echo
echo "Test using:"
echo 'xdg-open "robopath://launch/pso"'
