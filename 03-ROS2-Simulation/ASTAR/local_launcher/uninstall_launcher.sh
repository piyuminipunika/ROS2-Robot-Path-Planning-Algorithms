#!/usr/bin/env bash

set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

CONFIG="$HOME/.local/share/robopath/launcher/algorithms.json"

echo "=========================================="
echo "    RoboPath A* Launcher Uninstaller"
echo "=========================================="

python3 - "$ROOT" "$CONFIG" <<'PY'

import json
import sys
import shutil
from pathlib import Path
from datetime import datetime

root = Path(sys.argv[1]).resolve()
config = Path(sys.argv[2])

if not config.is_file():
    print("Launcher configuration not found.")
    sys.exit(0)

algorithms = json.loads(config.read_text())

if "astar" not in algorithms:
    print("A* launcher is not registered.")
    sys.exit(0)

registered_root = Path(
    algorithms["astar"]["workspace"]
).expanduser().resolve()

if registered_root != root:
    print("Another A* installation is registered.")
    print("No changes made.")
    sys.exit(1)

stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

backup = config.with_name(
    f"algorithms.json.backup.{stamp}"
)

shutil.copy2(config, backup)

del algorithms["astar"]

temporary = config.with_suffix(".tmp")

temporary.write_text(
    json.dumps(algorithms, indent=4) + "\n"
)

temporary.replace(config)

print("A* launcher registration removed.")

print("\nRemaining algorithms:")

for algorithm in algorithms:
    print(" -", algorithm)

if not algorithms:
    print("No algorithms currently registered.")

print("\nConfiguration backup:", backup)

PY

echo ""
echo "Simulation files were preserved."
echo "Performance results were preserved."
echo "Other algorithm registrations were preserved."
