#!/usr/bin/env python3

import sys
import subprocess
import shutil
from pathlib import Path
from urllib.parse import urlparse


ROOT = Path(__file__).resolve().parents[1]

# Supported simulation algorithms
ALGORITHMS = {
    "apf": {
        "name": "Enhanced APF V4.2",
        "script": ROOT / "scripts/run_apf_demo_v4.sh"
    }
}


def show_error(message):

    print(f"ERROR: {message}", file=sys.stderr)

    if shutil.which("zenity"):
        subprocess.run([
            "zenity",
            "--error",
            "--title=RoboPath Launcher",
            "--text=" + message
        ])

    sys.exit(1)


def main():

    if len(sys.argv) != 2:
        show_error("No valid simulation URL provided.")

    url = urlparse(sys.argv[1])

    # Validate custom protocol
    if (
        url.scheme != "robopath"
        or url.netloc != "launch"
        or url.query
        or url.fragment
        or url.params
    ):
        show_error("Invalid RoboPath URL.")

    algorithm = url.path.removeprefix("/")

    # Only allow registered algorithms
    if algorithm not in ALGORITHMS:
        show_error("Unsupported algorithm.")

    config = ALGORITHMS[algorithm]
    script = config["script"]

    # Check dependencies
    if not Path("/opt/ros/jazzy/setup.bash").is_file():
        show_error("ROS 2 Jazzy is not installed.")

    if not (ROOT / "install/setup.bash").is_file():
        show_error("ROS 2 workspace is not built.")

    if not script.is_file():
        show_error("Simulation launch script not found.")

    if not shutil.which("gnome-terminal"):
        show_error("GNOME Terminal is not installed.")

    # Prevent launching over an existing APF simulation
    check = subprocess.run(
        [
            "bash", "-c",
            'source /opt/ros/jazzy/setup.bash && '
            'timeout 8s ros2 node list'
        ],
        capture_output=True,
        text=True
    )

    if check.returncode != 0:
        show_error("Unable to check running ROS 2 nodes.")

    if "/apf_controller" in check.stdout.splitlines():
        show_error("APF simulation is already running.")

    print(f"Launching {config['name']}")

    subprocess.Popen([
        "gnome-terminal",
        "--title=RoboPath - APF Simulation",
        "--",
        "bash",
        str(script)
    ])


if __name__ == "__main__":
    main()

