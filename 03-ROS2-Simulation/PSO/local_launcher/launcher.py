#!/usr/bin/env python3

import sys
import json
import subprocess
import shutil

from pathlib import Path
from urllib.parse import urlparse


CONFIG_FILE = (
    Path(__file__).resolve().parent
    / "algorithms.json"
)

ROS_SETUP = Path("/opt/ros/jazzy/setup.bash")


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


def load_algorithms():

    try:

        with CONFIG_FILE.open() as file:
            return json.load(file)

    except (OSError, ValueError) as error:

        show_error(
            f"Unable to load algorithm configuration:\n{error}"
        )


def check_running_simulations():

    try:

        check = subprocess.run(
            [
                "bash",
                "-c",
                "source /opt/ros/jazzy/setup.bash && "
                "timeout 8s ros2 node list"
            ],
            capture_output=True,
            text=True,
            timeout=12
        )

    except subprocess.TimeoutExpired:

        show_error("ROS 2 node check timed out.")

    if check.returncode != 0:

        show_error("Unable to check running ROS 2 nodes.")

    running_nodes = set(check.stdout.splitlines())

    blocked_nodes = {
        "/apf_controller",
        "/pso_planner", "/pso_path_follower", "/astar_planner",
        "/path_follower",
        "/robot_state_publisher",
        "/ros_gz_bridge"
    }

    conflicts = running_nodes.intersection(blocked_nodes)

    if conflicts:

        show_error(
            "Another simulation is already running.\n\n"
            + "\n".join(sorted(conflicts))
            + "\n\nStop the existing simulation first."
        )


def main():

    if len(sys.argv) != 2:

        show_error("No valid simulation URL provided.")

    url = urlparse(sys.argv[1])

    # Validate protocol

    if (
        url.scheme != "robopath"
        or url.netloc != "launch"
        or url.query
        or url.fragment
        or url.params
    ):

        show_error("Invalid RoboPath URL.")

    algorithm = url.path.removeprefix("/")

    algorithms = load_algorithms()

    # Allow registered algorithms only

    if algorithm not in algorithms:

        show_error("Unsupported algorithm.")

    config = algorithms[algorithm]

    workspace = Path(
        config["workspace"]
    ).expanduser().resolve()

    script = (
        workspace / config["script"]
    ).resolve()

    # Check dependencies

    if not ROS_SETUP.is_file():

        show_error("ROS 2 Jazzy is not installed.")

    if not (workspace / "install/setup.bash").is_file():

        show_error(
            f"{config['name']} workspace is not built.\n"
            "Please run install.sh first."
        )

    if not script.is_relative_to(workspace):

        show_error("Invalid simulation script path.")

    if not script.is_file():

        show_error("Simulation launch script not found.")

    if not shutil.which("gnome-terminal"):

        show_error("GNOME Terminal is not installed.")

    # Prevent conflicting simulations

    check_running_simulations()

    print(f"Launching {config['name']}")

    subprocess.Popen(
        [
            "gnome-terminal",
            f"--title=RoboPath - {config['name']}",
            "--",
            "bash",
            str(script)
        ],
        cwd=str(workspace)
    )


if __name__ == "__main__":

    main()
