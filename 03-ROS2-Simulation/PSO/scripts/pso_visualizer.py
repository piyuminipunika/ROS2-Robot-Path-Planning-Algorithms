"""Interactive standalone PSO path planning visualizer."""

import sys
import json
import csv
import threading
from pathlib import Path
from datetime import datetime
from queue import Queue, Empty

import numpy as np
import matplotlib.pyplot as plt

from matplotlib.widgets import Button
from matplotlib.colors import ListedColormap
from matplotlib.collections import LineCollection

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0, str(ROOT / "src" / "robopath_pso")
)

from robopath_pso.occupancy_grid import OccupancyGrid
from robopath_pso.pso_algorithm import PSOPlanner


class PSOVisualizer:

    def __init__(self):

        world_file = (
            ROOT / "src"
            / "diff_drive_description"
            / "worlds"
            / "my_world.sdf"
        )

        self.grid = OccupancyGrid(
            world_file,
            resolution=0.1,
            inflation_radius=0.25,
        )

        self.planner = PSOPlanner(
            self.grid,
            num_particles=50,
            max_iterations=150,
            num_waypoints=5,
            seed=42,
        )

        self.start = (0.0, 0.0)
        self.goal = None
        self.path = None

        self.busy = False
        self.results = Queue()

        self.fig = plt.figure(figsize=(15, 9))

        self.fig.canvas.manager.set_window_title(
            "RoboPath Lab - PSO Visualizer V1"
        )

        self.map_ax = self.fig.add_axes(
            [0.06, 0.17, 0.52, 0.74]
        )

        self.fitness_ax = self.fig.add_axes(
            [0.65, 0.61, 0.31, 0.29]
        )

        self.feasible_ax = self.fig.add_axes(
            [0.65, 0.19, 0.31, 0.29]
        )

        self.status_text = self.fig.text(
            0.06, 0.115,
            "Click a free position to select a goal.",
            fontsize=11,
        )

        self.fig.suptitle(
            "RoboPath Lab | Particle Swarm Optimization",
            fontsize=19,
            fontweight="bold",
        )

        self.plan_button = Button(
            self.fig.add_axes(
                [0.10, 0.035, 0.17, 0.05]
            ),
            "Plan Path",
        )

        self.reset_button = Button(
            self.fig.add_axes(
                [0.30, 0.035, 0.17, 0.05]
            ),
            "Reset",
        )

        self.save_button = Button(
            self.fig.add_axes(
                [0.50, 0.035, 0.17, 0.05]
            ),
            "Save Results",
        )

        self.plan_button.on_clicked(self.plan_path)
        self.reset_button.on_clicked(self.reset)
        self.save_button.on_clicked(self.save_results)

        self.fig.canvas.mpl_connect(
            "button_press_event",
            self.on_click,
        )

        self.timer = self.fig.canvas.new_timer(
            interval=100
        )

        self.timer.add_callback(
            self.check_worker
        )

        self.timer.start()

        self.draw_map()
        self.draw_graphs()

    def set_status(self, message):

        self.status_text.set_text(message)
        self.fig.canvas.draw_idle()

    def draw_map(self):

        self.map_ax.clear()

        image = np.zeros_like(
            self.grid.raw_grid
        )

        image[
            self.grid.inflated_grid != 0
        ] = 1

        image[
            self.grid.raw_grid != 0
        ] = 2

        cmap = ListedColormap([
            "white",
            "#bdbdbd",
            "#222222",
        ])

        self.map_ax.imshow(
            image,
            origin="lower",
            extent=(-5, 5, -5, 5),
            cmap=cmap,
            vmin=0,
            vmax=2,
            interpolation="nearest",
        )

        self.map_ax.set_title(
            "PSO Path Planning Environment"
        )

        self.map_ax.set_xlabel("X position (m)")
        self.map_ax.set_ylabel("Y position (m)")

        self.map_ax.set_xlim(-5, 5)
        self.map_ax.set_ylim(-5, 5)

        self.map_ax.set_aspect("equal")

        self.map_ax.grid(
            alpha=0.15
        )

        if self.path is not None:

            candidate_paths = [
                particle.get_path()
                for particle in self.planner.swarm
            ]

            if candidate_paths:

                collection = LineCollection(
                    candidate_paths,
                    colors="#4a90e2",
                    linewidths=0.7,
                    alpha=0.12,
                )

                self.map_ax.add_collection(
                    collection
                )

            self.map_ax.plot(
                self.path[:, 0],
                self.path[:, 1],
                color="#ff8800",
                linewidth=3,
                label="Best feasible PSO path",
                zorder=5,
            )

            self.map_ax.scatter(
                self.path[1:-1, 0],
                self.path[1:-1, 1],
                color="#1565c0",
                s=40,
                zorder=6,
                label="Intermediate waypoints",
            )

        self.map_ax.scatter(
            *self.start,
            color="green",
            s=100,
            label="Start",
            zorder=8,
        )

        if self.goal is not None:

            self.map_ax.scatter(
                *self.goal,
                color="red",
                marker="*",
                s=180,
                label="Goal",
                zorder=8,
            )

        self.map_ax.legend(
            loc="upper left",
            fontsize=8,
        )

        self.fig.canvas.draw_idle()

    def draw_graphs(self):

        self.fitness_ax.clear()
        self.feasible_ax.clear()

        history = (
            self.planner.convergence_history
            if not self.busy
            else []
        )

        if history:

            iterations = [
                h["iteration"]
                for h in history
            ]

            fitness = [
                h["global_best_fitness"]
                for h in history
            ]

            feasible_fitness = [
                np.nan
                if h["best_feasible_fitness"] is None
                else h["best_feasible_fitness"]
                for h in history
            ]

            feasible = [
                h["feasible_particles"]
                for h in history
            ]

            self.fitness_ax.plot(
                iterations,
                fitness,
                color="#ff8800",
                linewidth=2,
                label="Global best",
            )

            self.fitness_ax.plot(
                iterations,
                feasible_fitness,
                color="green",
                linestyle="--",
                label="Best feasible",
            )

            self.fitness_ax.legend(
                fontsize=8
            )

            self.feasible_ax.plot(
                iterations,
                feasible,
                color="green",
                linewidth=2,
            )

            self.feasible_ax.fill_between(
                iterations,
                feasible,
                alpha=0.15,
                color="green",
            )

        self.fitness_ax.set_title(
            "Fitness Convergence"
        )

        self.fitness_ax.set_xlabel("Iteration")
        self.fitness_ax.set_ylabel("Best fitness")

        self.feasible_ax.set_title(
            "Feasible Particles"
        )

        self.feasible_ax.set_xlabel("Iteration")
        self.feasible_ax.set_ylabel("Particles")

        self.feasible_ax.set_ylim(
            0, self.planner.num_particles + 2
        )

        self.fitness_ax.grid(alpha=0.3)
        self.feasible_ax.grid(alpha=0.3)

        self.fig.canvas.draw_idle()

    def on_click(self, event):

        if self.busy:
            return

        if event.inaxes != self.map_ax:
            return

        if event.button != 1:
            return

        if event.xdata is None or event.ydata is None:
            return

        goal = (
            float(event.xdata),
            float(event.ydata),
        )

        if not self.planner.checker.is_point_free(goal):

            self.set_status(
                "Invalid goal: obstacle or boundary."
            )

            return

        self.goal = goal
        self.path = None

        self.planner.reset()

        self.draw_map()
        self.draw_graphs()

        self.set_status(
            f"Goal selected: "
            f"({goal[0]:.2f}, {goal[1]:.2f})"
        )

    def plan_path(self, event):

        if self.busy:
            return

        if self.goal is None:

            self.set_status(
                "Select a goal on the map first."
            )

            return

        self.path = None
        self.busy = True

        self.draw_map()
        self.draw_graphs()

        self.set_status(
            "PSO optimizing... Please wait."
        )

        goal = self.goal

        def worker():

            try:

                path = self.planner.plan(
                    self.start,
                    goal,
                    verbose=True,
                )

                self.results.put(
                    ("success", path)
                )

            except Exception as exc:

                self.results.put(
                    ("error", str(exc))
                )

        threading.Thread(
            target=worker,
            daemon=True,
        ).start()

    def check_worker(self):

        try:

            result_type, result = (
                self.results.get_nowait()
            )

        except Empty:

            return

        self.busy = False

        if result_type == "error":

            self.set_status(
                f"Planning error: {result}"
            )

            return

        self.path = result

        self.draw_map()
        self.draw_graphs()

        if self.path is None:

            self.set_status(
                f"Planning failed: "
                f"{self.planner.status}"
            )

            return

        metrics = self.planner.get_metrics()

        self.set_status(
            f"PATH FOUND | "
            f"Length: {metrics['path_length_m']:.3f} m | "
            f"Fitness: {metrics['fitness']:.4f} | "
            f"Time: "
            f"{metrics['planning_time_ms']/1000:.2f} s | "
            f"Collisions: 0"
        )

    def reset(self, event):

        if self.busy:
            return

        self.goal = None
        self.path = None

        self.planner.reset()

        self.draw_map()
        self.draw_graphs()

        self.set_status(
            "Reset complete. Select a new goal."
        )

    def save_results(self, event):

        if self.busy or self.path is None:

            self.set_status(
                "Complete a successful plan before saving."
            )

            return

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        folder = (
            ROOT / "results"
            / f"pso_run_{timestamp}"
        )

        folder.mkdir(
            parents=True,
            exist_ok=False,
        )

        metrics = self.planner.get_metrics()

        metrics["start"] = list(self.start)
        metrics["goal"] = list(self.goal)

        with open(
            folder / "metrics.json", "w"
        ) as file:

            json.dump(
                metrics,
                file,
                indent=4,
                allow_nan=False,
            )

        np.savetxt(
            folder / "optimized_path.csv",
            self.path,
            delimiter=",",
            header="x_m,y_m",
            comments="",
        )

        history = self.planner.convergence_history

        if history:

            with open(
                folder / "convergence.csv",
                "w",
                newline="",
            ) as file:

                writer = csv.DictWriter(
                    file,
                    fieldnames=history[0].keys(),
                )

                writer.writeheader()
                writer.writerows(history)

        self.fig.savefig(
            folder / "pso_visualization.png",
            dpi=180,
            bbox_inches="tight",
        )

        print("Results saved to:", folder)

        self.set_status(
            f"Results saved: {folder.name}"
        )


if __name__ == "__main__":

    visualizer = PSOVisualizer()

    plt.show()
