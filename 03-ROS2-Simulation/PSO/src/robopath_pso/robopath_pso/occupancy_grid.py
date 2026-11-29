#!/usr/bin/env python3
"""Generate occupancy grids from the RoboPath Gazebo world."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt


class OccupancyGrid:

    def __init__(self, world_file, resolution=0.1,
                 inflation_radius=0.25):

        self.world_file = Path(world_file)

        self.resolution = resolution
        self.inflation_radius = inflation_radius

        self.x_min = -5.0
        self.x_max = 5.0
        self.y_min = -5.0
        self.y_max = 5.0

        self.width = round(
            (self.x_max - self.x_min) / resolution
        )

        self.height = round(
            (self.y_max - self.y_min) / resolution
        )

        self.raw_grid = np.zeros(
            (self.height, self.width),
            dtype=np.uint8
        )

        self.inflated_grid = np.zeros_like(
            self.raw_grid
        )

        self.obstacles = []

        self.load_obstacles()
        self.generate_grid()

    def load_obstacles(self):
        """Read static collision boxes from the SDF file."""

        tree = ET.parse(self.world_file)
        root = tree.getroot()

        world = root.find("world")

        if world is None:
            raise ValueError("No world found in SDF file")

        for model in world.findall("model"):

            name = model.get("name")

            if name == "ground_plane":
                continue

            if model.findtext("static", "false").strip() != "true":
                raise ValueError(f"Unsupported dynamic model: {name}")

            pose = list(map(float, model.findtext(
                "pose", "0 0 0 0 0 0"
            ).split()))

            if any(abs(v) > 1e-8 for v in pose[3:]):
                raise ValueError(f"Rotated model unsupported: {name}")

            for link in model.findall("link"):

                link_pose = list(map(float, link.findtext(
                    "pose", "0 0 0 0 0 0"
                ).split()))

                if any(abs(v) > 1e-8 for v in link_pose):
                    raise ValueError(f"Nonzero link pose: {name}")

                for collision in link.findall("collision"):

                    collision_pose = list(map(
                        float, collision.findtext(
                            "pose", "0 0 0 0 0 0"
                        ).split()
                    ))

                    if any(abs(v) > 1e-8 for v in collision_pose):
                        raise ValueError(
                            f"Nonzero collision pose: {name}"
                        )

                    size_element = collision.find(
                        "geometry/box/size"
                    )

                    if size_element is None:
                        raise ValueError(
                            f"Unsupported geometry: {name}"
                        )

                    size = list(map(
                        float, size_element.text.split()
                    ))

                    obstacle = {
                        "name": name,
                        "x": pose[0],
                        "y": pose[1],
                        "width": size[0],
                        "length": size[1]
                    }

                    self.obstacles.append(obstacle)

                    print(
                        f"Loaded: {name} | "
                        f"Position: ({pose[0]}, {pose[1]}) | "
                        f"Size: {size[0]} x {size[1]}"
                    )

    def generate_grid(self):
        """Generate raw and inflated occupancy grids."""

        self.raw_grid.fill(0)
        self.inflated_grid.fill(0)

        x = self.x_min + (
            np.arange(self.width) + 0.5
        ) * self.resolution

        y = self.y_min + (
            np.arange(self.height) + 0.5
        ) * self.resolution

        X, Y = np.meshgrid(x, y)

        half_cell = self.resolution / 2.0

        for obstacle in self.obstacles:

            dx = np.maximum(
                np.abs(X - obstacle["x"])
                - obstacle["width"] / 2
                - half_cell,
                0.0
            )

            dy = np.maximum(
                np.abs(Y - obstacle["y"])
                - obstacle["length"] / 2
                - half_cell,
                0.0
            )

            distance = np.hypot(dx, dy)

            self.raw_grid[distance <= 1e-9] = 100

            self.inflated_grid[
                distance <= self.inflation_radius + 1e-9
            ] = 100

        print("\nOccupancy grid generated successfully.")

    def world_to_grid(self, x, y):
        """Convert world coordinates to (row, column)."""

        if not (
            self.x_min <= x < self.x_max
            and self.y_min <= y < self.y_max
        ):
            raise ValueError("Position outside map")

        col = math.floor(
            (x - self.x_min) / self.resolution
        )

        row = math.floor(
            (y - self.y_min) / self.resolution
        )

        return row, col

    def grid_to_world(self, row, col):
        """Convert grid indices to world cell centers."""

        if not (
            0 <= row < self.height
            and 0 <= col < self.width
        ):
            raise ValueError("Invalid grid cell")

        x = self.x_min + (
            col + 0.5
        ) * self.resolution

        y = self.y_min + (
            row + 0.5
        ) * self.resolution

        return x, y

    def is_free(self, row, col):
        """Check whether a cell is safe for planning."""

        if not (
            0 <= row < self.height
            and 0 <= col < self.width
        ):
            return False

        return self.inflated_grid[row, col] == 0

    def print_statistics(self):

        total = self.width * self.height

        raw_occupied = np.count_nonzero(
            self.raw_grid == 100
        )

        inflated_occupied = np.count_nonzero(
            self.inflated_grid == 100
        )

        free = total - inflated_occupied

        print("\n========== MAP STATISTICS ==========")
        print(f"Resolution: {self.resolution} m")
        print(f"Grid width: {self.width}")
        print(f"Grid height: {self.height}")
        print(f"Total cells: {total}")
        print(f"Collision boxes: {len(self.obstacles)}")
        print(f"Raw occupied cells: {raw_occupied}")
        print(f"Inflated occupied cells: {inflated_occupied}")
        print(f"Free cells: {free}")
        print(f"Free space: {100 * free / total:.2f}%")
        print(f"Inflation radius: {self.inflation_radius} m")
        print("====================================")

    def save_maps(self, output_directory):

        output_directory = Path(output_directory)

        output_directory.mkdir(
            parents=True, exist_ok=True
        )

        np.save(
            output_directory / "raw_grid.npy",
            self.raw_grid
        )

        np.save(
            output_directory / "inflated_grid.npy",
            self.inflated_grid
        )

        print(f"\nMaps saved to: {output_directory}")

    def visualize(self, output_directory):

        fig, axes = plt.subplots(
            1, 2, figsize=(13, 6)
        )

        extent = [
            self.x_min,
            self.x_max,
            self.y_min,
            self.y_max
        ]

        grids = [
            self.raw_grid,
            self.inflated_grid
        ]

        titles = [
            "Raw Occupancy Grid",
            "Inflated Occupancy Grid"
        ]

        for ax, grid, title in zip(axes, grids, titles):

            ax.imshow(
                grid,
                origin="lower",
                extent=extent,
                cmap="gray_r",
                vmin=0,
                vmax=100,
                interpolation="nearest"
            )

            ax.scatter(
                0, 0,
                color="blue",
                s=60,
                label="Robot Start"
            )

            ax.set_title(title)
            ax.set_xlabel("X Position (m)")
            ax.set_ylabel("Y Position (m)")
            ax.set_aspect("equal")
            ax.set_xticks(np.arange(-5, 6, 1))
            ax.set_yticks(np.arange(-5, 6, 1))
            ax.grid(alpha=0.2)
            ax.legend(loc="upper right")

        fig.suptitle(
            "RoboPath Lab - A* Occupancy Grid",
            fontsize=16
        )

        plt.tight_layout()

        fig.savefig(
            Path(output_directory) / "occupancy_grid.png",
            dpi=200
        )

        plt.show()


def main():

    workspace = Path(__file__).resolve().parents[3]

    world_file = (
        workspace
        / "src"
        / "diff_drive_description"
        / "worlds"
        / "my_world.sdf"
    )

    output_directory = workspace / "maps"

    grid = OccupancyGrid(world_file)

    grid.print_statistics()

    row, col = grid.world_to_grid(0.0, 0.0)

    print(f"\nRobot start cell: ({row}, {col})")
    print(f"Start position is free: {grid.is_free(row, col)}")

    grid.save_maps(output_directory)
    grid.visualize(output_directory)


if __name__ == "__main__":
    main()
