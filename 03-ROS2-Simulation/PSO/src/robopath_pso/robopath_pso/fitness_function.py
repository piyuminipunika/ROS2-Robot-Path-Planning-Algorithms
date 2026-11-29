"""Fitness function for PSO robot path planning."""

import numpy as np

from scipy.ndimage import distance_transform_edt

from .collision_checker import CollisionChecker


class FitnessFunction:

    def __init__(
        self,
        grid,
        length_weight=1.0,
        collision_weight=1000.0,
        smoothness_weight=0.3,
        clearance_weight=2.0,
        desired_clearance=0.40,
        sample_interval=0.05,
    ):

        self.grid = grid
        self.checker = CollisionChecker(grid)

        self.length_weight = length_weight
        self.collision_weight = collision_weight
        self.smoothness_weight = smoothness_weight
        self.clearance_weight = clearance_weight

        self.desired_clearance = desired_clearance
        self.sample_interval = sample_interval

        # Precompute approximate obstacle distances.
        self.distance_map = distance_transform_edt(
            grid.raw_grid == 0,
            sampling=grid.resolution,
        )

    def validate_path(self, path):

        path = np.asarray(path, dtype=float)

        if (
            path.ndim != 2
            or path.shape[1] != 2
            or len(path) < 2
        ):
            raise ValueError("Invalid path shape")

        if not np.isfinite(path).all():
            raise ValueError("Path must be finite")

        return path

    def path_length(self, path):

        segments = np.diff(path, axis=0)

        lengths = np.linalg.norm(
            segments,
            axis=1,
        )

        return float(np.sum(lengths))

    def smoothness_cost(self, path):

        segments = np.diff(path, axis=0)

        lengths = np.linalg.norm(
            segments,
            axis=1,
        )

        # Ignore zero-length segments.
        segments = segments[lengths > 1e-9]

        if len(segments) < 2:
            return 0.0

        lengths = np.linalg.norm(
            segments,
            axis=1,
        )

        unit_vectors = (
            segments / lengths[:, None]
        )

        dot_products = np.sum(
            unit_vectors[:-1]
            * unit_vectors[1:],
            axis=1,
        )

        dot_products = np.clip(
            dot_products,
            -1.0,
            1.0,
        )

        angles = np.arccos(dot_products)

        return float(np.sum(angles ** 2))

    def sample_path(self, path):

        samples = [path[0:1]]

        for start, end in zip(
            path[:-1],
            path[1:],
        ):

            length = np.linalg.norm(end - start)

            if length < 1e-9:
                continue

            count = max(
                1,
                int(np.ceil(
                    length / self.sample_interval
                )),
            )

            fractions = np.linspace(
                0.0,
                1.0,
                count + 1,
            )[1:]

            points = (
                start
                + fractions[:, None] * (end - start)
            )

            samples.append(points)

        return np.vstack(samples)

    def clearance_cost(self, path):

        samples = self.sample_path(path)

        cols = np.floor(
            (samples[:, 0] - self.checker.x_min)
            / self.grid.resolution
        ).astype(int)

        rows = np.floor(
            (samples[:, 1] - self.checker.y_min)
            / self.grid.resolution
        ).astype(int)

        height, width = self.distance_map.shape

        valid = (
            (cols >= 0)
            & (cols < width)
            & (rows >= 0)
            & (rows < height)
        )

        distances = np.zeros(len(samples))

        distances[valid] = self.distance_map[
            rows[valid],
            cols[valid],
        ]

        # Conservative correction for cell geometry.
        distances = np.maximum(
            0.0,
            distances
            - np.sqrt(2.0) * self.grid.resolution,
        )

        penalties = np.maximum(
            0.0,
            1.0
            - distances / self.desired_clearance,
        ) ** 2

        return float(np.mean(penalties))

    def evaluate(self, path):

        path = self.validate_path(path)

        length = self.path_length(path)

        collisions = (
            self.checker.path_collision_count(path)
        )

        smoothness = self.smoothness_cost(path)

        clearance = self.clearance_cost(path)

        fitness = (
            self.length_weight * length
            + self.collision_weight * collisions
            + self.smoothness_weight * smoothness
            + self.clearance_weight * clearance
        )

        return {
            "fitness": float(fitness),
            "path_length_m": length,
            "collision_count": collisions,
            "smoothness_cost": smoothness,
            "clearance_cost": clearance,
            "collision_free": collisions == 0,
        }

    def cost(self, path):

        return self.evaluate(path)["fitness"]
