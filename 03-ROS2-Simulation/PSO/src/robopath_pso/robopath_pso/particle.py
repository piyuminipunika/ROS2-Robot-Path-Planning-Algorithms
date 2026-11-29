"""Particle representation for PSO robot path planning."""

import numpy as np


class Particle:

    def __init__(
        self,
        start,
        goal,
        num_waypoints=5,
        bounds=(-4.5, 4.5),
        rng=None,
        initialization="random",
    ):
        self.start = np.asarray(start, dtype=float)
        self.goal = np.asarray(goal, dtype=float)

        if self.start.shape != (2,) or self.goal.shape != (2,):
            raise ValueError("Start and goal must contain two coordinates")

        if not np.all(np.isfinite([self.start, self.goal])):
            raise ValueError("Start and goal must be finite")

        self.num_waypoints = int(num_waypoints)

        if self.num_waypoints < 1:
            raise ValueError("At least one waypoint is required")

        self.dimensions = self.num_waypoints * 2

        self.lower_bound = float(bounds[0])
        self.upper_bound = float(bounds[1])

        if not np.isfinite([self.lower_bound, self.upper_bound]).all():
            raise ValueError("Bounds must be finite")

        if self.lower_bound >= self.upper_bound:
            raise ValueError("Invalid particle bounds")

        self.rng = (
            rng if rng is not None
            else np.random.default_rng()
        )

        # Initialize particle coordinates.
        if initialization == "random":

            self.position = self.rng.uniform(
                self.lower_bound,
                self.upper_bound,
                self.dimensions,
            )

        elif initialization == "guided":

            fractions = np.linspace(
                0.0,
                1.0,
                self.num_waypoints + 2,
            )[1:-1]

            waypoints = (
                self.start
                + fractions[:, None] * (self.goal - self.start)
            )

            noise = self.rng.normal(
                0.0,
                1.0,
                size=waypoints.shape,
            )

            self.position = np.clip(
                (waypoints + noise).flatten(),
                self.lower_bound,
                self.upper_bound,
            )

        else:
            raise ValueError("Unknown initialization method")

        # Initial search-space velocity.
        self.velocity = self.rng.uniform(
            -0.5,
            0.5,
            self.dimensions,
        )

        # Current and personal-best fitness.
        self.fitness = float("inf")
        self.best_position = self.position.copy()
        self.best_fitness = float("inf")

    def get_waypoints(self):
        """Return intermediate waypoint coordinates."""

        return self.position.reshape(
            self.num_waypoints, 2
        ).copy()

    def get_path(self):
        """Return complete path including start and goal."""

        return np.vstack((
            self.start,
            self.get_waypoints(),
            self.goal,
        ))

    def path_length(self):
        """Calculate total Euclidean path length."""

        path = self.get_path()

        segments = np.diff(path, axis=0)

        distances = np.linalg.norm(
            segments,
            axis=1,
        )

        return float(np.sum(distances))

    def update_personal_best(self, fitness):
        """Update personal best when fitness improves."""

        self.fitness = float(fitness)

        if self.fitness < self.best_fitness:

            self.best_fitness = self.fitness
            self.best_position = self.position.copy()

            return True

        return False

    def update_velocity(
        self,
        global_best,
        inertia=0.7,
        cognitive=1.5,
        social=1.5,
        max_velocity=0.5,
    ):
        """Apply the PSO velocity update equation."""

        global_best = np.asarray(global_best, dtype=float)

        if global_best.shape != self.position.shape:
            raise ValueError("Invalid global-best dimensions")

        if not np.isfinite(global_best).all():
            raise ValueError("Global best must be finite")

        if not np.isfinite(max_velocity) or max_velocity <= 0:
            raise ValueError("Invalid maximum velocity")

        r1 = self.rng.random(self.dimensions)
        r2 = self.rng.random(self.dimensions)

        inertia_term = inertia * self.velocity

        cognitive_term = (
            cognitive
            * r1
            * (self.best_position - self.position)
        )

        social_term = (
            social
            * r2
            * (global_best - self.position)
        )

        self.velocity = (
            inertia_term
            + cognitive_term
            + social_term
        )

        self.velocity = np.clip(
            self.velocity,
            -max_velocity,
            max_velocity,
        )

    def update_position(self):
        """Update coordinates and enforce search bounds."""

        proposed = self.position + self.velocity

        outside = (
            (proposed < self.lower_bound)
            | (proposed > self.upper_bound)
        )

        self.position = np.clip(
            proposed,
            self.lower_bound,
            self.upper_bound,
        )

        # Stop outward motion at the search boundary.
        self.velocity[outside] = 0.0
