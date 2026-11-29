"""Particle Swarm Optimization for robot path planning."""

import time
import numpy as np

from .particle import Particle
from .fitness_function import FitnessFunction


class PSOPlanner:

    def __init__(
        self,
        grid,
        num_particles=50,
        max_iterations=150,
        num_waypoints=5,
        inertia_start=0.9,
        inertia_end=0.4,
        cognitive=1.5,
        social=1.5,
        max_velocity=0.5,
        seed=42,
    ):

        self.grid = grid
        self.fitness_function = FitnessFunction(grid)
        self.checker = self.fitness_function.checker

        self.num_particles = num_particles
        self.max_iterations = max_iterations
        self.num_waypoints = num_waypoints

        self.inertia_start = inertia_start
        self.inertia_end = inertia_end

        self.cognitive = cognitive
        self.social = social
        self.max_velocity = max_velocity

        self.seed = seed

        if min(
            num_particles,
            max_iterations,
            num_waypoints,
        ) < 1:
            raise ValueError("Invalid PSO configuration")

        self.reset()

    def reset(self):

        self.rng = np.random.default_rng(self.seed)

        self.swarm = []

        self.global_best_position = None
        self.global_best_fitness = float("inf")

        self.best_feasible_path = None
        self.best_feasible_fitness = float("inf")
        self.best_feasible_metrics = None

        self.convergence_history = []

        self.fitness_evaluations = 0
        self.iterations_completed = 0
        self.first_feasible_iteration = None

        self.planning_time = 0.0
        self.status = "READY"

    def initialize_swarm(self, start, goal):

        guided_count = int(
            self.num_particles * 0.7
        )

        for i in range(self.num_particles):

            method = (
                "guided"
                if i < guided_count
                else "random"
            )

            particle = Particle(
                start=start,
                goal=goal,
                num_waypoints=self.num_waypoints,
                bounds=(-4.5, 4.5),
                rng=self.rng,
                initialization=method,
            )

            self.swarm.append(particle)

    def evaluate_particle(self, particle, iteration):

        path = particle.get_path()

        result = self.fitness_function.evaluate(path)

        fitness = result["fitness"]

        self.fitness_evaluations += 1

        # Update personal best.
        particle.update_personal_best(fitness)

        # Update global best.
        if fitness < self.global_best_fitness:

            self.global_best_fitness = fitness

            self.global_best_position = (
                particle.position.copy()
            )

        # Store the best collision-free solution.
        if result["collision_free"]:

            if self.first_feasible_iteration is None:

                self.first_feasible_iteration = (
                    iteration
                )

            if fitness < self.best_feasible_fitness:

                self.best_feasible_fitness = fitness
                self.best_feasible_path = path.copy()

                self.best_feasible_metrics = (
                    result.copy()
                )

        return result["collision_free"]

    def record_convergence(
        self,
        iteration,
        inertia,
        feasible_particles,
    ):

        self.convergence_history.append({

            "iteration": iteration,

            "global_best_fitness":
                self.global_best_fitness,

            "best_feasible_fitness": (
                self.best_feasible_fitness
                if self.best_feasible_path is not None
                else None
            ),

            "feasible_particles": feasible_particles,

            "inertia_weight": inertia,

            "fitness_evaluations":
                self.fitness_evaluations,

        })

    def plan(self, start, goal, verbose=True):

        self.reset()

        start_time = time.perf_counter()

        start = np.asarray(start, dtype=float)
        goal = np.asarray(goal, dtype=float)

        if not self.checker.is_point_free(start):

            self.status = "INVALID_START"

            self.planning_time = (
                time.perf_counter() - start_time
            )

            return None

        if not self.checker.is_point_free(goal):

            self.status = "INVALID_GOAL"

            self.planning_time = (
                time.perf_counter() - start_time
            )

            return None

        # Handle an already reached goal.
        if np.linalg.norm(goal - start) < 1e-9:

            path = np.vstack((start, goal))

            self.best_feasible_path = path

            self.best_feasible_metrics = (
                self.fitness_function.evaluate(path)
            )

            self.best_feasible_fitness = (
                self.best_feasible_metrics["fitness"]
            )

            self.fitness_evaluations = 1
            self.first_feasible_iteration = 0

            self.status = "PATH_FOUND"

            self.planning_time = (
                time.perf_counter() - start_time
            )

            return path.copy()

        self.status = "OPTIMIZING"

        self.initialize_swarm(start, goal)

        # Evaluate initial swarm.
        feasible_count = 0

        for particle in self.swarm:

            feasible_count += int(
                self.evaluate_particle(particle, 0)
            )

        self.record_convergence(
            0,
            self.inertia_start,
            feasible_count,
        )

        # Main PSO optimization loop.
        for iteration in range(
            1,
            self.max_iterations + 1,
        ):

            progress = (
                (iteration - 1)
                / max(1, self.max_iterations - 1)
            )

            inertia = (
                self.inertia_start
                + progress
                * (
                    self.inertia_end
                    - self.inertia_start
                )
            )

            # Use the same global best for all
            # particles in this iteration.
            global_best = (
                self.global_best_position.copy()
            )

            for particle in self.swarm:

                particle.update_velocity(
                    global_best=global_best,
                    inertia=inertia,
                    cognitive=self.cognitive,
                    social=self.social,
                    max_velocity=self.max_velocity,
                )

                particle.update_position()

            feasible_count = 0

            for particle in self.swarm:

                feasible_count += int(
                    self.evaluate_particle(
                        particle,
                        iteration,
                    )
                )

            self.iterations_completed = iteration

            self.record_convergence(
                iteration,
                inertia,
                feasible_count,
            )

            if verbose and (
                iteration == 1
                or iteration % 10 == 0
                or iteration == self.max_iterations
            ):

                print(
                    f"Iteration {iteration:3d}/"
                    f"{self.max_iterations} | "
                    f"Best: "
                    f"{self.global_best_fitness:.4f} | "
                    f"Feasible: "
                    f"{feasible_count}/"
                    f"{self.num_particles} | "
                    f"Inertia: {inertia:.3f}"
                )

        # Final independent collision validation.
        if (
            self.best_feasible_path is not None
            and self.checker.is_path_free(
                self.best_feasible_path
            )
        ):

            self.status = "PATH_FOUND"

            path = self.best_feasible_path.copy()

        else:

            self.status = "NO_PATH_FOUND"

            path = None

        self.planning_time = (
            time.perf_counter() - start_time
        )

        return path

    def get_metrics(self):

        metrics = {

            "algorithm": "PSO",

            "status": self.status,

            "planning_time_ms":
                self.planning_time * 1000.0,

            "iterations":
                self.iterations_completed,

            "particles": self.num_particles,

            "fitness_evaluations":
                self.fitness_evaluations,

            "first_feasible_iteration":
                self.first_feasible_iteration,

            "random_seed": self.seed,

        }

        if self.best_feasible_metrics is not None:

            metrics.update(
                self.best_feasible_metrics
            )

        return metrics
