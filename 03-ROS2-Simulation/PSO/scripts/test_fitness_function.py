"""Standalone tests for the PSO fitness function."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(ROOT / "src" / "robopath_pso"),
)

from robopath_pso.occupancy_grid import OccupancyGrid
from robopath_pso.fitness_function import FitnessFunction
from robopath_pso.particle import Particle


world_file = (
    ROOT
    / "src"
    / "diff_drive_description"
    / "worlds"
    / "my_world.sdf"
)

grid = OccupancyGrid(
    world_file,
    resolution=0.1,
    inflation_radius=0.25,
)

fitness = FitnessFunction(grid)

paths = {

    "Direct path": [
        [0.0, 0.0],
        [4.0, 0.0],
    ],

    "Safe alternative": [
        [0.0, 0.0],
        [1.0, -1.0],
        [3.0, -1.0],
        [4.0, 0.0],
    ],

    "Long alternative": [
        [0.0, 0.0],
        [1.0, -2.0],
        [4.0, -2.0],
        [4.0, 0.0],
    ],

    "Sharp-turn path": [
        [0.0, 0.0],
        [0.5, -1.0],
        [0.0, -1.5],
        [1.0, -1.5],
    ],

    "Near-obstacle path": [
        [1.0, -0.85],
        [3.0, -0.85],
    ],

    "Far-from-obstacle path": [
        [1.0, -1.5],
        [3.0, -1.5],
    ],

    "Zero-length path": [
        [0.0, 0.0],
        [0.0, 0.0],
    ],
}

results = {}

print("\n========== FITNESS TESTS ==========")

for name, path in paths.items():

    result = fitness.evaluate(path)

    results[name] = result

    print(f"\n{name}")
    print("-" * 35)

    for key, value in result.items():

        if isinstance(value, float):
            print(f"{key}: {value:.4f}")
        else:
            print(f"{key}: {value}")

direct = results["Direct path"]
safe = results["Safe alternative"]
long_path = results["Long alternative"]
sharp = results["Sharp-turn path"]
near = results["Near-obstacle path"]
far = results["Far-from-obstacle path"]
zero = results["Zero-length path"]

assert np.isclose(direct["path_length_m"], 4.0)

print("\n[PASS] Path length calculation")

assert direct["collision_count"] > 0
assert not direct["collision_free"]

print("[PASS] Collision penalty")

assert safe["collision_free"]
assert safe["collision_count"] == 0

print("[PASS] Collision-free path")

assert safe["fitness"] < direct["fitness"]

print("[PASS] Safe path preferred")

assert long_path["collision_free"]
assert long_path["path_length_m"] > safe["path_length_m"]

print("[PASS] Long path detection")

assert sharp["smoothness_cost"] > safe["smoothness_cost"]

print("[PASS] Smoothness penalty")

assert near["collision_free"]
assert far["collision_free"]
assert near["clearance_cost"] > far["clearance_cost"]

print("[PASS] Clearance penalty")

assert np.isclose(zero["path_length_m"], 0.0)
assert np.isclose(zero["smoothness_cost"], 0.0)

print("[PASS] Zero-length path handling")

# Test integration with Particle class.
particle = Particle(
    start=(0.0, 0.0),
    goal=(4.0, 0.0),
    rng=np.random.default_rng(42),
    initialization="guided",
)

particle_result = fitness.evaluate(
    particle.get_path()
)

particle.update_personal_best(
    particle_result["fitness"]
)

assert np.isfinite(particle.fitness)
assert particle.best_fitness == particle.fitness

print("[PASS] Particle integration")

print("\nParticle fitness:", particle.fitness)

print("\n====================================")
print("ALL FITNESS TESTS PASSED")
print("====================================")
