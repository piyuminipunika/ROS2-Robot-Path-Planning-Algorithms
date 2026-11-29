"""Standalone tests for the PSO particle class."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(ROOT / "src" / "robopath_pso"),
)

from robopath_pso.particle import Particle


rng = np.random.default_rng(42)

particle = Particle(
    start=(0.0, 0.0),
    goal=(4.0, 0.0),
    num_waypoints=5,
    rng=rng,
    initialization="guided",
)

print("\n========== PARTICLE TEST ==========")

print("Dimensions:", particle.dimensions)

print("\nPosition vector:")
print(particle.position)

print("\nVelocity vector:")
print(particle.velocity)

print("\nIntermediate waypoints:")
print(particle.get_waypoints())

print("\nComplete path:")
print(particle.get_path())

print(
    "\nInitial path length:",
    round(particle.path_length(), 3),
    "m",
)

assert particle.position.shape == (10,)
assert particle.velocity.shape == (10,)
assert particle.get_waypoints().shape == (5, 2)
assert particle.get_path().shape == (7, 2)

assert np.allclose(
    particle.get_path()[0], [0.0, 0.0]
)

assert np.allclose(
    particle.get_path()[-1], [4.0, 0.0]
)

print("\n[PASS] Particle representation")

# Test personal-best updates.
assert particle.update_personal_best(10.0)
assert particle.best_fitness == 10.0

assert particle.update_personal_best(8.0)
assert particle.best_fitness == 8.0

assert not particle.update_personal_best(12.0)
assert particle.best_fitness == 8.0

print("[PASS] Personal best update")

# Test PSO velocity update.
global_best = np.zeros(particle.dimensions)

particle.update_velocity(
    global_best=global_best,
    inertia=0.7,
    cognitive=1.5,
    social=1.5,
    max_velocity=0.5,
)

assert np.all(np.abs(particle.velocity) <= 0.5)

print("[PASS] Velocity update")

# Test position update.
old_position = particle.position.copy()
particle.update_position()

assert not np.allclose(
    old_position, particle.position
)

assert np.all(particle.position >= -4.5)
assert np.all(particle.position <= 4.5)

print("[PASS] Position update")

# Test boundary enforcement.
particle.position[:] = 4.4
particle.velocity[:] = 0.5

particle.update_position()

assert np.allclose(particle.position, 4.5)
assert np.allclose(particle.velocity, 0.0)

print("[PASS] Boundary enforcement")

# Test reproducibility.
p1 = Particle(
    (0, 0), (4, 0),
    rng=np.random.default_rng(42),
)

p2 = Particle(
    (0, 0), (4, 0),
    rng=np.random.default_rng(42),
)

assert np.array_equal(p1.position, p2.position)
assert np.array_equal(p1.velocity, p2.velocity)

print("[PASS] Random seed reproducibility")

print("\n===================================")
print("ALL PARTICLE TESTS PASSED")
print("===================================")
