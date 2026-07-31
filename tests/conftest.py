"""Shared fixtures.

The maximum payload solve costs about fifteen seconds, so it runs once for the
whole session and every test that needs an optimised ascent reads the same
result.
"""

from __future__ import annotations

import math
from typing import Final

import pytest

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.ascent_problem import (
    AscentProblem,
    AscentSolution,
    TargetOrbit,
    solve_max_payload,
)
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.phases import AscentParameters
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace, simulate

# The configuration the regression baselines were recorded with. Changing any of
# it invalidates every pinned number in tests/test_regression.py.
REGRESSION_TIME_STEP_S: Final[float] = 0.5
REGRESSION_ALTITUDE_M: Final[float] = 200_000.0
REGRESSION_INCLINATION_DEG: Final[float] = 28.5

REGRESSION_PARAMETERS: Final[AscentParameters] = AscentParameters(
    pitch_kick_time_s=12.0,
    pitch_kick_angle_rad=math.radians(1.8),
    pitch_kick_duration_s=8.0,
    tangent_intercept=0.50,
    tangent_slope_per_s=-1.3e-3,
    second_stage_burn_time_s=FALCON_9_BLOCK_5.stages[1].burn_time_s,
    payload_mass_kg=25000.0,
)


@pytest.fixture(scope="session")
def reference_vehicle() -> LaunchVehicle:
    """The Falcon 9 Block 5 built from published specifications."""
    return FALCON_9_BLOCK_5


@pytest.fixture(scope="session")
def target_orbit() -> TargetOrbit:
    """A 200 km circular orbit at 28.5 degrees inclination."""
    return TargetOrbit(
        altitude_m=REGRESSION_ALTITUDE_M,
        inclination_rad=math.radians(REGRESSION_INCLINATION_DEG),
    )


@pytest.fixture(scope="session")
def physics(reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit) -> PhysicsOptions:
    """The full force model for the reference vehicle and target orbit."""
    return PhysicsOptions(
        rotation_rate_rad_s=target_orbit.planar_rotation_rate_rad_s,
        reference_area_m2=reference_vehicle.reference_area_m2,
    )


@pytest.fixture(scope="session")
def reference_problem(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> AscentProblem:
    """The maximum payload problem for the reference vehicle."""
    return AscentProblem(
        vehicle=reference_vehicle,
        target=target_orbit,
        time_step_s=REGRESSION_TIME_STEP_S,
    )


@pytest.fixture(scope="session")
def reference_solution(reference_problem: AscentProblem) -> AscentSolution:
    """One converged maximum payload solve, shared by every test that needs it."""
    return solve_max_payload(
        reference_problem,
        coarse=NelderMeadOptimizer(max_iterations=600),
        refine=SlsqpOptimizer(max_iterations=100),
    )


@pytest.fixture(scope="session")
def regression_trace(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> TrajectoryTrace:
    """The fixed-parameter trajectory the regression baselines were recorded from."""
    return simulate(
        reference_vehicle, REGRESSION_PARAMETERS, physics, REGRESSION_TIME_STEP_S
    )
