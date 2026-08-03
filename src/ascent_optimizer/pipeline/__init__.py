"""Trajectory integration and optimisation runs.

This layer turns a vehicle, a guidance parameterisation and a target orbit into a
structured trace or a solved ascent. It does not format text and it does not
draw figures.
"""

from ascent_optimizer.pipeline.ascent_problem import (
    BOUNDS,
    COAST_BOUNDS,
    COAST_PARAMETER_NAMES,
    DEFAULT_COAST_INITIAL_GUESS,
    DEFAULT_INITIAL_GUESS,
    PARAMETER_NAMES,
    AscentConstraints,
    AscentProblem,
    AscentSolution,
    ConstraintReport,
    TargetOrbit,
    solve_max_payload,
)
from ascent_optimizer.pipeline.dynamics import PhysicsOptions, derivative
from ascent_optimizer.pipeline.integrator import rk4_step, substep_count
from ascent_optimizer.pipeline.phases import AscentParameters, Phase, build_phases
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace, simulate, simulate_phases

__all__ = [
    "BOUNDS",
    "COAST_BOUNDS",
    "COAST_PARAMETER_NAMES",
    "DEFAULT_COAST_INITIAL_GUESS",
    "DEFAULT_INITIAL_GUESS",
    "PARAMETER_NAMES",
    "AscentConstraints",
    "AscentParameters",
    "AscentProblem",
    "AscentSolution",
    "ConstraintReport",
    "Phase",
    "PhysicsOptions",
    "TargetOrbit",
    "TrajectoryTrace",
    "build_phases",
    "derivative",
    "rk4_step",
    "simulate",
    "simulate_phases",
    "solve_max_payload",
    "substep_count",
]
