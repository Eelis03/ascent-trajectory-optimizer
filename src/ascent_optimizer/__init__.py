"""Gravity turn ascent profile optimization with a staged delta-v budget model.

The package is arranged in four library layers plus the example scripts.

``ascent_optimizer.model``
    Atmosphere, aerodynamics, gravity and the vehicle, as pure functions and
    immutable records.
``ascent_optimizer.algorithm``
    Guidance laws and optimiser wrappers, each behind a Protocol.
``ascent_optimizer.pipeline``
    Trajectory integration and the maximum payload solve, producing a structured
    trace.
``ascent_optimizer.analysis``
    Delta-v budget, insertion orbit, sensitivity study, text reports and
    figures. The figures module is not re-exported here so that importing the
    package does not import matplotlib.
"""

from ascent_optimizer.analysis import (
    DeltaVBudget,
    OsculatingOrbit,
    SensitivityResult,
    delta_v_budget,
    format_delta_v_budget,
    format_insertion_orbit,
    format_solution,
    insertion_orbit,
    sensitivity_scan,
)
from ascent_optimizer.model import (
    FALCON_9_BLOCK_5,
    FALCON_9_PUBLISHED,
    LaunchVehicle,
    Stage,
    atmosphere_sample,
)
from ascent_optimizer.pipeline import (
    AscentConstraints,
    AscentParameters,
    AscentProblem,
    AscentSolution,
    TargetOrbit,
    TrajectoryTrace,
    simulate,
    solve_max_payload,
)

__all__ = [
    "FALCON_9_BLOCK_5",
    "FALCON_9_PUBLISHED",
    "AscentConstraints",
    "AscentParameters",
    "AscentProblem",
    "AscentSolution",
    "DeltaVBudget",
    "LaunchVehicle",
    "OsculatingOrbit",
    "SensitivityResult",
    "Stage",
    "TargetOrbit",
    "TrajectoryTrace",
    "__version__",
    "atmosphere_sample",
    "delta_v_budget",
    "format_delta_v_budget",
    "format_insertion_orbit",
    "format_solution",
    "insertion_orbit",
    "sensitivity_scan",
    "simulate",
    "solve_max_payload",
]

__version__ = "0.1.0"
