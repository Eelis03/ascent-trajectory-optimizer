"""Loss breakdown, sensitivity study, text reports and figures.

This layer reads traces and solutions and turns them into results a reader can
act on. It is the only layer that formats text or touches matplotlib.
"""

from ascent_optimizer.analysis.budget import DeltaVBudget, delta_v_budget
from ascent_optimizer.analysis.orbit import (
    OsculatingOrbit,
    insertion_orbit,
    osculating_orbit,
)
from ascent_optimizer.analysis.report import (
    format_coast_comparison,
    format_delta_v_budget,
    format_insertion_orbit,
    format_published_comparison,
    format_sensitivity,
    format_solution,
    format_trajectory_summary,
)
from ascent_optimizer.analysis.sensitivity import (
    DEFAULT_WARM_START_NUDGE,
    PERTURBABLE_PARAMETERS,
    SensitivityCase,
    SensitivityResult,
    nudged_warm_start,
    perturb_problem,
    sensitivity_scan,
)

__all__ = [
    "DEFAULT_WARM_START_NUDGE",
    "PERTURBABLE_PARAMETERS",
    "DeltaVBudget",
    "OsculatingOrbit",
    "SensitivityCase",
    "SensitivityResult",
    "delta_v_budget",
    "format_coast_comparison",
    "format_delta_v_budget",
    "format_insertion_orbit",
    "format_published_comparison",
    "format_sensitivity",
    "format_solution",
    "format_trajectory_summary",
    "insertion_orbit",
    "nudged_warm_start",
    "osculating_orbit",
    "perturb_problem",
    "sensitivity_scan",
]
