"""Tier 1: the text tables, which are what a reader of this project actually sees.

Every formatter returns a string rather than printing, which is what makes these
assertions possible. The tables are the published result of the project, so the
checks here are about the things a reader would be misled by: a payload quoted
from a run that did not converge, a discrepancy whose sign is wrong, or an
elasticity rendered as a number when the run behind it failed.
"""

from __future__ import annotations

import math

import pytest

from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.report import (
    format_published_comparison,
    format_sensitivity,
    format_solution,
    format_trajectory_summary,
)
from ascent_optimizer.analysis.sensitivity import SensitivityCase, SensitivityResult
from ascent_optimizer.model.reference import FALCON_9_PUBLISHED
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.ascent_problem import AscentSolution, TargetOrbit


def _case(payload_kg: float, converged: bool) -> SensitivityCase:
    return SensitivityCase(
        parameter="drag coefficient",
        factor=1.02,
        payload_mass_kg=payload_kg,
        converged=converged,
        max_constraint_violation=0.0,
        status="Optimization terminated successfully" if converged else "Iteration limit",
    )


def test_the_trajectory_summary_reports_the_optimum(
    reference_solution: AscentSolution, target_orbit: TargetOrbit
) -> None:
    """The summary carries the payload, the verdicts and the optimiser status."""
    text = format_trajectory_summary(reference_solution, target_orbit)
    assert text.splitlines()[0].startswith("| Quantity")
    assert f"{reference_solution.payload_mass_kg:.0f} kg" in text
    assert "Converged" in text
    assert "yes" in text
    assert "Peak dynamic pressure" in text
    assert "Largest constraint violation" in text
    # The direct ascent has no coast, so no coast row is written at all.
    assert "Ballistic coast" not in text


def test_the_published_comparison_reports_the_discrepancy(
    reference_solution: AscentSolution, reference_vehicle: LaunchVehicle
) -> None:
    """The model over-predicts, and the table says so with a sign.

    The liftoff mass and the sea level thrust rows are the reason this table has
    more than two numbers in it: they say how far the inputs are from the
    operator's own figures, which is what stops a payload comparison from being
    read as a verdict on the trajectory alone.
    """
    text = format_published_comparison(
        reference_solution, FALCON_9_PUBLISHED, reference_vehicle
    )
    assert f"{FALCON_9_PUBLISHED.payload_mass_kg:.0f} kg" in text
    assert FALCON_9_PUBLISHED.source in text
    difference = reference_solution.payload_mass_kg - FALCON_9_PUBLISHED.payload_mass_kg
    assert f"{difference:+.0f} kg" in text
    assert difference > 0.0

    liftoff_kg = reference_vehicle.liftoff_mass_kg(reference_solution.payload_mass_kg)
    assert f"{liftoff_kg:.0f} kg" in text
    assert f"{FALCON_9_PUBLISHED.liftoff_mass_kg:.0f} kg" in text
    assert f"{reference_vehicle.stages[0].sea_level_thrust_n / 1e6:.3f} MN" in text


def test_the_full_solution_report_is_the_summary_and_the_budget(
    reference_solution: AscentSolution, target_orbit: TargetOrbit
) -> None:
    """``format_solution`` composes the two tables and invents nothing."""
    budget = delta_v_budget(reference_solution.trace)
    text = format_solution(reference_solution, target_orbit, budget)
    assert format_trajectory_summary(reference_solution, target_orbit) in text
    assert "Closure residual" in text
    assert f"{budget.ideal_m_s:.1f}" in text


def test_a_sensitivity_row_that_did_not_converge_shows_no_elasticity() -> None:
    """An elasticity from a failed run is not a number, and is not rendered as one."""
    usable = SensitivityResult(
        parameter="drag coefficient",
        baseline_payload_kg=25000.0,
        relative_step=0.02,
        low=_case(25100.0, True),
        high=_case(24900.0, True),
    )
    broken = SensitivityResult(
        parameter="dynamic pressure limit",
        baseline_payload_kg=25000.0,
        relative_step=0.02,
        low=_case(24800.0, True),
        high=_case(25200.0, False),
    )
    text = format_sensitivity((usable, broken))
    assert "drag coefficient (2%)" in text
    assert f"{usable.elasticity:+.3f}" in text
    assert "not converged" in text
    assert math.isnan(broken.elasticity)
    assert usable.payload_change_kg == pytest.approx(-200.0)
