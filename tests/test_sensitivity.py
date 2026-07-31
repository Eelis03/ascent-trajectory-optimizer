"""Tier 1: the sensitivity machinery, exercised without a full scan.

The scan itself costs a solve per perturbed case, so it is covered by the
integration test that runs ``examples/04_sensitivity.py``. What is tested here is
the machinery around it: that a perturbation changes the thing it claims to
change and nothing else, that the elasticity is the central difference it says it
is, and that a run which did not converge is excluded rather than averaged in.
"""

from __future__ import annotations

import math

import pytest

from ascent_optimizer.analysis.sensitivity import (
    DEFAULT_WARM_START_NUDGE,
    PERTURBABLE_PARAMETERS,
    SensitivityCase,
    SensitivityResult,
    nudged_warm_start,
    perturb_problem,
    sensitivity_scan,
)
from ascent_optimizer.pipeline.ascent_problem import AscentProblem, AscentSolution


def make_case(payload: float, converged: bool = True) -> SensitivityCase:
    """Build a sensitivity case with the given payload and convergence flag."""
    return SensitivityCase(
        parameter="test",
        factor=1.0,
        payload_mass_kg=payload,
        converged=converged,
        max_constraint_violation=0.0,
        status="Optimization terminated successfully",
    )


def test_every_named_parameter_can_be_perturbed(reference_problem: AscentProblem) -> None:
    """No entry in the published list is missing an implementation."""
    for parameter in PERTURBABLE_PARAMETERS:
        perturbed = perturb_problem(reference_problem, parameter, 1.05)
        assert perturbed is not reference_problem


def test_an_unknown_parameter_is_rejected(reference_problem: AscentProblem) -> None:
    """A misspelled parameter fails loudly rather than silently doing nothing."""
    with pytest.raises(ValueError, match="unknown parameter"):
        perturb_problem(reference_problem, "third stage thrust", 1.05)


@pytest.mark.parametrize(
    ("parameter", "reader"),
    [
        (
            "first stage vacuum specific impulse",
            lambda p: p.vehicle.stages[0].vacuum_specific_impulse_s,
        ),
        (
            "second stage vacuum specific impulse",
            lambda p: p.vehicle.stages[1].vacuum_specific_impulse_s,
        ),
        ("first stage dry mass", lambda p: p.vehicle.stages[0].dry_mass_kg),
        ("second stage dry mass", lambda p: p.vehicle.stages[1].dry_mass_kg),
        ("drag coefficient", lambda p: p.drag_scale),
        ("dynamic pressure limit", lambda p: p.constraints.max_dynamic_pressure_pa),
    ],
)
def test_a_perturbation_scales_exactly_the_named_quantity(
    reference_problem: AscentProblem,
    parameter: str,
    reader: object,
) -> None:
    """The named quantity is multiplied and the unperturbed problem is untouched."""
    read = reader  # type: ignore[assignment]
    before = read(reference_problem)  # type: ignore[operator]
    perturbed = perturb_problem(reference_problem, parameter, 1.10)
    assert read(perturbed) == pytest.approx(1.10 * before)  # type: ignore[operator]
    assert read(reference_problem) == pytest.approx(before)  # type: ignore[operator]


def test_a_perturbed_problem_does_not_share_the_trajectory_cache(
    reference_problem: AscentProblem,
) -> None:
    """A perturbed copy must not return the unperturbed vehicle's trajectory."""
    guess = (1.2, 0.9, 0.47, -1.4, 1.0, 1.0)
    original = reference_problem.trace(guess)
    perturbed = perturb_problem(reference_problem, "first stage dry mass", 1.20)
    assert perturbed.trace(guess).final_mass_kg != original.final_mass_kg


def test_the_elasticity_is_the_central_difference_it_claims_to_be() -> None:
    """The elasticity matches the logarithmic central difference formula."""
    result = SensitivityResult(
        parameter="test",
        baseline_payload_kg=25000.0,
        relative_step=0.02,
        low=make_case(24000.0),
        high=make_case(26000.0),
    )
    expected = (math.log(26000.0) - math.log(24000.0)) / (math.log(1.02) - math.log(0.98))
    assert result.usable
    assert result.elasticity == pytest.approx(expected)
    assert result.payload_change_kg == pytest.approx(2000.0)


def test_a_case_that_did_not_converge_gives_no_elasticity() -> None:
    """Non-convergence is reported as such, not folded into a number."""
    result = SensitivityResult(
        parameter="test",
        baseline_payload_kg=25000.0,
        relative_step=0.02,
        low=make_case(24000.0, converged=False),
        high=make_case(26000.0),
    )
    assert not result.usable
    assert math.isnan(result.elasticity)


def test_the_warm_start_nudge_raises_only_the_payload() -> None:
    """The nudge moves the payload entry and leaves the rest of the vector alone."""
    vector = (1.2, 0.9, 0.47, -1.4, 1.0, 1.25)
    nudged = nudged_warm_start(vector, DEFAULT_WARM_START_NUDGE)
    assert nudged[:5] == vector[:5]
    assert nudged[5] == pytest.approx(1.25 * (1.0 + DEFAULT_WARM_START_NUDGE))
    assert nudged_warm_start(vector, 0.0) == vector


def test_an_invalid_scan_configuration_is_rejected(
    reference_problem: AscentProblem, reference_solution: AscentSolution
) -> None:
    """The scan refuses a perturbation outside the open unit interval."""
    with pytest.raises(ValueError, match="relative step"):
        sensitivity_scan(reference_problem, reference_solution, relative_step=0.0)
    with pytest.raises(ValueError, match="relative step"):
        sensitivity_scan(reference_problem, reference_solution, relative_step=1.5)
    with pytest.raises(ValueError, match="warm start nudge"):
        sensitivity_scan(reference_problem, reference_solution, warm_start_nudge=-0.1)


def test_a_single_parameter_scan_produces_a_usable_elasticity(
    reference_problem: AscentProblem, reference_solution: AscentSolution
) -> None:
    """One parameter, both directions, both converged, sign as expected.

    Second stage specific impulse is chosen because it is the parameter the
    payload responds to most strongly, so the sign is unambiguous even at the
    coarse settings used to keep the test inside its time budget.
    """
    results = sensitivity_scan(
        reference_problem,
        reference_solution,
        parameters=("second stage vacuum specific impulse",),
        relative_step=0.02,
    )
    assert len(results) == 1
    result = results[0]
    assert result.usable, (result.low.status, result.high.status)
    assert result.high.payload_mass_kg > result.low.payload_mass_kg
    assert result.elasticity > 1.0
