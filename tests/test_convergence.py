"""Tier 1: step size convergence.

The integration tolerance for this project is 1e-5 relative on the terminal
state. That number is set by the resolution of the data the model is built from,
not by the error the integrator happens to produce: the stage masses are quoted
to the nearest hundred kilogrammes, which is an uncertainty of about 1e-3 in the
answer, so 1e-5 leaves two orders of margin and the discretisation is not the
limiting error anywhere in this project.

The tests below measure whether the chosen step meets that tolerance, and
separately measure the order of convergence.
"""

from __future__ import annotations

from itertools import pairwise

import pytest

from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.integrator import substep_count
from ascent_optimizer.pipeline.trajectory import simulate
from tests.conftest import REGRESSION_PARAMETERS, REGRESSION_TIME_STEP_S

INTEGRATION_TOLERANCE = 1e-5


def test_halving_the_step_moves_the_terminal_state_less_than_the_tolerance(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """The 0.5 s step meets the stated 1e-5 relative integration tolerance.

    Measured at the time of writing: the final radius moves by 1.8 m out of
    6.575e6 m, which is 2.7e-7 relative, and the final relative speed moves by
    0.0042 m/s out of 7451 m/s, which is 5.6e-7 relative. Both are more than an
    order of magnitude inside the tolerance.
    """
    coarse = simulate(
        reference_vehicle, REGRESSION_PARAMETERS, physics, REGRESSION_TIME_STEP_S
    )
    fine = simulate(
        reference_vehicle, REGRESSION_PARAMETERS, physics, 0.5 * REGRESSION_TIME_STEP_S
    )

    radius_change = abs(fine.final_radius_m - coarse.final_radius_m) / coarse.final_radius_m
    speed_change = abs(
        float(fine.relative_speed_m_s[-1]) - float(coarse.relative_speed_m_s[-1])
    ) / float(coarse.relative_speed_m_s[-1])

    assert radius_change < INTEGRATION_TOLERANCE
    assert speed_change < INTEGRATION_TOLERANCE


def test_the_terminal_state_converges_as_the_step_falls(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """Successive halvings move the answer by a shrinking amount.

    A factor of four per halving is asserted rather than the sixteen a fourth
    order scheme would give in isolation, because the tabulated drag coefficient
    and the standard atmosphere lapse rate are continuous but not continuously
    differentiable and contribute a lower order term at each table crossing.
    """
    radii = [
        simulate(reference_vehicle, REGRESSION_PARAMETERS, physics, step).final_radius_m
        for step in (1.0, 0.5, 0.25, 0.125)
    ]
    changes = [abs(a - b) for a, b in pairwise(radii)]
    for coarse, fine in pairwise(changes):
        assert fine < coarse / 4.0


def test_the_budget_is_unchanged_by_halving_the_step(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """Every delta-v budget term is stable to the integration tolerance.

    The tolerance is 1e-5 of the ideal delta-v, that is 0.09 m/s, applied to each
    term. Expressing it against the total rather than against each term is
    deliberate: the steering loss is half a percent of the budget and is itself a
    small difference of two large numbers, so a relative tolerance on it would be
    a statement about cancellation rather than about the integration.
    """
    from ascent_optimizer.analysis.budget import delta_v_budget

    coarse = delta_v_budget(
        simulate(reference_vehicle, REGRESSION_PARAMETERS, physics, REGRESSION_TIME_STEP_S)
    )
    fine = delta_v_budget(
        simulate(reference_vehicle, REGRESSION_PARAMETERS, physics, 0.5 * REGRESSION_TIME_STEP_S)
    )
    bound = INTEGRATION_TOLERANCE * coarse.ideal_m_s
    for coarse_value, fine_value in (
        (coarse.ideal_m_s, fine.ideal_m_s),
        (coarse.delivered_m_s, fine.delivered_m_s),
        (coarse.gravity_loss_m_s, fine.gravity_loss_m_s),
        (coarse.drag_loss_m_s, fine.drag_loss_m_s),
        (coarse.steering_loss_m_s, fine.steering_loss_m_s),
    ):
        assert fine_value == pytest.approx(coarse_value, abs=bound)


def test_phases_are_divided_into_whole_substeps() -> None:
    """A phase always ends exactly on a substep boundary."""
    assert substep_count(10.0, 0.5) == 20
    assert substep_count(10.0, 3.0) == 4
    assert substep_count(0.1, 0.5) == 1
    with pytest.raises(ValueError, match="phase duration"):
        substep_count(0.0, 0.5)
    with pytest.raises(ValueError, match="integration step"):
        substep_count(10.0, 0.0)


def test_phase_boundaries_land_on_recorded_sample_times(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """First stage cut-off is recorded at the exact propellant depletion time."""
    trace = simulate(
        reference_vehicle, REGRESSION_PARAMETERS, physics, REGRESSION_TIME_STEP_S
    )
    cut_off = trace.phase_end_index("gravity turn")
    assert float(trace.time_s[cut_off]) == pytest.approx(
        reference_vehicle.stages[0].burn_time_s, abs=1e-9
    )
