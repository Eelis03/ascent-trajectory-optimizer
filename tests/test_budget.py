"""Tier 1: the delta-v budget identity.

The budget terms must sum to the ideal delta-v. This is the strongest internal
consistency check available in this project, because every term is produced by a
different part of the right-hand side and they only agree if the dynamics, the
guidance and the accumulators are all consistent with one another.
"""

from __future__ import annotations

import math
from itertools import pairwise

import numpy as np
import pytest

from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace, simulate
from tests.conftest import REGRESSION_PARAMETERS

# The identity is exact in exact arithmetic, so the residual is pure truncation
# error of the integration scheme. Measured on the regression trajectory it is
# 1.3e-5, 9.4e-7, 6.2e-8 and 4.0e-9 m/s at steps of 1.0, 0.5, 0.25 and 0.125 s,
# a clean fourth order sequence. The bound below is 1e-8 of the ideal delta-v,
# about 9e-5 m/s, which is a hundred times the value measured at the 0.5 s step
# used throughout the project. It is a bound on the discretisation, not a record
# of one machine's rounding.
MAX_RELATIVE_CLOSURE_RESIDUAL = 1e-8


def test_the_budget_terms_sum_to_the_ideal_delta_v(regression_trace: TrajectoryTrace) -> None:
    """Ideal equals delivered plus losses less the rotation credit."""
    budget = delta_v_budget(regression_trace)
    reconstructed = (
        budget.delivered_m_s
        + budget.gravity_loss_m_s
        + budget.drag_loss_m_s
        + budget.steering_loss_m_s
        - budget.rotation_credit_m_s
    )
    assert budget.ideal_m_s == pytest.approx(
        reconstructed, abs=MAX_RELATIVE_CLOSURE_RESIDUAL * budget.ideal_m_s
    )
    assert budget.relative_closure_residual < MAX_RELATIVE_CLOSURE_RESIDUAL


def test_the_closure_residual_falls_at_the_order_of_the_scheme(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """Halving the step reduces the residual by at least a factor of eight.

    Fourth order predicts sixteen. Eight is asserted because the tabulated drag
    coefficient and the standard atmosphere lapse rate are continuous but not
    continuously differentiable, which contributes a lower order term wherever
    the trajectory crosses a table node.
    """
    residuals = []
    for step in (1.0, 0.5, 0.25):
        budget = delta_v_budget(
            simulate(reference_vehicle, REGRESSION_PARAMETERS, physics, step)
        )
        residuals.append(abs(budget.closure_residual_m_s))
    for coarse, fine in pairwise(residuals):
        assert fine < coarse / 8.0


def test_every_loss_term_is_non_negative(regression_trace: TrajectoryTrace) -> None:
    """Losses are losses. None of them can be a gain."""
    budget = delta_v_budget(regression_trace)
    assert budget.gravity_loss_m_s > 0.0
    assert budget.drag_loss_m_s > 0.0
    assert budget.steering_loss_m_s >= 0.0
    assert budget.rotation_credit_m_s > 0.0
    assert budget.ideal_m_s > budget.delivered_m_s


def test_the_cumulative_loss_arrays_never_decrease(regression_trace: TrajectoryTrace) -> None:
    """The accumulators whose rates are provably non-negative never fall.

    The ideal delta-v rate is thrust over mass, the drag rate is drag over mass,
    and the steering rate is one minus a cosine; none can be negative. The
    gravity term is excluded because its rate carries the sine of the relative
    flight path angle, which changes sign when the vehicle noses over below the
    local horizontal near insertion. That is checked separately.
    """
    for series in (
        regression_trace.ideal_delta_v_m_s,
        regression_trace.drag_loss_m_s,
        regression_trace.steering_loss_m_s,
    ):
        assert np.all(np.diff(series) >= -1e-12)


def test_the_gravity_term_reverses_when_the_vehicle_noses_below_the_horizon(
    regression_trace: TrajectoryTrace,
) -> None:
    """A lofted ascent recovers some of its gravity loss on the way back down.

    The gravity term is the integral of ``g sin(gamma)``. When the vehicle passes
    apogee and descends toward the target altitude while still accelerating
    horizontally, ``gamma`` is negative and the term falls. The accumulator is
    still positive over the flight as a whole; only the rate changes sign.
    """
    increments = np.diff(regression_trace.gravity_loss_m_s)
    assert float(increments.min()) < 0.0
    assert float(regression_trace.gravity_loss_m_s[-1]) > 0.0
    descending = regression_trace.radial_velocity_m_s[:-1] < 0.0
    assert bool(descending.any())
    assert float(increments[descending].max()) <= 0.0


def test_switching_drag_off_removes_the_drag_loss(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """With no drag the drag loss is exactly zero and the others survive."""
    from dataclasses import replace

    trace = simulate(
        reference_vehicle, REGRESSION_PARAMETERS, replace(physics, drag_enabled=False), 0.5
    )
    budget = delta_v_budget(trace)
    assert budget.drag_loss_m_s == 0.0
    assert budget.gravity_loss_m_s > 0.0
    assert budget.relative_closure_residual < MAX_RELATIVE_CLOSURE_RESIDUAL


def test_the_gravity_turn_phase_costs_almost_no_steering(
    regression_trace: TrajectoryTrace,
) -> None:
    """Once the kick is over the thrust follows the relative velocity exactly.

    The angle of attack over the gravity turn phase is bounded by the tolerance
    of the fallback in the dynamics, so the steering loss accumulated across that
    phase is limited by floating point rather than by any modelling choice. The
    bound of 1e-6 m/s is far below the 47 m/s the whole ascent spends on
    steering.
    """
    turn = np.flatnonzero(
        regression_trace.phase_index == regression_trace.phase_names.index("gravity turn")
    )
    start, end = int(turn[0]), int(turn[-1]) + 1
    spent = float(
        regression_trace.steering_loss_m_s[end] - regression_trace.steering_loss_m_s[start]
    )
    assert spent < 1e-6
    assert float(np.max(regression_trace.angle_of_attack_rad[start:end])) < 1e-7


def test_the_drag_loss_above_the_tabulated_atmosphere_is_negligible(
    regression_trace: TrajectoryTrace,
) -> None:
    """The exponential extension above 86 km contributes under 0.05 m/s.

    This bounds the error introduced by replacing the diffusive equilibrium part
    of the 1976 standard with an exponential fit. Measured value is 0.004 m/s
    against a total drag loss of 48 m/s.
    """
    high = regression_trace.altitude_m[:-1] >= 86000.0
    increments = np.diff(regression_trace.drag_loss_m_s)
    assert float(increments[high].sum()) < 0.05


def test_a_steeper_ascent_costs_more_gravity_and_less_drag(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """The central trade of an ascent profile, checked in the right direction.

    Turning later and less keeps the vehicle vertical for longer, which raises
    the gravity loss and lowers the drag loss.
    """
    from dataclasses import replace

    steep = replace(REGRESSION_PARAMETERS, pitch_kick_angle_rad=math.radians(1.4))
    shallow = replace(REGRESSION_PARAMETERS, pitch_kick_angle_rad=math.radians(2.2))
    steep_budget = delta_v_budget(simulate(reference_vehicle, steep, physics, 0.5))
    shallow_budget = delta_v_budget(simulate(reference_vehicle, shallow, physics, 0.5))
    assert steep_budget.gravity_loss_m_s > shallow_budget.gravity_loss_m_s
    assert steep_budget.drag_loss_m_s < shallow_budget.drag_loss_m_s
