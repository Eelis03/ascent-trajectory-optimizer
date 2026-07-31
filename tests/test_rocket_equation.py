"""Tier 1: the rocket equation, which is the fundamental check on the integrator.

With no gravity, no drag, no rotation and the thrust held along the velocity
vector, the equations of motion reduce to the Tsiolkovsky rocket equation. If the
integrator does not reproduce it, nothing else in this project means anything.
"""

from __future__ import annotations

import math
from itertools import pairwise

import pytest

from ascent_optimizer.algorithm.guidance import VerticalRise
from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.model.constants import STANDARD_GRAVITY_M_S2
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.phases import Phase
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace, simulate_phases

PAYLOAD_KG = 25000.0


def vacuum_options(vehicle: LaunchVehicle) -> PhysicsOptions:
    """Force model with gravity, drag, atmosphere and rotation all switched off."""
    return PhysicsOptions(
        rotation_rate_rad_s=0.0,
        reference_area_m2=vehicle.reference_area_m2,
        gravity_enabled=False,
        drag_enabled=False,
        vacuum_ambient=True,
    )


def straight_line_phases(vehicle: LaunchVehicle) -> tuple[Phase, ...]:
    """Both burns with the thrust held along the local vertical.

    Starting from rest with no gravity, the velocity is radial for the whole
    flight, so the thrust is always along the velocity and the steering loss is
    identically zero. The fairing jettison is kept because it exercises the
    discrete mass drop, which the rocket equation has to account for as a
    separate mass ratio.
    """
    first, second = vehicle.stages
    ignition = first.burn_time_s + vehicle.stage_separation_coast_s
    fairing_offset = vehicle.fairing_jettison_time_s - ignition
    return (
        Phase("first stage burn", first.burn_time_s, first, VerticalRise(), first.dry_mass_kg),
        Phase("staging coast", vehicle.stage_separation_coast_s, None, VerticalRise(), 0.0),
        Phase(
            "second stage to fairing jettison",
            fairing_offset,
            second,
            VerticalRise(),
            vehicle.fairing_mass_kg,
        ),
        Phase(
            "second stage to burnout",
            second.burn_time_s - fairing_offset,
            second,
            VerticalRise(),
            0.0,
        ),
    )


def tsiolkovsky_delta_v(vehicle: LaunchVehicle, payload_mass_kg: float) -> float:
    """The rocket equation total for this vehicle, computed independently."""
    first, second = vehicle.stages
    ignition = first.burn_time_s + vehicle.stage_separation_coast_s
    fairing_offset = vehicle.fairing_jettison_time_s - ignition

    liftoff = vehicle.liftoff_mass_kg(payload_mass_kg)
    after_first_burn = liftoff - first.propellant_mass_kg
    after_separation = after_first_burn - first.dry_mass_kg
    at_jettison = after_separation - second.mass_flow_kg_s * fairing_offset
    after_jettison = at_jettison - vehicle.fairing_mass_kg
    remaining = second.propellant_mass_kg - second.mass_flow_kg_s * fairing_offset
    burnout = after_jettison - remaining

    return STANDARD_GRAVITY_M_S2 * (
        first.vacuum_specific_impulse_s * math.log(liftoff / after_first_burn)
        + second.vacuum_specific_impulse_s * math.log(after_separation / at_jettison)
        + second.vacuum_specific_impulse_s * math.log(after_jettison / burnout)
    )


def fly(vehicle: LaunchVehicle, time_step_s: float) -> TrajectoryTrace:
    """Integrate the straight line ascent at a given step."""
    return simulate_phases(
        straight_line_phases(vehicle),
        vehicle.liftoff_mass_kg(PAYLOAD_KG),
        vacuum_options(vehicle),
        time_step_s,
    )


def test_ideal_delta_v_reproduces_the_rocket_equation(reference_vehicle: LaunchVehicle) -> None:
    """The integrated thrust acceleration equals the Tsiolkovsky value.

    Tolerance. The scheme is fourth order, so the error is ``C dt^4``. Running
    this case at 1.0, 0.5 and 0.25 s gives errors of 5.6e-7, 3.6e-8 and 2.1e-9
    m/s, which fit ``C = 5.8e-7`` m/s per fourth power of a second and confirm
    the order. At the 0.5 s step used here that predicts 3.6e-8 m/s. The
    tolerance is set at 1e-6 m/s, about thirty times the predicted truncation
    error, so it bounds the discretisation rather than recording one machine's
    rounding. It is 1.1e-10 of the value being compared.
    """
    trace = fly(reference_vehicle, 0.5)
    expected = tsiolkovsky_delta_v(reference_vehicle, PAYLOAD_KG)
    assert float(trace.ideal_delta_v_m_s[-1]) == pytest.approx(expected, abs=1e-6)


def test_delivered_delta_v_equals_the_rocket_equation(reference_vehicle: LaunchVehicle) -> None:
    """With no losses of any kind, every metre per second reaches the vehicle.

    The tolerance is the one derived in
    :func:`test_ideal_delta_v_reproduces_the_rocket_equation`.
    """
    trace = fly(reference_vehicle, 0.5)
    expected = tsiolkovsky_delta_v(reference_vehicle, PAYLOAD_KG)
    budget = delta_v_budget(trace)
    assert budget.delivered_m_s == pytest.approx(expected, abs=1e-6)
    assert budget.gravity_loss_m_s == 0.0
    assert budget.drag_loss_m_s == 0.0
    assert budget.rotation_credit_m_s == 0.0
    assert budget.steering_loss_m_s == pytest.approx(0.0, abs=1e-9)


def test_the_rocket_equation_error_falls_at_fourth_order(
    reference_vehicle: LaunchVehicle,
) -> None:
    """Halving the step reduces the error by at least a factor of eight.

    Fourth order predicts sixteen. Eight is asserted so the test measures the
    order rather than the exact constant, which depends on where the phase
    boundaries fall relative to the substeps.
    """
    expected = tsiolkovsky_delta_v(reference_vehicle, PAYLOAD_KG)
    errors = [
        abs(float(fly(reference_vehicle, step).ideal_delta_v_m_s[-1]) - expected)
        for step in (1.0, 0.5, 0.25)
    ]
    for coarse, fine in pairwise(errors):
        assert fine < coarse / 8.0


def test_mass_decreases_monotonically_and_stays_above_the_dry_mass(
    regression_trace: TrajectoryTrace, reference_vehicle: LaunchVehicle
) -> None:
    """Mass never rises and never drops below the final dry configuration."""
    masses = regression_trace.mass_kg
    for earlier, later in pairwise(masses):
        assert later <= earlier

    payload = 25000.0
    floor = payload + reference_vehicle.stages[1].dry_mass_kg
    assert float(masses.min()) >= floor - 1e-6
    assert float(masses[0]) == pytest.approx(reference_vehicle.liftoff_mass_kg(payload))
    assert float(masses[-1]) == pytest.approx(floor, abs=1e-6)


def test_propellant_consumed_equals_mass_flow_times_burn_time(
    regression_trace: TrajectoryTrace, reference_vehicle: LaunchVehicle
) -> None:
    """The mass lost across the first stage burn is its propellant load."""
    cut_off = regression_trace.phase_end_index("gravity turn")
    liftoff = float(regression_trace.mass_kg[0])
    at_cut_off = float(regression_trace.mass_kg[cut_off])
    first = reference_vehicle.stages[0]
    burned = liftoff - at_cut_off - first.dry_mass_kg
    assert burned == pytest.approx(first.propellant_mass_kg, abs=1e-6)
