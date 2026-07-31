"""Tier 1: the reference vehicle against its published capability.

The model omits every reserve and margin a real launch vehicle carries, so it is
expected to over-predict payload. The test states how far over-prediction may go
and why.
"""

from __future__ import annotations

import pytest

from ascent_optimizer.model.reference import FALCON_9_PUBLISHED
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.ascent_problem import AscentSolution, TargetOrbit

# The modelled payload must be at least the published figure and no more than
# this factor above it.
#
# Lower bound. Every item the model leaves out costs a real vehicle payload, so
# a modelled payload below the published one would mean the model is losing
# performance somewhere it should not.
#
# Upper bound. The items left out, and what each is worth for this vehicle:
#   flight performance reserve, about 1.5 percent of second stage propellant
#     held back against dispersions, roughly 1600 kg of payload
#   residual and unusable propellant, pressurant and attitude control
#     propellant, roughly 700 kg
#   throttling through maximum dynamic pressure and again before cut-off to
#     respect structural and load limits the planar model does not represent
#   out of plane steering on a real three dimensional ascent, which this model
#     spends nothing on
#   the stage masses themselves, which are third party estimates rather than
#   published data, and which enter the answer close to one for one
# Those add to roughly 2500 to 3500 kg, or 11 to 15 percent of the published
# 22800 kg. The bound is set at 20 percent so it is a statement about the model,
# not a fit to the number this implementation currently produces, which is
# 12.8 percent.
MAX_PAYLOAD_OVER_PREDICTION = 1.20


def test_the_modelled_payload_brackets_the_published_capability(
    reference_solution: AscentSolution,
) -> None:
    """Maximum payload is above the published figure and inside the stated margin."""
    assert reference_solution.converged, reference_solution.status
    published = FALCON_9_PUBLISHED.payload_mass_kg
    modelled = reference_solution.payload_mass_kg
    assert modelled >= published, (
        f"modelled payload {modelled:.0f} kg is below the published {published:.0f} kg, "
        "which the omitted reserves cannot explain"
    )
    assert modelled <= MAX_PAYLOAD_OVER_PREDICTION * published, (
        f"modelled payload {modelled:.0f} kg exceeds the published {published:.0f} kg by "
        f"{100.0 * (modelled - published) / published:.1f} percent"
    )


def test_the_orbital_velocity_reached_is_the_circular_speed_of_the_target(
    reference_solution: AscentSolution, target_orbit: TargetOrbit
) -> None:
    """Insertion happens at the inertial circular speed of the target orbit."""
    trace = reference_solution.trace
    speed = float(trace.inertial_speed_m_s[-1])
    assert speed == pytest.approx(target_orbit.circular_speed_m_s, abs=0.01)
    assert target_orbit.circular_speed_m_s == pytest.approx(7784.26, abs=0.01)
    assert target_orbit.earth_rotation_credit_m_s == pytest.approx(421.56, abs=0.01)
    assert target_orbit.required_relative_speed_m_s == pytest.approx(
        target_orbit.circular_speed_m_s - target_orbit.earth_rotation_credit_m_s
    )


def test_the_flown_profile_resembles_the_published_flight_profile(
    reference_solution: AscentSolution,
) -> None:
    """First stage cut-off is in the region reported for this vehicle.

    Falcon 9 first stage cut-off is reported near 160 s at about 65 km and about
    2300 m/s relative. The model burns to propellant depletion with no throttling,
    so it cuts off earlier, higher and faster; the bounds below are wide enough to
    accept that and narrow enough to catch a profile that is not an ascent.
    """
    trace = reference_solution.trace
    cut_off = trace.phase_end_index("gravity turn")
    assert 140.0 < float(trace.time_s[cut_off]) < 175.0
    assert 50_000.0 < float(trace.altitude_m[cut_off]) < 95_000.0
    assert 2000.0 < float(trace.relative_speed_m_s[cut_off]) < 3000.0


def test_the_pitch_kick_is_a_small_early_manoeuvre(
    reference_solution: AscentSolution,
) -> None:
    """The optimised kick is a few seconds in and a couple of degrees over."""
    parameters = reference_solution.parameters
    assert 5.0 < parameters.pitch_kick_time_s < 30.0
    assert 0.5 < parameters.pitch_kick_angle_deg < 4.0


def test_the_liftoff_mass_is_within_ten_percent_of_the_published_figure(
    reference_vehicle: LaunchVehicle, reference_solution: AscentSolution
) -> None:
    """Liftoff mass against the 549054 kg SpaceX publishes for this vehicle.

    The stage masses come from a third party estimate, and the sum of that
    estimate plus the modelled payload does not match the published liftoff mass
    exactly. The disagreement is reported in the README rather than tuned away.
    """
    liftoff = reference_vehicle.liftoff_mass_kg(reference_solution.payload_mass_kg)
    published = FALCON_9_PUBLISHED.liftoff_mass_kg
    assert abs(liftoff - published) / published < 0.10
