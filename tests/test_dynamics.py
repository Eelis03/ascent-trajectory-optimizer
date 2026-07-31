"""Tier 1: invariants of the planar ascent dynamics and the guidance laws."""

from __future__ import annotations

import math

import numpy as np
import pytest

from ascent_optimizer.algorithm.guidance import (
    LinearTangentSteering,
    PitchKick,
    VerticalRise,
    ZeroLiftTurn,
)
from ascent_optimizer.algorithm.state import FlightState
from ascent_optimizer.model.constants import EARTH_RADIUS_M
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.phases import Phase
from ascent_optimizer.pipeline.trajectory import simulate_phases

HALF_PI = 0.5 * math.pi


def state(**overrides: float) -> FlightState:
    """Build a flight state with plausible defaults."""
    fields: dict[str, float] = {
        "time_s": 30.0,
        "radius_m": EARTH_RADIUS_M + 5000.0,
        "downrange_angle_rad": 0.0,
        "radial_velocity_m_s": 200.0,
        "transverse_velocity_m_s": 50.0,
        "mass_kg": 400000.0,
    }
    fields.update(overrides)
    return FlightState(**fields)  # type: ignore[arg-type]


def test_vertical_launch_without_a_kick_stays_vertical(
    reference_vehicle: LaunchVehicle,
) -> None:
    """On a non-rotating Earth a purely vertical thrust produces no cross range.

    Rotation is switched off for this case. On a rotating Earth a vertically
    rising vehicle is deflected by the Coriolis acceleration, which is checked
    separately below.

    The bound on the transverse velocity is 1e-9 m/s rather than zero because the
    commanded pitch of pi/2 has a cosine of 6.1e-17 in double precision, not
    exactly zero, so a transverse thrust component of that relative size leaks in.
    The bound is thirteen orders below the radial velocity the vehicle reaches.
    """
    options = PhysicsOptions(
        rotation_rate_rad_s=0.0, reference_area_m2=reference_vehicle.reference_area_m2
    )
    first = reference_vehicle.stages[0]
    phases = (Phase("vertical rise", 60.0, first, VerticalRise(), 0.0),)
    trace = simulate_phases(
        phases, reference_vehicle.liftoff_mass_kg(25000.0), options, 0.5
    )
    assert float(np.max(np.abs(trace.transverse_velocity_m_s))) < 1e-9
    assert float(np.max(np.abs(trace.downrange_angle_rad))) < 1e-15
    assert float(trace.radial_velocity_m_s[-1]) > 0.0
    assert float(trace.altitude_m[-1]) > 0.0


def test_a_rotating_earth_deflects_a_vertical_rise_by_the_coriolis_term(
    reference_vehicle: LaunchVehicle,
) -> None:
    """The relative transverse velocity follows minus twice omega times altitude.

    For a purely radial thrust the relative transverse velocity obeys
    ``du/dt = -2 omega v_r``, so ``u = -2 omega z``. That expression drops the
    transport term ``-v_r v_t / r``, which is smaller by the ratio of the
    transverse to the radial velocity, about one part in a thousand here, and it
    treats the radius as constant over the rise. The tolerance is three percent,
    which covers both, and the measured agreement is within 1.2 percent.
    """
    rate = 6.0e-5
    options = PhysicsOptions(
        rotation_rate_rad_s=rate, reference_area_m2=reference_vehicle.reference_area_m2
    )
    first = reference_vehicle.stages[0]
    phases = (Phase("vertical rise", 40.0, first, VerticalRise(), 0.0),)
    trace = simulate_phases(
        phases, reference_vehicle.liftoff_mass_kg(25000.0), options, 0.25
    )
    altitude = float(trace.altitude_m[-1])
    relative_transverse = float(
        trace.transverse_velocity_m_s[-1] - rate * trace.radius_m[-1]
    )
    assert relative_transverse == pytest.approx(-2.0 * rate * altitude, rel=0.03)


def test_vertical_rise_law_always_commands_the_local_vertical() -> None:
    """The vertical rise law ignores the state entirely."""
    law = VerticalRise()
    assert law.pitch_angle_rad(state()) == HALF_PI
    assert law.pitch_angle_rad(state(radial_velocity_m_s=-500.0)) == HALF_PI


def test_zero_lift_turn_points_along_the_relative_velocity() -> None:
    """The commanded pitch is the relative flight path angle."""
    law = ZeroLiftTurn(rotation_rate_rad_s=0.0)
    commanded = law.pitch_angle_rad(state(radial_velocity_m_s=100.0, transverse_velocity_m_s=100.0))
    assert commanded == pytest.approx(math.radians(45.0))


def test_zero_lift_turn_falls_back_to_vertical_at_rest() -> None:
    """With no relative motion the direction is undefined and vertical is used."""
    law = ZeroLiftTurn(rotation_rate_rad_s=0.0)
    at_rest = state(radial_velocity_m_s=0.0, transverse_velocity_m_s=0.0)
    assert law.pitch_angle_rad(at_rest) == HALF_PI


def test_the_pitch_kick_bump_vanishes_at_both_ends_of_its_window() -> None:
    """The offset and its slope are zero entering and leaving the kick."""
    law = PitchKick(
        kick_time_s=10.0, kick_angle_rad=0.05, kick_duration_s=8.0, rotation_rate_rad_s=0.0
    )
    assert law.kick_offset_rad(9.9) == 0.0
    assert law.kick_offset_rad(10.0) == 0.0
    assert law.kick_offset_rad(18.0) == 0.0
    assert law.kick_offset_rad(20.0) == 0.0
    assert law.kick_offset_rad(14.0) == pytest.approx(0.05)
    slope_in = (law.kick_offset_rad(10.001) - law.kick_offset_rad(10.0)) / 0.001
    assert abs(slope_in) < 1e-3


def test_the_pitch_kick_offsets_below_the_relative_velocity() -> None:
    """The kick pitches toward the horizon, never away from it."""
    law = PitchKick(
        kick_time_s=10.0, kick_angle_rad=0.05, kick_duration_s=8.0, rotation_rate_rad_s=0.0
    )
    turn = ZeroLiftTurn(rotation_rate_rad_s=0.0)
    sample = state(time_s=14.0, radial_velocity_m_s=300.0, transverse_velocity_m_s=20.0)
    assert law.pitch_angle_rad(sample) == pytest.approx(
        turn.pitch_angle_rad(sample) - 0.05
    )


def test_pitch_kick_rejects_a_non_positive_window() -> None:
    """A kick with no duration is not a kick."""
    with pytest.raises(ValueError, match="kick duration"):
        PitchKick(
            kick_time_s=10.0, kick_angle_rad=0.05, kick_duration_s=0.0, rotation_rate_rad_s=0.0
        )
    with pytest.raises(ValueError, match="kick time"):
        PitchKick(
            kick_time_s=-1.0, kick_angle_rad=0.05, kick_duration_s=8.0, rotation_rate_rad_s=0.0
        )


def test_linear_tangent_law_is_the_arctangent_of_a_straight_line() -> None:
    """The commanded pitch satisfies tan(pitch) = A + B (t - epoch)."""
    law = LinearTangentSteering(intercept=0.5, slope_per_s=-1.0e-3, epoch_s=100.0)
    for time_s in (100.0, 200.0, 400.0):
        commanded = law.pitch_angle_rad(state(time_s=time_s))
        assert math.tan(commanded) == pytest.approx(0.5 - 1.0e-3 * (time_s - 100.0))
        assert -HALF_PI < commanded < HALF_PI


def test_flight_state_geometry() -> None:
    """Altitude, speed and flight path angle follow from the state components."""
    sample = state(radial_velocity_m_s=300.0, transverse_velocity_m_s=400.0)
    assert sample.altitude_m == pytest.approx(5000.0)
    assert sample.inertial_speed_m_s == pytest.approx(500.0)
    assert sample.inertial_flight_path_angle_rad == pytest.approx(math.atan2(300.0, 400.0))
    radial, transverse = sample.relative_velocity_m_s(1.0e-4)
    assert radial == 300.0
    assert transverse == pytest.approx(400.0 - 1.0e-4 * sample.radius_m)
