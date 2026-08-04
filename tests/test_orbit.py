"""Tier 1 and tier 2: the osculating orbit the ascent actually reaches.

The insertion constraints are three residuals in radius and velocity. The orbit
they add up to is a different statement of the same information, and it is the
one a payload is delivered into, so it is checked against closed-form two-body
results rather than against recorded output: a circular state must give a circle,
a transfer ellipse state must give back the apogee it was built from, an ellipse
of a known small eccentricity must give that eccentricity back, and a state with
non-negative specific energy is not an orbit at all.
"""

from __future__ import annotations

import math
from typing import Final

import pytest

from ascent_optimizer.analysis.orbit import insertion_orbit, osculating_orbit
from ascent_optimizer.analysis.report import format_insertion_orbit
from ascent_optimizer.model.constants import EARTH_GRAVITATIONAL_PARAMETER, EARTH_RADIUS_M
from ascent_optimizer.pipeline.ascent_problem import AscentSolution

MU: Final[float] = EARTH_GRAVITATIONAL_PARAMETER

# The two radii of the transfer ellipse used below, 200 km and 600 km circular.
LOW_RADIUS_M: Final[float] = EARTH_RADIUS_M + 200_000.0
HIGH_RADIUS_M: Final[float] = EARTH_RADIUS_M + 600_000.0

# The reference solve meets insertion to 4.6e-02 m of radius, 1.6e-04 m/s of
# radial velocity and 3.0e-05 m/s of speed. Each of those enters the eccentricity
# divided by the circular speed or by the radius, so their sum bounds it at about
# 2.5e-08. The bound asserted below is 1e-06, forty times that, so it is a bound
# on the accuracy of the solve rather than a record of one machine's arithmetic.
MAX_INSERTION_ECCENTRICITY: Final[float] = 1e-6


def test_a_circular_state_is_a_circle() -> None:
    """Zero radial velocity at circular speed gives zero eccentricity."""
    speed = math.sqrt(MU / LOW_RADIUS_M)
    orbit = osculating_orbit(LOW_RADIUS_M, 0.0, speed)
    assert orbit.eccentricity < 1e-12
    assert orbit.semi_major_axis_m == pytest.approx(LOW_RADIUS_M, rel=1e-12)
    assert orbit.perigee_radius_m == pytest.approx(LOW_RADIUS_M, rel=1e-12)
    assert orbit.apogee_radius_m == pytest.approx(LOW_RADIUS_M, rel=1e-12)
    assert orbit.perigee_altitude_m == pytest.approx(200_000.0, abs=1e-4)
    assert orbit.period_s == pytest.approx(2.0 * math.pi * LOW_RADIUS_M / speed, rel=1e-12)
    assert orbit.circularisation_delta_v_m_s == pytest.approx(0.0, abs=1e-9)
    assert orbit.reaches_orbit


def test_a_transfer_ellipse_reports_the_apogee_it_was_built_from() -> None:
    """A perigee state aimed at 600 km comes back as an ellipse to 600 km.

    The state is the perigee of the Hohmann transfer between the two circular
    orbits, so every element is known in closed form and the recovered apogee is
    an inverse of the construction rather than a recorded value.
    """
    semi_major_axis_m = 0.5 * (LOW_RADIUS_M + HIGH_RADIUS_M)
    speed = math.sqrt(MU * (2.0 / LOW_RADIUS_M - 1.0 / semi_major_axis_m))
    orbit = osculating_orbit(LOW_RADIUS_M, 0.0, speed)

    assert orbit.semi_major_axis_m == pytest.approx(semi_major_axis_m, rel=1e-12)
    assert orbit.eccentricity == pytest.approx(
        (HIGH_RADIUS_M - LOW_RADIUS_M) / (HIGH_RADIUS_M + LOW_RADIUS_M), rel=1e-9
    )
    assert orbit.apogee_radius_m == pytest.approx(HIGH_RADIUS_M, rel=1e-9)
    assert orbit.apogee_altitude_m == pytest.approx(600_000.0, rel=1e-6)
    assert orbit.period_s == pytest.approx(
        2.0 * math.pi * math.sqrt(semi_major_axis_m**3 / MU), rel=1e-12
    )

    apogee_speed = orbit.specific_angular_momentum_m2_s / HIGH_RADIUS_M
    assert orbit.circularisation_delta_v_m_s == pytest.approx(
        math.sqrt(MU / HIGH_RADIUS_M) - apogee_speed, rel=1e-9
    )


@pytest.mark.parametrize("eccentricity", [1e-8, 1e-7, 1e-5, 1e-2])
def test_a_nearly_circular_orbit_keeps_its_eccentricity(eccentricity: float) -> None:
    """The shape of an almost circular orbit survives being measured.

    The state is the perigee of an ellipse of known eccentricity, so the value
    recovered is an inverse of the construction. This is the case the
    eccentricity vector is used for: the algebraically equivalent
    ``sqrt(1 + 2 E h^2 / mu^2)`` returns 9.88e-08 for the 1e-07 case here and
    loses the 1e-08 case entirely, because its bracket is a difference of
    quantities of order one whose value is the square of what is wanted.
    """
    perigee_radius_m = LOW_RADIUS_M * (1.0 - eccentricity)
    speed = math.sqrt(MU * (1.0 + eccentricity) / perigee_radius_m)
    orbit = osculating_orbit(perigee_radius_m, 0.0, speed)
    assert orbit.eccentricity == pytest.approx(eccentricity, rel=1e-6)
    assert orbit.perigee_radius_m == pytest.approx(perigee_radius_m, rel=1e-9)


def test_the_elements_agree_with_vis_viva_at_apogee() -> None:
    """Angular momentum and energy give the same apogee speed.

    The two are computed from different combinations of the state, so their
    agreement at a point the state never visits is a check on the elements
    rather than on the arithmetic that produced any one of them.
    """
    orbit = osculating_orbit(LOW_RADIUS_M, 120.0, 7900.0)
    apogee_radius_m = orbit.apogee_radius_m
    from_momentum = orbit.specific_angular_momentum_m2_s / apogee_radius_m
    from_energy = math.sqrt(
        MU * (2.0 / apogee_radius_m - 1.0 / orbit.semi_major_axis_m)
    )
    assert from_momentum == pytest.approx(from_energy, rel=1e-9)
    assert orbit.perigee_radius_m < LOW_RADIUS_M < apogee_radius_m


def test_a_ballistic_arc_does_not_reach_orbit() -> None:
    """A sounding rocket state is on an ellipse whose perigee is underground."""
    orbit = osculating_orbit(EARTH_RADIUS_M + 100_000.0, 1000.0, 500.0)
    assert orbit.eccentricity < 1.0
    assert orbit.perigee_altitude_m < 0.0
    assert not orbit.reaches_orbit
    assert orbit.apogee_altitude_m > 100_000.0


@pytest.mark.parametrize("factor", [1.000001, 1.5])
def test_a_state_above_escape_speed_is_not_an_orbit(factor: float) -> None:
    """Escaping states raise rather than return a period.

    Both would give a non-positive semi-major axis, and the period taken from it
    is the square root of a negative number. A clear error is better than a NaN
    reported as an orbit.

    The parabola itself is not tested because it is not representable: squaring
    the rounded escape speed lands 7.5e-09 J/kg below zero, which is a genuine
    ellipse of 2.7e22 m and is reported as one. The marginal case here is a
    millionth above escape speed, which is 121 J/kg clear of the boundary.
    """
    escape_speed = math.sqrt(2.0 * MU / LOW_RADIUS_M)
    with pytest.raises(ValueError, match="closed orbit"):
        osculating_orbit(LOW_RADIUS_M, 0.0, factor * escape_speed)


def test_a_state_at_the_centre_is_rejected() -> None:
    """The elements need a radius to divide by."""
    with pytest.raises(ValueError, match="radius must be positive"):
        osculating_orbit(0.0, 0.0, 7800.0)


def test_the_insertion_orbit_is_circular_to_the_precision_of_the_solve(
    reference_solution: AscentSolution,
) -> None:
    """The optimised ascent inserts into a circle, not merely onto its altitude.

    Three residuals at the last sample of the trace are what the optimiser is
    given; that they leave an orbit whose perigee and apogee agree to within a
    metre is the statement of the same thing in the units a mission is quoted
    in. The delta-v that would circularise the result exactly is the residual
    expressed as propellant, and it is nine orders below the 9001.5 m/s the
    ascent spends.
    """
    orbit = insertion_orbit(reference_solution.trace)
    assert orbit.eccentricity < MAX_INSERTION_ECCENTRICITY
    assert orbit.apogee_altitude_m - orbit.perigee_altitude_m < 1.0
    assert orbit.perigee_altitude_m == pytest.approx(200_000.0, abs=1.0)
    assert orbit.period_s == pytest.approx(5309.5, abs=1.0)
    assert orbit.circularisation_delta_v_m_s < 1e-2
    assert orbit.reaches_orbit


def test_the_insertion_orbit_table_reports_the_ellipse() -> None:
    """The table carries both apsides, the period and the verdict."""
    semi_major_axis_m = 0.5 * (LOW_RADIUS_M + HIGH_RADIUS_M)
    speed = math.sqrt(MU * (2.0 / LOW_RADIUS_M - 1.0 / semi_major_axis_m))
    orbit = osculating_orbit(LOW_RADIUS_M, 0.0, speed)
    text = format_insertion_orbit(orbit)
    assert text.splitlines()[0].startswith("| Quantity")
    assert "Perigee altitude" in text
    assert f"{orbit.apogee_altitude_m / 1000:.3f} km" in text
    assert f"{orbit.period_s:.1f} s" in text
    assert "yes" in text

    suborbital = format_insertion_orbit(
        osculating_orbit(EARTH_RADIUS_M + 100_000.0, 1000.0, 500.0)
    )
    assert "no" in suborbital
