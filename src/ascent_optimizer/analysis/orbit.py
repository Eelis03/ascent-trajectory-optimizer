"""The osculating orbit reached at insertion.

The solve reports insertion as three residuals, in radius, radial velocity and
transverse velocity. Those are what the optimiser steers by, and they are not
what a payload is delivered into. This module converts the terminal state into
the two-body ellipse the vehicle is on at that instant, which is the form a
mission is quoted in: a perigee, an apogee, an eccentricity and a period.

The size of the orbit comes from the specific energy and the specific angular
momentum, the two conserved quantities of the point-mass problem,

    energy = |v|^2 / 2 - mu / r
    h      = r v_t
    a      = -mu / (2 energy)

The shape comes from the eccentricity vector, which in these coordinates is

    e_r     = (r v_t^2 - mu) / mu
    e_theta = -r v_r v_t / mu

rather than from the equivalent ``sqrt(1 + 2 energy h^2 / mu^2)``. The two agree
in exact arithmetic and do not agree here: the bracket in the second is a
difference of quantities of order one whose value is ``e^2``, so a circular
insertion, which is the normal case in this package rather than an edge case,
leaves it at the rounding noise of the subtraction. At a true eccentricity of
1e-07 that form returns 9.88e-08 and the vector returns 1.000000e-07; an order
of magnitude lower the bracket rounds to zero and reports a perfect circle, or
to a negative number whose square root is a NaN.

The velocity is the inertial one, because an orbit is an inertial object; the
Earth-relative velocity the budget is written in would give a different and
meaningless ellipse. The orbit is osculating rather than mean: it is the conic
the state is on at that instant, ignoring the drag and the oblateness that would
change it afterwards. At the 200 km insertion of the reference ascent the drag
is negligible and J2 is not modelled at all, so the distinction is a statement
about what the number means rather than a correction to it. See
docs/design-notes.md.

Reference:
    Bate, R. R., Mueller, D. D. and White, J. E., "Fundamentals of
    Astrodynamics", Dover, New York, 1971, chapter 1, for the two-body constants
    of the motion and the conic they determine.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ascent_optimizer.model.constants import EARTH_GRAVITATIONAL_PARAMETER, EARTH_RADIUS_M
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

__all__ = ["OsculatingOrbit", "insertion_orbit", "osculating_orbit"]


@dataclass(frozen=True, slots=True)
class OsculatingOrbit:
    """The closed two-body orbit one state vector is instantaneously on."""

    semi_major_axis_m: float
    eccentricity: float
    specific_angular_momentum_m2_s: float

    @property
    def perigee_radius_m(self) -> float:
        """Radius of the lowest point of the orbit."""
        return self.semi_major_axis_m * (1.0 - self.eccentricity)

    @property
    def apogee_radius_m(self) -> float:
        """Radius of the highest point of the orbit."""
        return self.semi_major_axis_m * (1.0 + self.eccentricity)

    @property
    def perigee_altitude_m(self) -> float:
        """Perigee above the reference sphere. Negative means underground."""
        return self.perigee_radius_m - EARTH_RADIUS_M

    @property
    def apogee_altitude_m(self) -> float:
        """Apogee above the reference sphere."""
        return self.apogee_radius_m - EARTH_RADIUS_M

    @property
    def period_s(self) -> float:
        """Time to complete one revolution, from Kepler's third law."""
        return 2.0 * math.pi * math.sqrt(
            self.semi_major_axis_m**3 / EARTH_GRAVITATIONAL_PARAMETER
        )

    @property
    def reaches_orbit(self) -> bool:
        """True when the perigee clears the reference sphere.

        An ascent that stops short leaves an ellipse whose perigee is inside the
        Earth. That is a ballistic arc rather than an orbit, and the vehicle
        flies the rest of it into the ground.
        """
        return self.perigee_radius_m > EARTH_RADIUS_M

    @property
    def circularisation_delta_v_m_s(self) -> float:
        """Impulse that would circularise the orbit at its apogee.

        This is the insertion error stated in the units the rest of the project
        works in. It is zero for a circle and grows with the eccentricity,
        whichever way the miss went.
        """
        apogee_radius_m = self.apogee_radius_m
        apogee_speed_m_s = self.specific_angular_momentum_m2_s / apogee_radius_m
        return math.sqrt(EARTH_GRAVITATIONAL_PARAMETER / apogee_radius_m) - apogee_speed_m_s


def osculating_orbit(
    radius_m: float, radial_velocity_m_s: float, transverse_velocity_m_s: float
) -> OsculatingOrbit:
    """Return the closed orbit through one inertial state.

    Args:
        radius_m: Distance from the centre of the Earth. Must be positive.
        radial_velocity_m_s: Radial component of the inertial velocity.
        transverse_velocity_m_s: Transverse component of the inertial velocity.

    Returns:
        The :class:`OsculatingOrbit` the state lies on.

    Raises:
        ValueError: If the radius is not positive, or if the specific energy is
            not negative, which is a parabola or a hyperbola rather than an
            orbit. Both cases would otherwise return a non-positive semi-major
            axis and a period that is the square root of a negative number.
    """
    if radius_m <= 0.0:
        raise ValueError(f"radius must be positive, got {radius_m}")
    speed_squared = (
        radial_velocity_m_s * radial_velocity_m_s
        + transverse_velocity_m_s * transverse_velocity_m_s
    )
    energy_j_kg = 0.5 * speed_squared - EARTH_GRAVITATIONAL_PARAMETER / radius_m
    if energy_j_kg >= 0.0:
        raise ValueError(
            f"specific energy is {energy_j_kg} J/kg, so the state is not on a closed orbit"
        )

    # The eccentricity vector, for the precision reason given in the module
    # docstring. Both components are a small residue of quantities of order mu,
    # so each keeps its absolute accuracy however near the orbit is to a circle.
    radial_component = (
        radius_m * transverse_velocity_m_s * transverse_velocity_m_s
        - EARTH_GRAVITATIONAL_PARAMETER
    ) / EARTH_GRAVITATIONAL_PARAMETER
    transverse_component = (
        -radius_m * radial_velocity_m_s * transverse_velocity_m_s
        / EARTH_GRAVITATIONAL_PARAMETER
    )
    return OsculatingOrbit(
        semi_major_axis_m=-0.5 * EARTH_GRAVITATIONAL_PARAMETER / energy_j_kg,
        eccentricity=math.hypot(radial_component, transverse_component),
        specific_angular_momentum_m2_s=radius_m * transverse_velocity_m_s,
    )


def insertion_orbit(trace: TrajectoryTrace) -> OsculatingOrbit:
    """Return the orbit the last sample of a trace is on.

    Args:
        trace: A recorded ascent.

    Returns:
        The :class:`OsculatingOrbit` at insertion.

    Raises:
        ValueError: If the ascent did not end on a closed orbit.
    """
    return osculating_orbit(
        trace.final_radius_m,
        trace.final_radial_velocity_m_s,
        trace.final_transverse_velocity_m_s,
    )
