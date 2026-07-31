"""The instantaneous flight state a guidance law is allowed to see.

The state is expressed in planar polar coordinates in an Earth-centred inertial
frame: radius from the centre of the Earth, downrange angle in the orbit plane,
and the radial and transverse components of the inertial velocity.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ascent_optimizer.model.constants import EARTH_RADIUS_M

__all__ = ["FlightState"]


@dataclass(frozen=True, slots=True)
class FlightState:
    """One point on the trajectory."""

    time_s: float
    radius_m: float
    downrange_angle_rad: float
    radial_velocity_m_s: float
    transverse_velocity_m_s: float
    mass_kg: float

    @property
    def altitude_m(self) -> float:
        """Geometric altitude above the reference sphere."""
        return self.radius_m - EARTH_RADIUS_M

    @property
    def inertial_speed_m_s(self) -> float:
        """Magnitude of the inertial velocity."""
        return math.hypot(self.radial_velocity_m_s, self.transverse_velocity_m_s)

    @property
    def inertial_flight_path_angle_rad(self) -> float:
        """Angle of the inertial velocity above the local horizontal."""
        return math.atan2(self.radial_velocity_m_s, self.transverse_velocity_m_s)

    def relative_velocity_m_s(self, rotation_rate_rad_s: float) -> tuple[float, float]:
        """Return the velocity relative to an atmosphere co-rotating in plane.

        Args:
            rotation_rate_rad_s: In-plane angular rate of the atmosphere.

        Returns:
            The radial and transverse components of the relative velocity.
        """
        return (
            self.radial_velocity_m_s,
            self.transverse_velocity_m_s - rotation_rate_rad_s * self.radius_m,
        )
