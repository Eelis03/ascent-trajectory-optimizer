"""Physical constants for the ascent model.

Every constant carries the source it is taken from. All values are SI.
"""

from __future__ import annotations

from typing import Final

__all__ = [
    "EARTH_GRAVITATIONAL_PARAMETER",
    "EARTH_RADIUS_M",
    "EARTH_ROTATION_RATE_RAD_S",
    "SEA_LEVEL_PRESSURE_PA",
    "STANDARD_GRAVITY_M_S2",
]

# WGS 84 semi-major axis, used here as the radius of the spherical Earth model.
# NIMA TR8350.2, "Department of Defense World Geodetic System 1984", 3rd ed.,
# amendment 1, 2000, Table 3.1.
EARTH_RADIUS_M: Final[float] = 6378137.0

# WGS 84 geocentric gravitational constant GM, same source, Table 3.1.
EARTH_GRAVITATIONAL_PARAMETER: Final[float] = 3.986004418e14

# WGS 84 nominal mean angular velocity of the Earth, same source, Table 3.1.
EARTH_ROTATION_RATE_RAD_S: Final[float] = 7.292115e-5

# Standard acceleration of free fall, the defined constant that appears in the
# definition of specific impulse. CGPM 3rd conference (1901); ISO 80000-3:2019.
STANDARD_GRAVITY_M_S2: Final[float] = 9.80665

# Standard sea level pressure, U.S. Standard Atmosphere 1976, Table 2.
SEA_LEVEL_PRESSURE_PA: Final[float] = 101325.0
