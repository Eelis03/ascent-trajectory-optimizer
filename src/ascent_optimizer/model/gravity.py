"""Central-body gravity for a spherical Earth.

The model keeps only the point-mass term. The oblateness term J2 changes the
surface acceleration by about 0.05 percent and the ascent gravity loss by less
than 1 m/s, which is below the resolution of the mass and drag data available
for the reference vehicle, so it is omitted. See docs/design-notes.md.
"""

from __future__ import annotations

from ascent_optimizer.model.constants import EARTH_GRAVITATIONAL_PARAMETER

__all__ = ["gravitational_acceleration"]


def gravitational_acceleration(radius_m: float) -> float:
    """Return the inverse-square gravitational acceleration at ``radius_m``.

    Args:
        radius_m: Distance from the centre of the Earth, in metres. Must be positive.

    Returns:
        Magnitude of the acceleration in m/s^2, directed toward the centre.

    Raises:
        ValueError: If ``radius_m`` is not positive.
    """
    if radius_m <= 0.0:
        raise ValueError(f"radius must be positive, got {radius_m}")
    return EARTH_GRAVITATIONAL_PARAMETER / (radius_m * radius_m)
