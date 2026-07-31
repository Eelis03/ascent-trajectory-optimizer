"""Zero-lift drag for a slender launch vehicle.

The drag coefficient is referenced to the maximum frontal area and tabulated
against Mach number. The tabulated shape is the one common to slender
axisymmetric bodies at zero incidence: a flat subsonic value, a transonic rise
peaking a little above Mach 1 where the wave drag appears, and a slow decay
through the supersonic range as the wave drag falls off.

References:
    Hoerner, S. F., "Fluid-Dynamic Drag", published by the author, Bakersfield
    CA, 1965, chapters 6 and 16 (drag of bodies of revolution, transonic and
    supersonic wave drag). https://catalog.hathitrust.org/Record/001621843
    Sutton, G. P. and Biblarz, O., "Rocket Propulsion Elements", 9th ed., Wiley,
    2017, section 4.4, figure 4-3 (drag coefficient of a typical launch vehicle
    against Mach number). ISBN 978-1-118-75388-0.

The vehicle is treated as flying at zero angle of attack throughout, which is
what the gravity turn is for. Lift is therefore not modelled, and the small
angle of attack commanded during the pitch kick is charged to the delta-v budget
as a steering loss rather than as induced drag. See docs/design-notes.md.
"""

from __future__ import annotations

from bisect import bisect_right
from typing import Final

__all__ = [
    "CD_TABLE",
    "MACH_TABLE",
    "drag_coefficient",
    "drag_force_n",
    "dynamic_pressure_pa",
]

MACH_TABLE: Final[tuple[float, ...]] = (
    0.0,
    0.50,
    0.80,
    0.90,
    1.00,
    1.10,
    1.20,
    1.50,
    2.00,
    3.00,
    4.00,
    5.00,
    8.00,
)
CD_TABLE: Final[tuple[float, ...]] = (
    0.300,
    0.300,
    0.320,
    0.380,
    0.620,
    0.700,
    0.680,
    0.550,
    0.420,
    0.300,
    0.250,
    0.220,
    0.200,
)


def drag_coefficient(mach: float) -> float:
    """Return the zero-lift drag coefficient at a Mach number.

    Linear interpolation is used between table entries, and the table is held
    flat outside its range. Holding it flat above Mach 8 is consistent with the
    hypersonic independence principle, under which the pressure drag of a
    slender body stops changing with Mach number.

    Args:
        mach: Flight Mach number. Negative values are treated as zero.

    Returns:
        Drag coefficient referenced to the vehicle maximum frontal area.
    """
    if mach <= MACH_TABLE[0]:
        return CD_TABLE[0]
    if mach >= MACH_TABLE[-1]:
        return CD_TABLE[-1]
    upper = bisect_right(MACH_TABLE, mach)
    lower = upper - 1
    span = MACH_TABLE[upper] - MACH_TABLE[lower]
    weight = (mach - MACH_TABLE[lower]) / span
    return CD_TABLE[lower] + weight * (CD_TABLE[upper] - CD_TABLE[lower])


def dynamic_pressure_pa(density_kg_m3: float, relative_speed_m_s: float) -> float:
    """Return the free-stream dynamic pressure.

    Args:
        density_kg_m3: Free-stream mass density.
        relative_speed_m_s: Speed relative to the co-rotating atmosphere.

    Returns:
        Dynamic pressure ``0.5 rho V^2`` in Pa.
    """
    return 0.5 * density_kg_m3 * relative_speed_m_s * relative_speed_m_s


def drag_force_n(
    density_kg_m3: float,
    relative_speed_m_s: float,
    mach: float,
    reference_area_m2: float,
    drag_scale: float = 1.0,
) -> float:
    """Return the drag force magnitude.

    Args:
        density_kg_m3: Free-stream mass density.
        relative_speed_m_s: Speed relative to the co-rotating atmosphere.
        mach: Flight Mach number.
        reference_area_m2: Maximum frontal area the coefficient is referenced to.
        drag_scale: Multiplier on the tabulated coefficient. The sensitivity
            study uses it to represent the uncertainty in the drag data.

    Returns:
        Drag magnitude in N, directed opposite the relative velocity.
    """
    coefficient = drag_scale * drag_coefficient(mach)
    return coefficient * reference_area_m2 * dynamic_pressure_pa(density_kg_m3, relative_speed_m_s)
