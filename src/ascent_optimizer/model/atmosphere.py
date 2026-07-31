"""U.S. Standard Atmosphere 1976.

The 1976 standard defines the atmosphere below 86 km geometric altitude by seven
layers of constant molecular-scale temperature gradient, integrated with the
hydrostatic equation on the geopotential altitude scale. That region is
implemented exactly. The base pressures of the layers are computed by recursion
from the sea level value rather than typed in, so the tabulated values in the
standard act as an independent check on the implementation.

Above 86 km the standard switches to diffusive equilibrium of the individual
species, which requires a numerical integration of the number densities. That
region contributes less than 0.1 m/s to the drag loss of the reference ascent,
so it is replaced by an exponential extrapolation whose scale height is fitted to
the densities the standard tabulates at 86 km and 100 km. The substitution is
quantified in ``tests/test_atmosphere.py``.

Reference:
    NOAA, NASA and USAF, "U.S. Standard Atmosphere, 1976", NOAA-S/T 76-1562,
    U.S. Government Printing Office, Washington DC, 1976.
    https://ntrs.nasa.gov/citations/19770009539
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Final

__all__ = [
    "EFFECTIVE_EARTH_RADIUS_M",
    "LAYER_BASE_GEOPOTENTIAL_M",
    "LAYER_BASE_PRESSURE_PA",
    "LAYER_BASE_TEMPERATURE_K",
    "MAX_TABULATED_ALTITUDE_M",
    "AtmosphereSample",
    "atmosphere_sample",
    "geopotential_altitude_m",
    "pressure_temperature_density_sound",
]

# Universal gas constant and mean molecular weight of dry air as fixed by the
# 1976 standard, Part 1, Table 2. The 1976 value of R* differs in the last two
# digits from the current CODATA value; the standard's value is used so that the
# tabulated pressures are reproduced.
_R_STAR: Final[float] = 8.31432  # J/(mol K)
_MOLAR_MASS: Final[float] = 0.0289644  # kg/mol
_SPECIFIC_GAS_CONSTANT: Final[float] = _R_STAR / _MOLAR_MASS  # J/(kg K)
_RATIO_OF_SPECIFIC_HEATS: Final[float] = 1.40

# Standard acceleration used on the geopotential scale, and the effective Earth
# radius that defines that scale (1976 standard, Part 1, equations 8 and 18).
_G0_PRIME: Final[float] = 9.80665  # m^2/(s^2 m')
EFFECTIVE_EARTH_RADIUS_M: Final[float] = 6356766.0

_SEA_LEVEL_PRESSURE_PA: Final[float] = 101325.0

# Layer bases: geopotential altitude in m', base molecular-scale temperature in K,
# and the gradient in K/m'. 1976 standard, Part 1, Table 4.
LAYER_BASE_GEOPOTENTIAL_M: Final[tuple[float, ...]] = (
    0.0,
    11000.0,
    20000.0,
    32000.0,
    47000.0,
    51000.0,
    71000.0,
    84852.0,
)
_LAYER_BASE_TEMPERATURE_K: Final[tuple[float, ...]] = (
    288.15,
    216.65,
    216.65,
    228.65,
    270.65,
    270.65,
    214.65,
    186.946,
)
_LAYER_LAPSE_RATE_K_PER_M: Final[tuple[float, ...]] = (
    -0.0065,
    0.0,
    0.0010,
    0.0028,
    0.0,
    -0.0028,
    -0.0020,
    0.0,
)

# Geometric altitude at which the tabulated part of the standard ends.
MAX_TABULATED_ALTITUDE_M: Final[float] = 86000.0

# Densities tabulated by the standard at 86 km and 100 km geometric altitude
# (Part 4, Table I), used to fit the scale height of the exponential extension.
_DENSITY_AT_86_KM: Final[float] = 6.958e-6
_DENSITY_AT_100_KM: Final[float] = 5.604e-7
_UPPER_SCALE_HEIGHT_M: Final[float] = 14000.0 / math.log(_DENSITY_AT_86_KM / _DENSITY_AT_100_KM)


def _compute_layer_base_pressures() -> tuple[float, ...]:
    """Integrate the hydrostatic equation upward through the layer bases."""
    pressures = [_SEA_LEVEL_PRESSURE_PA]
    for index in range(len(LAYER_BASE_GEOPOTENTIAL_M) - 1):
        base_h = LAYER_BASE_GEOPOTENTIAL_M[index]
        base_t = _LAYER_BASE_TEMPERATURE_K[index]
        lapse = _LAYER_LAPSE_RATE_K_PER_M[index]
        delta_h = LAYER_BASE_GEOPOTENTIAL_M[index + 1] - base_h
        pressures.append(_layer_pressure(pressures[index], base_t, lapse, delta_h))
    return tuple(pressures)


def _layer_pressure(
    base_pressure: float, base_temperature: float, lapse: float, dh: float
) -> float:
    """Return the pressure a geopotential height ``dh`` above a layer base."""
    if lapse == 0.0:
        return base_pressure * math.exp(
            -_G0_PRIME * _MOLAR_MASS * dh / (_R_STAR * base_temperature)
        )
    exponent = _G0_PRIME * _MOLAR_MASS / (_R_STAR * lapse)
    ratio = base_temperature / (base_temperature + lapse * dh)
    return float(base_pressure * math.pow(ratio, exponent))


LAYER_BASE_PRESSURE_PA: Final[tuple[float, ...]] = _compute_layer_base_pressures()

LAYER_BASE_TEMPERATURE_K: Final[tuple[float, ...]] = _LAYER_BASE_TEMPERATURE_K

# Conditions at the top of the tabulated region, used to start the extension.
_TOP_TEMPERATURE_K: Final[float] = _LAYER_BASE_TEMPERATURE_K[-1]
_TOP_PRESSURE_PA: Final[float] = LAYER_BASE_PRESSURE_PA[-1]


def geopotential_altitude_m(altitude_m: float) -> float:
    """Convert geometric altitude to geopotential altitude.

    Args:
        altitude_m: Geometric altitude above the reference sphere, in metres.

    Returns:
        Geopotential altitude in geopotential metres.
    """
    return EFFECTIVE_EARTH_RADIUS_M * altitude_m / (EFFECTIVE_EARTH_RADIUS_M + altitude_m)


def _layer_index(geopotential_m: float) -> int:
    index = 0
    for candidate in range(1, len(LAYER_BASE_GEOPOTENTIAL_M)):
        if geopotential_m < LAYER_BASE_GEOPOTENTIAL_M[candidate]:
            break
        index = candidate
    return index


def pressure_temperature_density_sound(altitude_m: float) -> tuple[float, float, float, float]:
    """Return ``(pressure, temperature, density, speed of sound)`` at an altitude.

    Altitudes below zero are clamped to sea level. That case only arises inside
    an optimiser trial whose trajectory has already been flagged as an impact,
    and clamping keeps the right-hand side of the equations of motion finite.

    Args:
        altitude_m: Geometric altitude above the reference sphere, in metres.

    Returns:
        Pressure in Pa, temperature in K, density in kg/m^3, speed of sound in m/s.
    """
    if altitude_m <= 0.0:
        temperature = _LAYER_BASE_TEMPERATURE_K[0]
        pressure = _SEA_LEVEL_PRESSURE_PA
    elif altitude_m >= MAX_TABULATED_ALTITUDE_M:
        temperature = _TOP_TEMPERATURE_K
        pressure = _TOP_PRESSURE_PA * math.exp(
            -(altitude_m - MAX_TABULATED_ALTITUDE_M) / _UPPER_SCALE_HEIGHT_M
        )
    else:
        geopotential = geopotential_altitude_m(altitude_m)
        index = _layer_index(geopotential)
        base_h = LAYER_BASE_GEOPOTENTIAL_M[index]
        base_t = _LAYER_BASE_TEMPERATURE_K[index]
        lapse = _LAYER_LAPSE_RATE_K_PER_M[index]
        delta_h = geopotential - base_h
        temperature = base_t + lapse * delta_h
        pressure = _layer_pressure(LAYER_BASE_PRESSURE_PA[index], base_t, lapse, delta_h)

    density = pressure / (_SPECIFIC_GAS_CONSTANT * temperature)
    speed_of_sound = math.sqrt(_RATIO_OF_SPECIFIC_HEATS * _SPECIFIC_GAS_CONSTANT * temperature)
    return pressure, temperature, density, speed_of_sound


@dataclass(frozen=True, slots=True)
class AtmosphereSample:
    """The atmospheric state at one altitude."""

    altitude_m: float
    pressure_pa: float
    temperature_k: float
    density_kg_m3: float
    speed_of_sound_m_s: float


def atmosphere_sample(altitude_m: float) -> AtmosphereSample:
    """Return the atmospheric state at ``altitude_m`` as a record.

    This is the convenience form. The equations of motion call
    :func:`pressure_temperature_density_sound` directly to avoid allocating one
    record per derivative evaluation.

    Args:
        altitude_m: Geometric altitude above the reference sphere, in metres.

    Returns:
        An :class:`AtmosphereSample` holding pressure, temperature, density and
        speed of sound.
    """
    pressure, temperature, density, speed_of_sound = pressure_temperature_density_sound(altitude_m)
    return AtmosphereSample(
        altitude_m=altitude_m,
        pressure_pa=pressure,
        temperature_k=temperature,
        density_kg_m3=density,
        speed_of_sound_m_s=speed_of_sound,
    )
