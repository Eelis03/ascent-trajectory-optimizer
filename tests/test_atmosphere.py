"""Tier 1: the atmosphere model against the published standard.

Every tolerance in this module is set by the number of digits the U.S. Standard
Atmosphere 1976 publishes for the quantity being compared, not by the error this
implementation happens to produce.
"""

from __future__ import annotations

import math
from itertools import pairwise

import pytest

from ascent_optimizer.model.atmosphere import (
    EFFECTIVE_EARTH_RADIUS_M,
    LAYER_BASE_GEOPOTENTIAL_M,
    LAYER_BASE_PRESSURE_PA,
    LAYER_BASE_TEMPERATURE_K,
    MAX_TABULATED_ALTITUDE_M,
    atmosphere_sample,
    geopotential_altitude_m,
    pressure_temperature_density_sound,
)

# U.S. Standard Atmosphere 1976, Part 1, Table 4: the base pressure of every
# layer, quoted to seven significant figures.
PUBLISHED_BASE_PRESSURE_PA = (
    101325.0,
    22632.06,
    5474.889,
    868.0187,
    110.9063,
    66.93887,
    3.956420,
    0.3733836,
)

# Part 4, Table I, at the geopotential altitudes of the layer bases. Densities are
# quoted to five significant figures.
PUBLISHED_BASE_DENSITY_KG_M3 = (
    1.2250,
    0.36392,
    0.088035,
    0.013225,
    0.0014275,
    0.00086160,
    6.4211e-5,
)


def geometric_from_geopotential(geopotential_m: float) -> float:
    """Invert the geopotential altitude relation."""
    return EFFECTIVE_EARTH_RADIUS_M * geopotential_m / (EFFECTIVE_EARTH_RADIUS_M - geopotential_m)


def test_layer_base_pressures_match_the_published_table() -> None:
    """The recursion reproduces every published layer base pressure.

    The published values carry seven significant figures, so the comparison is
    made at a relative tolerance of 1e-6, which is one unit in the last published
    digit. Nothing here is fitted: the base pressures are integrated upward from
    the sea level value through the published lapse rates.
    """
    assert len(LAYER_BASE_PRESSURE_PA) == len(PUBLISHED_BASE_PRESSURE_PA)
    for computed, published in zip(
        LAYER_BASE_PRESSURE_PA, PUBLISHED_BASE_PRESSURE_PA, strict=True
    ):
        assert computed == pytest.approx(published, rel=1e-6)


def test_sea_level_conditions_match_the_standard() -> None:
    """Sea level temperature, pressure, density and speed of sound.

    Temperature and pressure are defining constants of the standard and are
    exact. Density and the speed of sound are quoted to five and six significant
    figures respectively, so those comparisons use 1e-5 relative.
    """
    sample = atmosphere_sample(0.0)
    assert sample.temperature_k == 288.15
    assert sample.pressure_pa == 101325.0
    assert sample.density_kg_m3 == pytest.approx(1.2250, rel=1e-5)
    assert sample.speed_of_sound_m_s == pytest.approx(340.294, rel=1e-5)


def test_tabulated_values_at_the_layer_bases() -> None:
    """Temperature and density at every layer base within the tabulated region.

    The comparison is made at the geometric altitudes corresponding to the
    published geopotential layer bases. Densities are published to five
    significant figures, hence 1e-4 relative; temperatures are exact.
    """
    for index, geopotential in enumerate(LAYER_BASE_GEOPOTENTIAL_M[:-1]):
        altitude = geometric_from_geopotential(geopotential)
        _, temperature, density, _ = pressure_temperature_density_sound(altitude)
        assert temperature == pytest.approx(LAYER_BASE_TEMPERATURE_K[index], rel=1e-9)
        assert density == pytest.approx(PUBLISHED_BASE_DENSITY_KG_M3[index], rel=1e-4)


def test_density_falls_monotonically_with_altitude() -> None:
    """Density never increases going up, over the whole modelled range."""
    altitudes = [500.0 * step for step in range(0, 400)]
    densities = [pressure_temperature_density_sound(z)[2] for z in altitudes]
    for lower, upper in pairwise(densities):
        assert upper < lower


def test_geopotential_conversion_round_trips() -> None:
    """Converting to geopotential altitude and back returns the input."""
    for altitude in (0.0, 1000.0, 11019.0, 50000.0, 85000.0):
        recovered = geometric_from_geopotential(geopotential_altitude_m(altitude))
        assert recovered == pytest.approx(altitude, rel=1e-12, abs=1e-6)


def test_altitudes_below_the_reference_sphere_clamp_to_sea_level() -> None:
    """A negative altitude returns sea level rather than diverging."""
    assert pressure_temperature_density_sound(-100.0) == pressure_temperature_density_sound(0.0)


def test_exponential_extension_reproduces_the_density_it_was_fitted_to() -> None:
    """The extension above 86 km passes through both tabulated densities.

    The scale height is fitted to the 1976 densities at 86 km and 100 km, so
    reproducing them is a check on the arithmetic of the fit rather than an
    independent validation. It is tested to 1e-4 relative because the published
    densities carry four significant figures.
    """
    _, _, density_86, _ = pressure_temperature_density_sound(MAX_TABULATED_ALTITUDE_M)
    _, _, density_100, _ = pressure_temperature_density_sound(100000.0)
    assert density_86 == pytest.approx(6.958e-6, rel=1e-4)
    assert density_100 == pytest.approx(5.604e-7, rel=1e-4)


def test_the_extension_is_continuous_with_the_tabulated_region() -> None:
    """Pressure and density have no step at the top of the tabulated region."""
    below = pressure_temperature_density_sound(MAX_TABULATED_ALTITUDE_M - 1.0)
    above = pressure_temperature_density_sound(MAX_TABULATED_ALTITUDE_M + 1.0)
    for lower, upper in zip(below, above, strict=True):
        assert lower == pytest.approx(upper, rel=1e-3)


def test_speed_of_sound_follows_the_square_root_of_temperature() -> None:
    """The speed of sound is the ideal gas expression at every altitude."""
    for altitude in (0.0, 5000.0, 15000.0, 40000.0, 80000.0):
        _, temperature, _, speed = pressure_temperature_density_sound(altitude)
        assert speed == pytest.approx(math.sqrt(1.40 * (8.31432 / 0.0289644) * temperature))
