"""Tier 1: invariants of the drag model."""

from __future__ import annotations

import pytest

from ascent_optimizer.model.aerodynamics import (
    CD_TABLE,
    MACH_TABLE,
    drag_coefficient,
    drag_force_n,
    dynamic_pressure_pa,
)


def test_drag_is_zero_in_vacuum() -> None:
    """With no air there is no drag, whatever the speed."""
    for speed in (0.0, 100.0, 3000.0, 8000.0):
        assert drag_force_n(0.0, speed, speed / 300.0, 21.0) == 0.0


def test_dynamic_pressure_is_zero_at_zero_velocity() -> None:
    """Dynamic pressure vanishes at rest, at any density."""
    for density in (0.0, 1.225, 0.4):
        assert dynamic_pressure_pa(density, 0.0) == 0.0


def test_dynamic_pressure_is_quadratic_in_speed() -> None:
    """Doubling the speed quadruples the dynamic pressure."""
    single = dynamic_pressure_pa(1.225, 250.0)
    double = dynamic_pressure_pa(1.225, 500.0)
    assert double == pytest.approx(4.0 * single)


def test_drag_coefficient_reproduces_the_table_at_its_nodes() -> None:
    """Interpolation returns the tabulated value at every node."""
    for mach, coefficient in zip(MACH_TABLE, CD_TABLE, strict=True):
        assert drag_coefficient(mach) == pytest.approx(coefficient)


def test_drag_coefficient_interpolates_linearly_between_nodes() -> None:
    """A midpoint returns the mean of the bracketing table entries."""
    midpoint = 0.5 * (MACH_TABLE[4] + MACH_TABLE[5])
    expected = 0.5 * (CD_TABLE[4] + CD_TABLE[5])
    assert drag_coefficient(midpoint) == pytest.approx(expected)


def test_drag_coefficient_is_held_flat_outside_the_table() -> None:
    """Below the first node and above the last the coefficient stops changing."""
    assert drag_coefficient(-1.0) == CD_TABLE[0]
    assert drag_coefficient(0.0) == CD_TABLE[0]
    assert drag_coefficient(MACH_TABLE[-1] + 20.0) == CD_TABLE[-1]


def test_the_drag_coefficient_peaks_just_above_mach_one() -> None:
    """The transonic rise is where a slender body pays its wave drag."""
    peak_mach = max(MACH_TABLE, key=drag_coefficient)
    assert 1.0 <= peak_mach <= 1.3
    assert drag_coefficient(peak_mach) > 2.0 * drag_coefficient(0.5)


def test_drag_scales_with_area_and_with_the_drag_multiplier() -> None:
    """Drag is linear in reference area and in the sensitivity multiplier."""
    base = drag_force_n(0.5, 400.0, 1.2, 10.0)
    assert drag_force_n(0.5, 400.0, 1.2, 20.0) == pytest.approx(2.0 * base)
    assert drag_force_n(0.5, 400.0, 1.2, 10.0, drag_scale=1.5) == pytest.approx(1.5 * base)


def test_drag_is_the_product_of_its_factors() -> None:
    """The drag force equals coefficient times area times dynamic pressure."""
    density, speed, mach, area = 0.7, 320.0, 0.94, 21.2
    expected = drag_coefficient(mach) * area * dynamic_pressure_pa(density, speed)
    assert drag_force_n(density, speed, mach, area) == pytest.approx(expected)
