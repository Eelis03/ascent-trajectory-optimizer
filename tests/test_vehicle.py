"""Tier 1: the vehicle propulsion and mass model."""

from __future__ import annotations

import pytest

from ascent_optimizer.model.constants import SEA_LEVEL_PRESSURE_PA, STANDARD_GRAVITY_M_S2
from ascent_optimizer.model.reference import FALCON_9_PUBLISHED
from ascent_optimizer.model.vehicle import LaunchVehicle, Stage


def make_stage(**overrides: float | str) -> Stage:
    """Build a stage with plausible defaults, overriding named fields."""
    fields: dict[str, float | str] = {
        "name": "test stage",
        "dry_mass_kg": 5000.0,
        "propellant_mass_kg": 100000.0,
        "vacuum_thrust_n": 1.0e6,
        "vacuum_specific_impulse_s": 340.0,
        "sea_level_specific_impulse_s": 300.0,
    }
    fields.update(overrides)
    return Stage(**fields)  # type: ignore[arg-type]


def test_mass_flow_is_consistent_with_both_specific_impulses() -> None:
    """One mass flow rate serves both the vacuum and sea level operating points."""
    stage = make_stage()
    assert stage.mass_flow_kg_s == pytest.approx(
        stage.vacuum_thrust_n / (STANDARD_GRAVITY_M_S2 * stage.vacuum_specific_impulse_s)
    )
    assert stage.mass_flow_kg_s == pytest.approx(
        stage.sea_level_thrust_n / (STANDARD_GRAVITY_M_S2 * stage.sea_level_specific_impulse_s)
    )


def test_thrust_at_the_two_reference_pressures() -> None:
    """The nozzle relation reproduces the vacuum and sea level thrusts exactly."""
    stage = make_stage()
    assert stage.thrust_n(0.0) == pytest.approx(stage.vacuum_thrust_n)
    assert stage.thrust_n(SEA_LEVEL_PRESSURE_PA) == pytest.approx(stage.sea_level_thrust_n)


def test_specific_impulse_at_the_two_reference_pressures() -> None:
    """Specific impulse follows thrust through the constant mass flow rate."""
    stage = make_stage()
    assert stage.specific_impulse_s(0.0) == pytest.approx(stage.vacuum_specific_impulse_s)
    assert stage.specific_impulse_s(SEA_LEVEL_PRESSURE_PA) == pytest.approx(
        stage.sea_level_specific_impulse_s
    )


def test_thrust_falls_linearly_with_ambient_pressure() -> None:
    """Half the sea level pressure gives the mean of the two reference thrusts."""
    stage = make_stage()
    midpoint = stage.thrust_n(0.5 * SEA_LEVEL_PRESSURE_PA)
    assert midpoint == pytest.approx(0.5 * (stage.vacuum_thrust_n + stage.sea_level_thrust_n))


def test_burn_time_consumes_exactly_the_propellant_loaded() -> None:
    """Mass flow times burn time is the propellant mass."""
    stage = make_stage()
    assert stage.mass_flow_kg_s * stage.burn_time_s == pytest.approx(stage.propellant_mass_kg)
    assert stage.gross_mass_kg == stage.dry_mass_kg + stage.propellant_mass_kg


@pytest.mark.parametrize(
    "overrides",
    [
        {"dry_mass_kg": 0.0},
        {"propellant_mass_kg": -1.0},
        {"vacuum_thrust_n": 0.0},
        {"vacuum_specific_impulse_s": -10.0},
        {"sea_level_specific_impulse_s": 0.0},
    ],
)
def test_non_positive_stage_fields_are_rejected(overrides: dict[str, float]) -> None:
    """Every mass, thrust and specific impulse must be positive."""
    with pytest.raises(ValueError):
        make_stage(**overrides)


def test_sea_level_specific_impulse_above_vacuum_is_rejected() -> None:
    """A nozzle cannot do better in air than in vacuum."""
    with pytest.raises(ValueError, match="exceeds the vacuum value"):
        make_stage(sea_level_specific_impulse_s=400.0, vacuum_specific_impulse_s=340.0)


def test_a_single_stage_vehicle_is_rejected() -> None:
    """The staged model needs at least two stages."""
    with pytest.raises(ValueError, match="at least two stages"):
        LaunchVehicle(
            name="single",
            stages=(make_stage(),),
            reference_area_m2=10.0,
            fairing_mass_kg=100.0,
            fairing_jettison_time_s=200.0,
            stage_separation_coast_s=4.0,
        )


def test_liftoff_mass_is_the_stack_plus_the_payload(reference_vehicle: LaunchVehicle) -> None:
    """Liftoff mass adds the payload to every stage and the fairing."""
    expected = sum(stage.gross_mass_kg for stage in reference_vehicle.stages)
    expected += reference_vehicle.fairing_mass_kg
    assert reference_vehicle.stack_mass_kg == pytest.approx(expected)
    assert reference_vehicle.liftoff_mass_kg(20000.0) == pytest.approx(expected + 20000.0)


def test_derived_sea_level_thrust_agrees_with_the_published_figure(
    reference_vehicle: LaunchVehicle,
) -> None:
    """The implied sea level thrust is within 3 percent of the published value.

    The model takes mass flow from the vacuum thrust and vacuum specific impulse,
    then derives the sea level thrust from the sea level specific impulse. The
    four published numbers are each rounded to three significant figures, and
    they are not exactly self-consistent: the derived sea level thrust is
    7.460 MN against a published 7.607 MN, a difference of 1.9 percent. The
    tolerance is set at 3 percent, which is the rounding of the published data
    with margin, and the actual difference is reported in the README.
    """
    derived = reference_vehicle.stages[0].sea_level_thrust_n
    published = FALCON_9_PUBLISHED.first_stage_sea_level_thrust_n
    assert abs(derived - published) / published < 0.03
