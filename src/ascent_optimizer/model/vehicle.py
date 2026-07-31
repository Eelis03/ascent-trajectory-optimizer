"""Launch vehicle mass and propulsion model.

A stage is described by its dry mass, its usable propellant mass, its vacuum
thrust and its specific impulse at vacuum and at sea level. Thrust and specific
impulse both depend on ambient pressure through the single nozzle relation

    F(p) = F_vac - A_e p

which follows from integrating the pressure over the nozzle exit plane. The mass
flow rate is constant, so the effective exit area is fixed by the two published
specific impulses:

    mdot = F_vac / (g0 Isp_vac),  F_sl = mdot g0 Isp_sl,  A_e = (F_vac - F_sl)/p_sl

Deriving A_e this way rather than taking the published sea level thrust means the
four published numbers are used consistently. The residual disagreement with the
published sea level thrust is reported in the README as a model check.

Reference:
    Sutton, G. P. and Biblarz, O., "Rocket Propulsion Elements", 9th ed., Wiley,
    2017, section 3.3, equations 3-29 and 3-31. ISBN 978-1-118-75388-0.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Final

from ascent_optimizer.model.constants import SEA_LEVEL_PRESSURE_PA, STANDARD_GRAVITY_M_S2

__all__ = ["LaunchVehicle", "Stage"]

_MIN_POSITIVE: Final[float] = 0.0


@dataclass(frozen=True, slots=True)
class Stage:
    """One propulsive stage of a launch vehicle."""

    name: str
    dry_mass_kg: float
    propellant_mass_kg: float
    vacuum_thrust_n: float
    vacuum_specific_impulse_s: float
    sea_level_specific_impulse_s: float

    def __post_init__(self) -> None:
        """Reject physically impossible stage definitions.

        Raises:
            ValueError: If any mass, thrust or specific impulse is non-positive,
                or if the sea level specific impulse exceeds the vacuum value.
        """
        for field, value in (
            ("dry_mass_kg", self.dry_mass_kg),
            ("propellant_mass_kg", self.propellant_mass_kg),
            ("vacuum_thrust_n", self.vacuum_thrust_n),
            ("vacuum_specific_impulse_s", self.vacuum_specific_impulse_s),
            ("sea_level_specific_impulse_s", self.sea_level_specific_impulse_s),
        ):
            if value <= _MIN_POSITIVE:
                raise ValueError(f"{self.name}: {field} must be positive, got {value}")
        if self.sea_level_specific_impulse_s > self.vacuum_specific_impulse_s:
            raise ValueError(
                f"{self.name}: sea level specific impulse "
                f"{self.sea_level_specific_impulse_s} s exceeds the vacuum value "
                f"{self.vacuum_specific_impulse_s} s"
            )

    @property
    def gross_mass_kg(self) -> float:
        """Dry mass plus usable propellant."""
        return self.dry_mass_kg + self.propellant_mass_kg

    @property
    def mass_flow_kg_s(self) -> float:
        """Propellant mass flow rate, constant over the burn."""
        return self.vacuum_thrust_n / (STANDARD_GRAVITY_M_S2 * self.vacuum_specific_impulse_s)

    @property
    def sea_level_thrust_n(self) -> float:
        """Thrust at the standard sea level pressure, implied by the two impulses."""
        return self.mass_flow_kg_s * STANDARD_GRAVITY_M_S2 * self.sea_level_specific_impulse_s

    @property
    def nozzle_exit_area_m2(self) -> float:
        """Effective nozzle exit area implied by the thrust difference."""
        return (self.vacuum_thrust_n - self.sea_level_thrust_n) / SEA_LEVEL_PRESSURE_PA

    @property
    def burn_time_s(self) -> float:
        """Time to consume the usable propellant at the constant mass flow rate."""
        return self.propellant_mass_kg / self.mass_flow_kg_s

    def thrust_n(self, ambient_pressure_pa: float) -> float:
        """Return the thrust at an ambient pressure.

        Args:
            ambient_pressure_pa: Static pressure of the surrounding air, in Pa.

        Returns:
            Thrust in N. The result is clamped at zero, which only matters for
            pressures far above sea level that this model never reaches.
        """
        thrust = self.vacuum_thrust_n - self.nozzle_exit_area_m2 * ambient_pressure_pa
        return thrust if thrust > 0.0 else 0.0

    def specific_impulse_s(self, ambient_pressure_pa: float) -> float:
        """Return the specific impulse at an ambient pressure.

        Args:
            ambient_pressure_pa: Static pressure of the surrounding air, in Pa.

        Returns:
            Specific impulse in seconds, consistent with :meth:`thrust_n` through
            the constant mass flow rate.
        """
        return self.thrust_n(ambient_pressure_pa) / (self.mass_flow_kg_s * STANDARD_GRAVITY_M_S2)


@dataclass(frozen=True, slots=True)
class LaunchVehicle:
    """A staged launch vehicle with a jettisonable payload fairing."""

    name: str
    stages: tuple[Stage, ...]
    reference_area_m2: float
    fairing_mass_kg: float
    fairing_jettison_time_s: float
    stage_separation_coast_s: float

    def __post_init__(self) -> None:
        """Reject malformed vehicle definitions.

        Raises:
            ValueError: If the vehicle has fewer than two stages, or if any of
                the area, mass or timing fields is negative.
        """
        if len(self.stages) < 2:
            raise ValueError(f"{self.name}: a staged vehicle needs at least two stages")
        if self.reference_area_m2 <= 0.0:
            raise ValueError(f"{self.name}: reference area must be positive")
        for field, value in (
            ("fairing_mass_kg", self.fairing_mass_kg),
            ("fairing_jettison_time_s", self.fairing_jettison_time_s),
            ("stage_separation_coast_s", self.stage_separation_coast_s),
        ):
            if value < 0.0:
                raise ValueError(f"{self.name}: {field} must not be negative, got {value}")

    @property
    def stack_mass_kg(self) -> float:
        """Mass of every stage plus the fairing, excluding the payload."""
        return sum(stage.gross_mass_kg for stage in self.stages) + self.fairing_mass_kg

    def liftoff_mass_kg(self, payload_mass_kg: float) -> float:
        """Return the mass on the pad for a given payload.

        Args:
            payload_mass_kg: Payload mass in kg.

        Returns:
            Total liftoff mass in kg.
        """
        return self.stack_mass_kg + payload_mass_kg
