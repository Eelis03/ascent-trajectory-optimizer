"""Reference launch vehicle built from published specifications.

The reference vehicle is the Falcon 9 Block 5 in its expendable configuration,
chosen because its propulsion figures, dimensions and payload capability are all
published, so the model output can be checked against a real number.

Two classes of source are used and they are not of equal quality:

Primary, published by the operator:
    SpaceX, "Falcon User's Guide", revision of September 2021. Gives the sea
    level and vacuum thrust of the first stage (7 607 kN and 8 227 kN), the
    vacuum thrust of the second stage (981 kN), the fairing outside diameter
    (5.2 m), the total vehicle mass (549 054 kg) and the payload capability to
    low Earth orbit (22 800 kg). The revision used is archived at
    https://snebulos.mit.edu/projects/reference/commercial/falcon-users-guide-2021-09.pdf

Secondary, third-party estimates:
    Kyle, E., "SpaceX Falcon 9 v1.2 Data Sheet", Space Launch Report, 2018.
    Gives the stage gross and empty masses and the engine specific impulses.
    SpaceX does not publish a stage mass breakdown, so these are estimates and
    are treated as such in the results.
    https://web.archive.org/web/2021/http://www.spacelaunchreport.com/falcon9ft.html

The specific impulses used here (282 s and 311 s for the Merlin 1D, 348 s for the
Merlin Vacuum) are the values quoted in both sources.

The path constraint limits are not taken from either source. Neither publishes a
maximum dynamic pressure, and the payload load factor in the user's guide is
given as a mission-specific envelope rather than a single number. Both limits are
therefore modelling assumptions and are documented as such on
:class:`~ascent_optimizer.pipeline.ascent_problem.AscentConstraints`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Final

from ascent_optimizer.model.vehicle import LaunchVehicle, Stage

__all__ = [
    "FALCON_9_BLOCK_5",
    "FALCON_9_PUBLISHED",
    "PublishedPerformance",
    "falcon_9_block_5",
]

# Falcon 9 fairing outside diameter, the maximum frontal dimension of the stack.
_FAIRING_DIAMETER_M: Final[float] = 5.2


@dataclass(frozen=True, slots=True)
class PublishedPerformance:
    """Published figures the model is compared against."""

    vehicle_name: str
    payload_mass_kg: float
    orbit_description: str
    first_stage_sea_level_thrust_n: float
    liftoff_mass_kg: float
    source: str


FALCON_9_PUBLISHED: Final[PublishedPerformance] = PublishedPerformance(
    vehicle_name="Falcon 9 Block 5",
    payload_mass_kg=22800.0,
    orbit_description="low Earth orbit, 28.5 degree inclination, expendable",
    first_stage_sea_level_thrust_n=7.607e6,
    liftoff_mass_kg=549054.0,
    source="SpaceX, Falcon User's Guide, September 2021",
)


def falcon_9_block_5() -> LaunchVehicle:
    """Build the reference vehicle from the published specifications.

    Returns:
        A :class:`~ascent_optimizer.model.vehicle.LaunchVehicle` for the
        expendable Falcon 9 Block 5.
    """
    first_stage = Stage(
        name="Falcon 9 first stage",
        dry_mass_kg=22200.0,
        propellant_mass_kg=410900.0,
        vacuum_thrust_n=8.227e6,
        vacuum_specific_impulse_s=311.0,
        sea_level_specific_impulse_s=282.0,
    )
    # The Merlin Vacuum has a nozzle sized for vacuum and is never ignited below
    # about 60 km, where the ambient pressure is under 0.03 percent of sea level.
    # Its sea level specific impulse is therefore not a meaningful quantity and is
    # set equal to the vacuum value; the resulting thrust error at ignition is
    # below one part in three thousand.
    second_stage = Stage(
        name="Falcon 9 second stage",
        dry_mass_kg=4000.0,
        propellant_mass_kg=107500.0,
        vacuum_thrust_n=0.981e6,
        vacuum_specific_impulse_s=348.0,
        sea_level_specific_impulse_s=348.0,
    )
    return LaunchVehicle(
        name="Falcon 9 Block 5 (expendable)",
        stages=(first_stage, second_stage),
        reference_area_m2=0.25 * math.pi * _FAIRING_DIAMETER_M**2,
        fairing_mass_kg=1700.0,
        fairing_jettison_time_s=195.0,
        stage_separation_coast_s=4.0,
    )


FALCON_9_BLOCK_5: Final[LaunchVehicle] = falcon_9_block_5()
