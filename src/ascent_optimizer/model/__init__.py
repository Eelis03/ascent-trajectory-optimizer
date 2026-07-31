"""Physical models: atmosphere, aerodynamics, gravity and the vehicle.

Everything in this layer is a pure function of its arguments or an immutable
record. Nothing here reads a file, writes a file, or draws a figure.
"""

from ascent_optimizer.model.aerodynamics import (
    drag_coefficient,
    drag_force_n,
    dynamic_pressure_pa,
)
from ascent_optimizer.model.atmosphere import (
    AtmosphereSample,
    atmosphere_sample,
    pressure_temperature_density_sound,
)
from ascent_optimizer.model.constants import (
    EARTH_GRAVITATIONAL_PARAMETER,
    EARTH_RADIUS_M,
    EARTH_ROTATION_RATE_RAD_S,
    SEA_LEVEL_PRESSURE_PA,
    STANDARD_GRAVITY_M_S2,
)
from ascent_optimizer.model.gravity import gravitational_acceleration
from ascent_optimizer.model.reference import (
    FALCON_9_BLOCK_5,
    FALCON_9_PUBLISHED,
    PublishedPerformance,
    falcon_9_block_5,
)
from ascent_optimizer.model.vehicle import LaunchVehicle, Stage

__all__ = [
    "EARTH_GRAVITATIONAL_PARAMETER",
    "EARTH_RADIUS_M",
    "EARTH_ROTATION_RATE_RAD_S",
    "FALCON_9_BLOCK_5",
    "FALCON_9_PUBLISHED",
    "SEA_LEVEL_PRESSURE_PA",
    "STANDARD_GRAVITY_M_S2",
    "AtmosphereSample",
    "LaunchVehicle",
    "PublishedPerformance",
    "Stage",
    "atmosphere_sample",
    "drag_coefficient",
    "drag_force_n",
    "dynamic_pressure_pa",
    "falcon_9_block_5",
    "gravitational_acceleration",
    "pressure_temperature_density_sound",
]
