"""Planar ascent dynamics over a spherical rotating Earth.

The state is integrated in Earth-centred inertial planar polar coordinates. With
``v_r`` and ``v_t`` the radial and transverse components of the inertial velocity
and ``a_r``, ``a_t`` the components of the applied specific force,

    dr/dt   = v_r
    dth/dt  = v_t / r
    dv_r/dt = a_r - mu/r^2 + v_t^2 / r
    dv_t/dt = a_t - v_r v_t / r
    dm/dt   = -mdot

Five further components integrate the delta-v budget alongside the trajectory, so
that the budget carries the same order of accuracy as the state and closes to the
truncation error of the scheme rather than to a separate quadrature error.

The budget is written in the Earth-relative frame, which is the frame launch
vehicle delta-v budgets are conventionally quoted in. Writing the rate of change
of relative speed ``|u|`` in that frame gives

    d|u|/dt = (F/m) cos(alpha) - D/m - g sin(gamma) + omega^2 r sin(gamma)

where ``alpha`` is the angle between the thrust and the relative velocity and
``gamma`` is the relative flight path angle. The Coriolis term drops out because
it is perpendicular to the relative velocity and therefore cannot change its
magnitude. Integrating each term gives

    ideal = delivered + gravity loss + drag loss + steering loss - rotation credit

which is the identity ``tests/test_budget.py`` checks.

The Earth rotation is carried into the plane as an effective rate
``omega cos(i)``. That is exact for a due east launch from a site whose latitude
equals the target inclination, which is the case modelled. See
docs/design-notes.md for what the planar assumption costs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Final

from ascent_optimizer.algorithm.state import FlightState
from ascent_optimizer.model.aerodynamics import drag_force_n
from ascent_optimizer.model.atmosphere import pressure_temperature_density_sound
from ascent_optimizer.model.constants import (
    EARTH_GRAVITATIONAL_PARAMETER,
    EARTH_RADIUS_M,
)
from ascent_optimizer.pipeline.phases import Phase

__all__ = [
    "DOWNRANGE_ANGLE",
    "DRAG_LOSS",
    "GRAVITY_LOSS",
    "IDEAL_DELTA_V",
    "MASS",
    "RADIAL_VELOCITY",
    "RADIUS",
    "ROTATION_CREDIT",
    "STATE_SIZE",
    "STEERING_LOSS",
    "TRANSVERSE_VELOCITY",
    "PhysicsOptions",
    "State",
    "derivative",
    "flight_state",
]

RADIUS: Final[int] = 0
DOWNRANGE_ANGLE: Final[int] = 1
RADIAL_VELOCITY: Final[int] = 2
TRANSVERSE_VELOCITY: Final[int] = 3
MASS: Final[int] = 4
IDEAL_DELTA_V: Final[int] = 5
GRAVITY_LOSS: Final[int] = 6
DRAG_LOSS: Final[int] = 7
STEERING_LOSS: Final[int] = 8
ROTATION_CREDIT: Final[int] = 9
STATE_SIZE: Final[int] = 10

# The augmented state, laid out in the order of the index constants above. It is
# a plain tuple of floats rather than an array because the right-hand side is
# scalar arithmetic and the whole vector is only ten entries long; a NumPy array
# of that length costs more to allocate than the arithmetic it would vectorise.
State = tuple[float, ...]

# Below this relative speed the direction of the relative velocity is not
# defined. The only point on an ascent where that holds is release, where the
# vehicle is about to move along its thrust vector, so the thrust direction is
# used instead. Choosing a value near the double precision noise floor confines
# the substitution to the release point itself.
_MIN_RELATIVE_SPEED_M_S: Final[float] = 1e-9


@dataclass(frozen=True, slots=True)
class PhysicsOptions:
    """Switches on the force model, used by the tests and the sensitivity study."""

    rotation_rate_rad_s: float
    reference_area_m2: float
    drag_scale: float = 1.0
    gravity_enabled: bool = True
    drag_enabled: bool = True
    vacuum_ambient: bool = False


def flight_state(time_s: float, y: State) -> FlightState:
    """Return the guidance-visible flight state for an integrator state vector.

    Args:
        time_s: Time since liftoff.
        y: Integrator state vector.

    Returns:
        The corresponding :class:`~ascent_optimizer.algorithm.state.FlightState`.
    """
    return FlightState(
        time_s=time_s,
        radius_m=y[RADIUS],
        downrange_angle_rad=y[DOWNRANGE_ANGLE],
        radial_velocity_m_s=y[RADIAL_VELOCITY],
        transverse_velocity_m_s=y[TRANSVERSE_VELOCITY],
        mass_kg=y[MASS],
    )


def derivative(time_s: float, y: State, phase: Phase, options: PhysicsOptions) -> State:
    """Return the time derivative of the augmented state vector.

    Args:
        time_s: Time since liftoff.
        y: Augmented state: radius, downrange angle, radial and transverse
            inertial velocity, mass, then the five budget accumulators.
        phase: The flight phase in force, giving the thrusting stage and the
            guidance law.
        options: Force model switches.

    Returns:
        The derivative of every component, in the same order.
    """
    radius = y[RADIUS]
    radial_velocity = y[RADIAL_VELOCITY]
    transverse_velocity = y[TRANSVERSE_VELOCITY]
    mass = y[MASS]

    pressure, _, density, speed_of_sound = pressure_temperature_density_sound(
        radius - EARTH_RADIUS_M
    )
    if options.vacuum_ambient:
        pressure = 0.0
        density = 0.0
    if not options.drag_enabled:
        density = 0.0

    pitch = phase.guidance.pitch_angle_rad(flight_state(time_s, y))
    sin_pitch = math.sin(pitch)
    cos_pitch = math.cos(pitch)

    if phase.stage is None:
        thrust = 0.0
        mass_flow = 0.0
    else:
        thrust = phase.stage.thrust_n(pressure)
        mass_flow = phase.stage.mass_flow_kg_s

    relative_radial = radial_velocity
    relative_transverse = transverse_velocity - options.rotation_rate_rad_s * radius
    relative_speed = math.hypot(relative_radial, relative_transverse)

    if relative_speed > _MIN_RELATIVE_SPEED_M_S:
        unit_radial = relative_radial / relative_speed
        unit_transverse = relative_transverse / relative_speed
        drag = drag_force_n(
            density,
            relative_speed,
            relative_speed / speed_of_sound,
            options.reference_area_m2,
            options.drag_scale,
        )
    else:
        unit_radial = sin_pitch
        unit_transverse = cos_pitch
        drag = 0.0

    force_radial = thrust * sin_pitch - drag * unit_radial
    force_transverse = thrust * cos_pitch - drag * unit_transverse
    gravity = EARTH_GRAVITATIONAL_PARAMETER / (radius * radius) if options.gravity_enabled else 0.0

    thrust_acceleration = thrust / mass
    cos_attack = sin_pitch * unit_radial + cos_pitch * unit_transverse
    rotation_rate = options.rotation_rate_rad_s

    return (
        radial_velocity,
        transverse_velocity / radius,
        force_radial / mass - gravity + transverse_velocity * transverse_velocity / radius,
        force_transverse / mass - radial_velocity * transverse_velocity / radius,
        -mass_flow,
        thrust_acceleration,
        gravity * unit_radial,
        drag / mass,
        thrust_acceleration * (1.0 - cos_attack),
        rotation_rate * rotation_rate * radius * unit_radial,
    )
