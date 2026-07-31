"""Trajectory integration, producing a structured trace.

``simulate`` walks the phase schedule, integrates the augmented state, and
records one sample per substep plus the terminal point. The trace is the only
thing downstream analysis reads; nothing in this module formats text or draws.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Final

import numpy as np
from numpy.typing import NDArray

from ascent_optimizer.model.aerodynamics import drag_force_n, dynamic_pressure_pa
from ascent_optimizer.model.atmosphere import pressure_temperature_density_sound
from ascent_optimizer.model.constants import EARTH_RADIUS_M, STANDARD_GRAVITY_M_S2
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import (
    DOWNRANGE_ANGLE,
    DRAG_LOSS,
    GRAVITY_LOSS,
    IDEAL_DELTA_V,
    MASS,
    RADIAL_VELOCITY,
    RADIUS,
    ROTATION_CREDIT,
    STEERING_LOSS,
    TRANSVERSE_VELOCITY,
    PhysicsOptions,
    State,
    derivative,
    flight_state,
)
from ascent_optimizer.pipeline.integrator import rk4_step, substep_count
from ascent_optimizer.pipeline.phases import AscentParameters, Phase, build_phases

__all__ = ["TrajectoryTrace", "simulate", "simulate_phases"]

Array = NDArray[np.float64]

_MIN_SPEED_M_S: Final[float] = 1e-9


@dataclass(frozen=True, slots=True)
class TrajectoryTrace:
    """A recorded ascent.

    Every array holds one entry per recorded sample, in flight order. The five
    budget arrays are cumulative from liftoff.
    """

    time_s: Array
    radius_m: Array
    downrange_angle_rad: Array
    radial_velocity_m_s: Array
    transverse_velocity_m_s: Array
    mass_kg: Array
    dynamic_pressure_pa: Array
    mach: Array
    thrust_n: Array
    drag_n: Array
    load_factor_g: Array
    pitch_angle_rad: Array
    angle_of_attack_rad: Array
    ideal_delta_v_m_s: Array
    gravity_loss_m_s: Array
    drag_loss_m_s: Array
    steering_loss_m_s: Array
    rotation_credit_m_s: Array
    phase_index: NDArray[np.int64]
    phase_names: tuple[str, ...]
    rotation_rate_rad_s: float
    impacted: bool

    @property
    def altitude_m(self) -> Array:
        """Geometric altitude above the reference sphere at every sample."""
        return self.radius_m - EARTH_RADIUS_M

    @property
    def inertial_speed_m_s(self) -> Array:
        """Magnitude of the inertial velocity at every sample."""
        return np.hypot(self.radial_velocity_m_s, self.transverse_velocity_m_s)

    @property
    def relative_speed_m_s(self) -> Array:
        """Speed relative to the co-rotating atmosphere at every sample."""
        transverse = self.transverse_velocity_m_s - self.rotation_rate_rad_s * self.radius_m
        return np.hypot(self.radial_velocity_m_s, transverse)

    @property
    def max_dynamic_pressure_pa(self) -> float:
        """Peak dynamic pressure over the ascent."""
        return float(np.max(self.dynamic_pressure_pa))

    @property
    def max_load_factor_g(self) -> float:
        """Peak axial load factor over the ascent."""
        return float(np.max(self.load_factor_g))

    @property
    def final_radius_m(self) -> float:
        """Radius at the last sample."""
        return float(self.radius_m[-1])

    @property
    def final_radial_velocity_m_s(self) -> float:
        """Radial velocity at the last sample."""
        return float(self.radial_velocity_m_s[-1])

    @property
    def final_transverse_velocity_m_s(self) -> float:
        """Transverse inertial velocity at the last sample."""
        return float(self.transverse_velocity_m_s[-1])

    @property
    def final_mass_kg(self) -> float:
        """Mass at the last sample."""
        return float(self.mass_kg[-1])

    @property
    def delivered_delta_v_m_s(self) -> float:
        """Gain in Earth-relative speed from liftoff to the last sample."""
        relative = self.relative_speed_m_s
        return float(relative[-1] - relative[0])

    def phase_end_index(self, name: str) -> int:
        """Return the index of the first sample recorded after a named phase.

        Because samples are recorded at the start of every substep, the sample
        immediately after the last substep of a phase is the state at the phase
        boundary itself.

        Args:
            name: Phase name, as given in :attr:`phase_names`.

        Returns:
            An index into every array of the trace. If the flight ended before
            the phase completed, the index of the last sample is returned.

        Raises:
            ValueError: If no phase of that name exists in the schedule.
        """
        if name not in self.phase_names:
            raise ValueError(f"no phase named {name!r} in {self.phase_names}")
        target = self.phase_names.index(name)
        matches = np.flatnonzero(self.phase_index == target)
        last = len(self.time_s) - 1
        if matches.size == 0:
            return last
        return int(min(int(matches[-1]) + 1, last))


def _diagnostics(
    time_s: float, y: State, phase: Phase, options: PhysicsOptions
) -> tuple[float, float, float, float, float, float, float]:
    """Return ``(q, mach, thrust, drag, load factor, pitch, angle of attack)``."""
    radius = y[RADIUS]
    pressure, _, density, speed_of_sound = pressure_temperature_density_sound(
        radius - EARTH_RADIUS_M
    )
    if options.vacuum_ambient:
        pressure = 0.0
        density = 0.0
    if not options.drag_enabled:
        density = 0.0

    pitch = phase.guidance.pitch_angle_rad(flight_state(time_s, y))
    thrust = 0.0 if phase.stage is None else phase.stage.thrust_n(pressure)

    relative_radial = y[RADIAL_VELOCITY]
    relative_transverse = y[TRANSVERSE_VELOCITY] - options.rotation_rate_rad_s * radius
    relative_speed = math.hypot(relative_radial, relative_transverse)
    mach = relative_speed / speed_of_sound
    q = dynamic_pressure_pa(density, relative_speed)

    if relative_speed > _MIN_SPEED_M_S:
        drag = drag_force_n(
            density, relative_speed, mach, options.reference_area_m2, options.drag_scale
        )
        cos_attack = (
            math.sin(pitch) * relative_radial + math.cos(pitch) * relative_transverse
        ) / relative_speed
    else:
        drag = 0.0
        cos_attack = 1.0

    load_factor = (thrust - drag) / (y[MASS] * STANDARD_GRAVITY_M_S2)
    attack = math.acos(min(1.0, max(-1.0, cos_attack)))
    return q, mach, thrust, drag, load_factor, pitch, attack


def simulate_phases(
    phases: tuple[Phase, ...],
    initial_mass_kg: float,
    options: PhysicsOptions,
    time_step_s: float,
    initial_radius_m: float = EARTH_RADIUS_M,
) -> TrajectoryTrace:
    """Integrate a phase schedule from rest on the surface.

    Args:
        phases: Phase schedule in flight order.
        initial_mass_kg: Mass on the pad.
        options: Force model switches, including the in-plane rotation rate.
        time_step_s: Target integration step. Each phase uses the largest step no
            greater than this that divides its duration a whole number of times.
        initial_radius_m: Launch radius, by default the surface of the reference
            sphere.

    Returns:
        The recorded trajectory.

    Raises:
        ValueError: If the initial mass or the step size is not positive.
    """
    if initial_mass_kg <= 0.0:
        raise ValueError(f"initial mass must be positive, got {initial_mass_kg}")
    if time_step_s <= 0.0:
        raise ValueError(f"time step must be positive, got {time_step_s}")

    y: State = (
        initial_radius_m,
        0.0,
        0.0,
        options.rotation_rate_rad_s * initial_radius_m,
        initial_mass_kg,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    )
    time_s = 0.0
    impacted = False

    samples: list[tuple[float, State, int]] = []
    for index, phase in enumerate(phases):
        steps = substep_count(phase.duration_s, time_step_s)
        step = phase.duration_s / steps

        def rhs(t: float, state: State, bound_phase: Phase = phase) -> State:
            return derivative(t, state, bound_phase, options)

        for _ in range(steps):
            samples.append((time_s, y, index))
            y = rk4_step(rhs, time_s, y, step)
            time_s += step
            if y[RADIUS] <= EARTH_RADIUS_M:
                impacted = True
                break
        if impacted:
            break
        if phase.mass_drop_kg > 0.0:
            y = _drop_mass(y, phase.mass_drop_kg)
    last_index = min(len(phases) - 1, samples[-1][2] if samples else 0)
    samples.append((time_s, y, last_index))

    return _build_trace(samples, phases, options, impacted)


def _drop_mass(y: State, mass_drop_kg: float) -> State:
    return (
        y[RADIUS],
        y[DOWNRANGE_ANGLE],
        y[RADIAL_VELOCITY],
        y[TRANSVERSE_VELOCITY],
        y[MASS] - mass_drop_kg,
        y[IDEAL_DELTA_V],
        y[GRAVITY_LOSS],
        y[DRAG_LOSS],
        y[STEERING_LOSS],
        y[ROTATION_CREDIT],
    )


def _build_trace(
    samples: list[tuple[float, State, int]],
    phases: tuple[Phase, ...],
    options: PhysicsOptions,
    impacted: bool,
) -> TrajectoryTrace:
    count = len(samples)
    times = np.empty(count, dtype=np.float64)
    state = np.empty((count, 10), dtype=np.float64)
    extras = np.empty((count, 7), dtype=np.float64)
    indices = np.empty(count, dtype=np.int64)

    for row, (time_s, y, phase_index) in enumerate(samples):
        times[row] = time_s
        state[row, :] = y
        indices[row] = phase_index
        extras[row, :] = _diagnostics(time_s, y, phases[phase_index], options)

    return TrajectoryTrace(
        time_s=times,
        radius_m=state[:, RADIUS],
        downrange_angle_rad=state[:, DOWNRANGE_ANGLE],
        radial_velocity_m_s=state[:, RADIAL_VELOCITY],
        transverse_velocity_m_s=state[:, TRANSVERSE_VELOCITY],
        mass_kg=state[:, MASS],
        dynamic_pressure_pa=extras[:, 0],
        mach=extras[:, 1],
        thrust_n=extras[:, 2],
        drag_n=extras[:, 3],
        load_factor_g=extras[:, 4],
        pitch_angle_rad=extras[:, 5],
        angle_of_attack_rad=extras[:, 6],
        ideal_delta_v_m_s=state[:, IDEAL_DELTA_V],
        gravity_loss_m_s=state[:, GRAVITY_LOSS],
        drag_loss_m_s=state[:, DRAG_LOSS],
        steering_loss_m_s=state[:, STEERING_LOSS],
        rotation_credit_m_s=state[:, ROTATION_CREDIT],
        phase_index=indices,
        phase_names=tuple(phase.name for phase in phases),
        rotation_rate_rad_s=options.rotation_rate_rad_s,
        impacted=impacted,
    )


def simulate(
    vehicle: LaunchVehicle,
    parameters: AscentParameters,
    options: PhysicsOptions,
    time_step_s: float,
) -> TrajectoryTrace:
    """Integrate one ascent of ``vehicle`` under ``parameters``.

    Args:
        vehicle: The launch vehicle.
        parameters: Free parameters of the ascent, including the payload mass.
        options: Force model switches, including the in-plane rotation rate.
        time_step_s: Target integration step in seconds.

    Returns:
        The recorded trajectory.
    """
    phases = build_phases(vehicle, parameters, options.rotation_rate_rad_s)
    return simulate_phases(
        phases,
        vehicle.liftoff_mass_kg(parameters.payload_mass_kg),
        options,
        time_step_s,
    )
