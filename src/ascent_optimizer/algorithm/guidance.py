"""Guidance laws for the ascent.

Every law returns a commanded thrust pitch angle, measured from the local
horizontal in the orbit plane and positive toward the zenith. The equations of
motion resolve it into radial and transverse components. No law here integrates
anything, opens a file, or draws a figure.

A gravity turn ascent is three laws in succession, and each one owns a flight
phase of its own rather than being selected by a branch inside a single law. That
matters for accuracy: switching law inside a phase puts a step discontinuity in
the right-hand side at a time that does not coincide with an integrator step
boundary, which drops the scheme to first order. Measured on this problem, that
one branch cost three orders of convergence. Giving each law its own phase puts
every switch exactly on a step boundary and restores the fourth order behaviour.

``VerticalRise`` points the thrust along the local vertical. It is the guidance
for the seconds between release and the pitch kick, during which the vehicle is
too slow for aerodynamic considerations to matter.

``PitchKick`` offsets the thrust from the relative velocity vector by a smooth
bump whose peak is the kick angle. That is what starts the turn. The bump is a
raised sine squared rather than a step, so the trajectory, and therefore the
optimiser objective, is a continuously differentiable function of the kick angle.
That matters because the gradients are taken by finite differences.

``ZeroLiftTurn`` points the thrust along the relative velocity vector exactly, so
the angle of attack is zero and the turn is driven by gravity alone. This is the
gravity turn proper.

``LinearTangentSteering`` implements Lawden's linear tangent law, ``tan(pitch) =
A + B t``. For a flat Earth, uniform gravity, no atmosphere and constant thrust
this is the exact optimal steering programme obtained from the Euler-Lagrange
equations, so it is the natural two-parameter family for the vacuum phase of the
ascent. It is the same family the Space Shuttle powered explicit guidance and its
descendants linearise about.

References:
    Lawden, D. F., "Optimal Trajectories for Space Navigation", Butterworths,
    London, 1963, chapter 3. The linear tangent steering law.
    Culler, G. J. and Fried, B. D., "Universal Gravity Turn Trajectories",
    Journal of Applied Physics, vol. 28, no. 6, 1957, pp. 672-676.
    DOI 10.1063/1.1722828. The gravity turn as a zero-lift ascent.
    McHenry, R. L., Long, A. D., Cockrell, B. F., Thibodeau, J. R. and Brand,
    T. J., "Space Shuttle Ascent Guidance, Navigation and Control", Journal of
    the Astronautical Sciences, vol. 27, no. 1, 1979, pp. 1-38. Powered explicit
    guidance, the operational descendant of the linear tangent law.
    https://ntrs.nasa.gov/citations/19790048206
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Final, Protocol, runtime_checkable

from ascent_optimizer.algorithm.state import FlightState

__all__ = [
    "GuidanceLaw",
    "LinearTangentSteering",
    "PitchKick",
    "VelocityAligned",
    "VerticalRise",
    "ZeroLiftTurn",
]

# Below this relative speed the direction of the relative velocity vector is not
# defined to useful accuracy, so the laws fall back on the local vertical. The
# value is one metre per second, which the vehicle passes within the first second
# of flight.
_MIN_RELATIVE_SPEED_M_S: Final[float] = 1.0

_HALF_PI: Final[float] = 0.5 * math.pi


@runtime_checkable
class GuidanceLaw(Protocol):
    """A rule that maps a flight state to a commanded thrust pitch angle."""

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return the commanded thrust pitch angle above the local horizontal."""
        ...


@dataclass(frozen=True, slots=True)
class VerticalRise:
    """Thrust along the local vertical, independent of the state."""

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return pi/2 for every state.

        Args:
            state: Flight state, unused.

        Returns:
            The commanded pitch angle in radians.
        """
        del state
        return _HALF_PI


@dataclass(frozen=True, slots=True)
class ZeroLiftTurn:
    """Thrust along the relative velocity vector: the gravity turn proper."""

    rotation_rate_rad_s: float

    def relative_flight_path_angle_rad(self, state: FlightState) -> float:
        """Return the angle of the relative velocity above the local horizontal.

        Args:
            state: Current flight state.

        Returns:
            The angle in radians, or pi/2 when the vehicle is at rest relative to
            the atmosphere and the direction is not defined.
        """
        radial, transverse = state.relative_velocity_m_s(self.rotation_rate_rad_s)
        if math.hypot(radial, transverse) < _MIN_RELATIVE_SPEED_M_S:
            return _HALF_PI
        return math.atan2(radial, transverse)

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return the commanded thrust pitch angle.

        Args:
            state: Current flight state.

        Returns:
            Pitch angle above the local horizontal, in radians.
        """
        return self.relative_flight_path_angle_rad(state)


@dataclass(frozen=True, slots=True)
class PitchKick:
    """A smooth offset from the relative velocity vector that starts the turn."""

    kick_time_s: float
    kick_angle_rad: float
    kick_duration_s: float
    rotation_rate_rad_s: float

    def __post_init__(self) -> None:
        """Reject a kick window that is not usable.

        Raises:
            ValueError: If the kick duration is not positive or the kick time is
                negative.
        """
        if self.kick_duration_s <= 0.0:
            raise ValueError(f"kick duration must be positive, got {self.kick_duration_s}")
        if self.kick_time_s < 0.0:
            raise ValueError(f"kick time must not be negative, got {self.kick_time_s}")

    def kick_offset_rad(self, time_s: float) -> float:
        """Return the pitch offset applied to the relative velocity direction.

        The offset is ``kick_angle sin^2(pi tau)`` for ``tau`` in ``[0, 1]`` across
        the kick window and zero outside it. The function and its first derivative
        both vanish at each end of the window, so the commanded attitude enters
        and leaves the kick without a corner.

        Args:
            time_s: Time since liftoff.

        Returns:
            Offset in radians, always non-negative, pitching toward the horizon.
        """
        elapsed = time_s - self.kick_time_s
        if elapsed <= 0.0 or elapsed >= self.kick_duration_s:
            return 0.0
        shape = math.sin(math.pi * elapsed / self.kick_duration_s)
        return self.kick_angle_rad * shape * shape

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return the commanded thrust pitch angle.

        Args:
            state: Current flight state.

        Returns:
            Pitch angle above the local horizontal, in radians.
        """
        turn = ZeroLiftTurn(self.rotation_rate_rad_s)
        return turn.relative_flight_path_angle_rad(state) - self.kick_offset_rad(state.time_s)


@dataclass(frozen=True, slots=True)
class LinearTangentSteering:
    """Lawden's linear tangent law, ``tan(pitch) = intercept + slope (t - epoch)``."""

    intercept: float
    slope_per_s: float
    epoch_s: float

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return the commanded thrust pitch angle.

        Args:
            state: Current flight state.

        Returns:
            Pitch angle above the local horizontal, in radians, in the open
            interval ``(-pi/2, pi/2)`` by construction.
        """
        return math.atan(self.intercept + self.slope_per_s * (state.time_s - self.epoch_s))


@dataclass(frozen=True, slots=True)
class VelocityAligned:
    """Thrust along the inertial velocity vector. Used for unpowered phases."""

    def pitch_angle_rad(self, state: FlightState) -> float:
        """Return the inertial flight path angle.

        Args:
            state: Current flight state.

        Returns:
            Pitch angle above the local horizontal, in radians.
        """
        if state.inertial_speed_m_s < _MIN_RELATIVE_SPEED_M_S:
            return _HALF_PI
        return state.inertial_flight_path_angle_rad
