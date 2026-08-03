"""The flight phase schedule and the parameters that define it.

An ascent is a sequence of phases. Each phase has a duration, a thrusting stage
or none, a guidance law, and a mass that is jettisoned when it ends. Building the
schedule from the free parameters in one place keeps the integrator free of any
knowledge of staging.

The second stage may fly either a single burn to insertion or a burn, coast,
burn sequence. The coast is described by two parameters, its duration and the
duration of the burn that follows it, and both default to zero, so a schedule
built without them is the direct ascent exactly. The same linear tangent
steering law spans both burns from one epoch rather than each burn carrying its
own coefficients: in Lawden's theory the primer vector, whose direction the
thrust follows, evolves continuously through a coast arc, so a single linear
tangent programme across the whole vacuum phase is the restriction of the
optimal control rather than a convenience.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

from ascent_optimizer.algorithm.guidance import (
    GuidanceLaw,
    LinearTangentSteering,
    PitchKick,
    VelocityAligned,
    VerticalRise,
    ZeroLiftTurn,
)
from ascent_optimizer.model.vehicle import LaunchVehicle, Stage

__all__ = ["AscentParameters", "Phase", "build_phases"]


@dataclass(frozen=True, slots=True)
class AscentParameters:
    """The free parameters of one ascent.

    Attributes:
        pitch_kick_time_s: Time from liftoff at which the pitch kick begins.
        pitch_kick_angle_rad: Peak offset of the thrust vector from the relative
            velocity vector during the kick.
        pitch_kick_duration_s: Length of the kick window. Held fixed by the
            solver; it sets how sharply the turn is started.
        tangent_intercept: The constant ``A`` in ``tan(pitch) = A + B t`` for the
            second stage.
        tangent_slope_per_s: The coefficient ``B`` in the same expression.
        second_stage_burn_time_s: Duration of the first second stage burn.
        payload_mass_kg: Payload carried above the second stage.
        coast_duration_s: Length of the unpowered arc between the two second
            stage burns. Zero, the default, is a direct ascent with no coast.
        second_burn_time_s: Duration of the burn that follows the coast. Zero,
            the default, means the first burn runs to insertion.
    """

    pitch_kick_time_s: float
    pitch_kick_angle_rad: float
    pitch_kick_duration_s: float
    tangent_intercept: float
    tangent_slope_per_s: float
    second_stage_burn_time_s: float
    payload_mass_kg: float
    coast_duration_s: float = 0.0
    second_burn_time_s: float = 0.0

    @property
    def pitch_kick_angle_deg(self) -> float:
        """The pitch kick angle in degrees."""
        return math.degrees(self.pitch_kick_angle_rad)

    @property
    def total_second_stage_burn_time_s(self) -> float:
        """Propellant burn time of both second stage burns together."""
        return self.second_stage_burn_time_s + self.second_burn_time_s

    @property
    def has_coast(self) -> bool:
        """True when the schedule carries an unpowered arc between the burns."""
        return self.coast_duration_s > 0.0


@dataclass(frozen=True, slots=True)
class Phase:
    """One segment of the flight with a single guidance law and thrust state."""

    name: str
    duration_s: float
    stage: Stage | None
    guidance: GuidanceLaw
    mass_drop_kg: float


def _second_stage_phases(
    segments: Sequence[tuple[str, float, Stage | None]],
    steering: GuidanceLaw,
    fairing_mass_kg: float,
    fairing_offset_s: float,
) -> list[Phase]:
    """Turn the second stage segments into phases, split at fairing jettison.

    Args:
        segments: ``(name, duration, stage)`` in flight order. Segments of zero
            duration are dropped, which is what makes a coast of zero length
            produce the direct ascent schedule exactly.
        steering: Guidance law for the powered segments.
        fairing_mass_kg: Mass jettisoned with the fairing.
        fairing_offset_s: Jettison time measured from second stage ignition. A
            jettison that falls outside the flown segments is applied at the end
            of the last one, where it cannot affect the trajectory.

    Returns:
        The second stage phases in flight order.
    """
    built: list[Phase] = []
    elapsed = 0.0
    for name, duration, stage in segments:
        if duration <= 0.0:
            continue
        guidance: GuidanceLaw = VelocityAligned() if stage is None else steering
        split = fairing_offset_s - elapsed
        pieces: tuple[tuple[str, float, float], ...] = (
            (
                (f"{name} to fairing jettison", split, fairing_mass_kg),
                (name, duration - split, 0.0),
            )
            if 0.0 < split < duration
            else ((name, duration, 0.0),)
        )
        built.extend(
            Phase(
                name=piece,
                duration_s=length_s,
                stage=stage,
                guidance=guidance,
                mass_drop_kg=drop_kg,
            )
            for piece, length_s, drop_kg in pieces
        )
        elapsed += duration

    last = built[-1]
    if last.stage is not None:
        last = replace(last, name=f"{last.name} to insertion")
    if all(phase.mass_drop_kg == 0.0 for phase in built):
        last = replace(last, mass_drop_kg=fairing_mass_kg)
    built[-1] = last
    return built


def build_phases(
    vehicle: LaunchVehicle,
    parameters: AscentParameters,
    rotation_rate_rad_s: float,
) -> tuple[Phase, ...]:
    """Return the phase schedule for one ascent.

    The schedule is: a vertical rise, a pitch kick, a zero-lift gravity turn to
    first stage propellant depletion, a coast of the published separation
    duration, then the second stage burn under linear tangent steering, split at
    fairing jettison. If the parameters carry a coast, that burn is followed by
    an unpowered arc and a second burn under the same steering law. Every
    guidance switch, staging event and jettison is a phase boundary, so the
    integrator lands on all of them exactly.

    Args:
        vehicle: The launch vehicle.
        parameters: The free parameters of the ascent.
        rotation_rate_rad_s: In-plane angular rate of the Earth and its
            atmosphere, used by the gravity turn laws to form relative velocity.

    Returns:
        The phases in flight order.

    Raises:
        ValueError: If the first second stage burn time is not positive, if the
            coast or the second burn is negative, if the two burns together
            exceed the propellant available, or if the pitch kick would not
            finish before first stage cut-off.
    """
    first_stage, second_stage = vehicle.stages[0], vehicle.stages[1]
    burn_time = parameters.second_stage_burn_time_s
    if burn_time <= 0.0:
        raise ValueError(f"second stage burn time must be positive, got {burn_time}")
    if parameters.coast_duration_s < 0.0:
        raise ValueError(
            f"coast duration must not be negative, got {parameters.coast_duration_s}"
        )
    if parameters.second_burn_time_s < 0.0:
        raise ValueError(
            f"second burn time must not be negative, got {parameters.second_burn_time_s}"
        )
    total_burn_time = parameters.total_second_stage_burn_time_s
    if total_burn_time > second_stage.burn_time_s * (1.0 + 1e-12):
        raise ValueError(
            f"second stage burn time {total_burn_time} s exceeds the "
            f"{second_stage.burn_time_s} s available from its propellant"
        )
    kick_end = parameters.pitch_kick_time_s + parameters.pitch_kick_duration_s
    if kick_end >= first_stage.burn_time_s:
        raise ValueError(
            f"the pitch kick ends at {kick_end} s, at or after first stage "
            f"cut-off at {first_stage.burn_time_s} s"
        )

    ignition_time = first_stage.burn_time_s + vehicle.stage_separation_coast_s
    steering = LinearTangentSteering(
        intercept=parameters.tangent_intercept,
        slope_per_s=parameters.tangent_slope_per_s,
        epoch_s=ignition_time,
    )

    phases = [
        Phase(
            name="vertical rise",
            duration_s=parameters.pitch_kick_time_s,
            stage=first_stage,
            guidance=VerticalRise(),
            mass_drop_kg=0.0,
        ),
        Phase(
            name="pitch kick",
            duration_s=parameters.pitch_kick_duration_s,
            stage=first_stage,
            guidance=PitchKick(
                kick_time_s=parameters.pitch_kick_time_s,
                kick_angle_rad=parameters.pitch_kick_angle_rad,
                kick_duration_s=parameters.pitch_kick_duration_s,
                rotation_rate_rad_s=rotation_rate_rad_s,
            ),
            mass_drop_kg=0.0,
        ),
        Phase(
            name="gravity turn",
            duration_s=first_stage.burn_time_s - kick_end,
            stage=first_stage,
            guidance=ZeroLiftTurn(rotation_rate_rad_s),
            mass_drop_kg=first_stage.dry_mass_kg,
        ),
        Phase(
            name="staging coast",
            duration_s=vehicle.stage_separation_coast_s,
            stage=None,
            guidance=VelocityAligned(),
            mass_drop_kg=0.0,
        ),
    ]

    phases.extend(
        _second_stage_phases(
            segments=(
                ("second stage burn", burn_time, second_stage),
                ("ballistic coast", parameters.coast_duration_s, None),
                ("second stage burn", parameters.second_burn_time_s, second_stage),
            ),
            steering=steering,
            fairing_mass_kg=vehicle.fairing_mass_kg,
            fairing_offset_s=vehicle.fairing_jettison_time_s - ignition_time,
        )
    )
    return tuple(phases)
