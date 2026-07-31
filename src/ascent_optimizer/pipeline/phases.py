"""The flight phase schedule and the parameters that define it.

An ascent is a sequence of phases. Each phase has a duration, a thrusting stage
or none, a guidance law, and a mass that is jettisoned when it ends. Building the
schedule from the free parameters in one place keeps the integrator free of any
knowledge of staging.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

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
        second_stage_burn_time_s: Duration of the second stage burn.
        payload_mass_kg: Payload carried above the second stage.
    """

    pitch_kick_time_s: float
    pitch_kick_angle_rad: float
    pitch_kick_duration_s: float
    tangent_intercept: float
    tangent_slope_per_s: float
    second_stage_burn_time_s: float
    payload_mass_kg: float

    @property
    def pitch_kick_angle_deg(self) -> float:
        """The pitch kick angle in degrees."""
        return math.degrees(self.pitch_kick_angle_rad)


@dataclass(frozen=True, slots=True)
class Phase:
    """One segment of the flight with a single guidance law and thrust state."""

    name: str
    duration_s: float
    stage: Stage | None
    guidance: GuidanceLaw
    mass_drop_kg: float


def build_phases(
    vehicle: LaunchVehicle,
    parameters: AscentParameters,
    rotation_rate_rad_s: float,
) -> tuple[Phase, ...]:
    """Return the phase schedule for one ascent.

    The schedule is: a vertical rise, a pitch kick, a zero-lift gravity turn to
    first stage propellant depletion, a coast of the published separation
    duration, then the second stage burn under linear tangent steering, split at
    fairing jettison. Every guidance switch, staging event and jettison is a
    phase boundary, so the integrator lands on all of them exactly.

    Args:
        vehicle: The launch vehicle.
        parameters: The free parameters of the ascent.
        rotation_rate_rad_s: In-plane angular rate of the Earth and its
            atmosphere, used by the gravity turn laws to form relative velocity.

    Returns:
        The phases in flight order.

    Raises:
        ValueError: If the second stage burn time is not positive or exceeds the
            propellant available, or if the pitch kick would not finish before
            first stage cut-off.
    """
    first_stage, second_stage = vehicle.stages[0], vehicle.stages[1]
    burn_time = parameters.second_stage_burn_time_s
    if burn_time <= 0.0:
        raise ValueError(f"second stage burn time must be positive, got {burn_time}")
    if burn_time > second_stage.burn_time_s * (1.0 + 1e-12):
        raise ValueError(
            f"second stage burn time {burn_time} s exceeds the "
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

    fairing_offset = vehicle.fairing_jettison_time_s - ignition_time
    if 0.0 < fairing_offset < burn_time:
        phases.append(
            Phase(
                name="second stage burn to fairing jettison",
                duration_s=fairing_offset,
                stage=second_stage,
                guidance=steering,
                mass_drop_kg=vehicle.fairing_mass_kg,
            )
        )
        phases.append(
            Phase(
                name="second stage burn to insertion",
                duration_s=burn_time - fairing_offset,
                stage=second_stage,
                guidance=steering,
                mass_drop_kg=0.0,
            )
        )
    else:
        phases.append(
            Phase(
                name="second stage burn to insertion",
                duration_s=burn_time,
                stage=second_stage,
                guidance=steering,
                mass_drop_kg=vehicle.fairing_mass_kg,
            )
        )
    return tuple(phases)
