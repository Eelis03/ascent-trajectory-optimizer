"""The optimisation problem: maximum payload to a target orbit.

The decision vector holds the pitch kick time, the pitch kick angle, the two
coefficients of the linear tangent steering law for the second stage, the second
stage burn duration as a fraction of what its propellant allows, and the payload
mass. Every variable is scaled so that a unit change is a change of comparable
physical significance, which is what lets a single forward difference step serve
all six.

Maximising payload is the same problem as minimising propellant. The objective is
the negative payload, so it is linear in the decision vector and every
nonlinearity sits in the constraints:

    equalities   insertion radius, radial velocity, transverse velocity
    inequalities peak dynamic pressure, peak axial load factor
    bounds       one interval per variable

A problem built with ``allow_coast`` carries two further variables, the coast
duration and the second burn duration, and one further inequality holding the
two burns inside the propellant the stage carries. That is the burn, coast, burn
ascent, which is how a vehicle reaches an orbit well above the natural apogee of
its first burn. Without it the decision vector, the constraint set and every
result are exactly those of the direct ascent.

The solve runs in two stages. A derivative free Nelder-Mead pass on a penalised
objective moves the initial guess close to the feasible set. SLSQP then solves
the constrained problem from there. The reason for the first pass is that a
badly aimed trial trajectory flies into the ground, and the resulting terminal
state is a poor place to take a finite difference; getting near feasibility first
avoids that region entirely.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Final

from ascent_optimizer.algorithm.optimizer import (
    ConstrainedOptimizer,
    NelderMeadOptimizer,
    SlsqpOptimizer,
    constraint_violation,
)
from ascent_optimizer.model.constants import (
    EARTH_GRAVITATIONAL_PARAMETER,
    EARTH_RADIUS_M,
    EARTH_ROTATION_RATE_RAD_S,
)
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.phases import AscentParameters
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace, simulate

__all__ = [
    "BOUNDS",
    "COAST_BOUNDS",
    "COAST_PARAMETER_NAMES",
    "DEFAULT_COAST_INITIAL_GUESS",
    "DEFAULT_INITIAL_GUESS",
    "PARAMETER_NAMES",
    "AscentConstraints",
    "AscentProblem",
    "AscentSolution",
    "ConstraintReport",
    "TargetOrbit",
    "solve_max_payload",
]

PARAMETER_NAMES: Final[tuple[str, ...]] = (
    "pitch kick time",
    "pitch kick angle",
    "tangent intercept",
    "tangent slope",
    "second stage burn fraction",
    "payload mass",
)

# The two variables a burn, coast, burn ascent adds, in the order they extend the
# direct ascent decision vector.
COAST_PARAMETER_NAMES: Final[tuple[str, ...]] = (
    *PARAMETER_NAMES,
    "coast duration",
    "second burn fraction",
)

# Scale applied to each decision variable to recover physical units.
_SCALES: Final[tuple[float, ...]] = (10.0, 2.0, 1.0, 1.0e-3, 1.0, 20000.0)
_COAST_SCALES: Final[tuple[float, ...]] = (*_SCALES, 100.0, 1.0)

# The search box. The kick angle interval is the narrow one: a gravity turn is
# extremely sensitive to it, and for a vehicle of this thrust to weight ratio the
# whole useful range is between one and four degrees. Outside that band the
# vehicle either flies into the ground or reaches second stage ignition still
# nearly vertical. ``examples/01_reference_trajectory.py`` prints the sweep the
# interval is taken from.
BOUNDS: Final[tuple[tuple[float, float], ...]] = (
    (0.4, 4.0),  # pitch kick time, 4 s to 40 s
    (0.4, 2.0),  # pitch kick angle, 0.8 deg to 4.0 deg
    (-1.0, 4.0),  # tangent intercept
    (-20.0, 5.0),  # tangent slope, -0.020 to +0.005 per second
    (0.50, 1.0),  # second stage burn fraction of available propellant
    (0.05, 2.5),  # payload, 1000 kg to 50000 kg
)

# A profile in the right region for a two-stage kerosene vehicle: kick at 12 s
# through 1.8 degrees, second stage pitching from about 25 degrees down through
# the horizon, burning to depletion, carrying 20 tonnes.
DEFAULT_INITIAL_GUESS: Final[tuple[float, ...]] = (1.2, 0.9, 0.47, -1.4, 1.0, 1.0)

# The search box for a burn, coast, burn ascent. The coast is bounded at 4000 s,
# which is longer than the half period of any transfer ellipse this vehicle can
# reach, so the bound is slack at the optimum rather than setting it: the solve
# to a 600 km orbit stops at 3101 s. The second burn is bounded at half the
# second stage propellant, which is an order of magnitude more than a
# circularisation burn from a transfer ellipse needs.
COAST_BOUNDS: Final[tuple[tuple[float, float], ...]] = (
    *BOUNDS,
    (0.0, 40.0),  # coast duration, 0 s to 4000 s
    (0.0, 0.5),  # second burn fraction of available propellant
)

# The same profile with three quarters of the second stage propellant spent
# before a five minute coast and the rest held for the circularisation burn.
DEFAULT_COAST_INITIAL_GUESS: Final[tuple[float, ...]] = (
    1.2,
    0.9,
    0.47,
    -1.4,
    0.75,
    1.0,
    3.0,
    0.2,
)

# Residual scales, chosen so a residual of one unit is a comparable miss in each
# channel: one kilometre of altitude, ten metres per second of velocity.
_RADIUS_RESIDUAL_SCALE_M: Final[float] = 1000.0
_VELOCITY_RESIDUAL_SCALE_M_S: Final[float] = 10.0


@dataclass(frozen=True, slots=True)
class TargetOrbit:
    """A circular target orbit and the launch geometry that reaches it."""

    altitude_m: float
    inclination_rad: float

    @property
    def radius_m(self) -> float:
        """Orbit radius measured from the centre of the Earth."""
        return EARTH_RADIUS_M + self.altitude_m

    @property
    def circular_speed_m_s(self) -> float:
        """Inertial speed of a circular orbit at this radius."""
        return math.sqrt(EARTH_GRAVITATIONAL_PARAMETER / self.radius_m)

    @property
    def planar_rotation_rate_rad_s(self) -> float:
        """In-plane component of the Earth rotation rate.

        For a due east launch from a site at latitude equal to the target
        inclination, the Earth rotation vector projects onto the orbit plane
        normal with cosine of the inclination. That projection is exact at
        liftoff and is used throughout, which is the planar approximation.
        """
        return EARTH_ROTATION_RATE_RAD_S * math.cos(self.inclination_rad)

    @property
    def earth_rotation_credit_m_s(self) -> float:
        """Inertial speed the rotating Earth contributes at insertion."""
        return self.planar_rotation_rate_rad_s * self.radius_m

    @property
    def required_relative_speed_m_s(self) -> float:
        """Earth-relative speed the vehicle must reach at insertion."""
        return self.circular_speed_m_s - self.earth_rotation_credit_m_s


@dataclass(frozen=True, slots=True)
class AscentConstraints:
    """Path constraints on the ascent.

    Both defaults are modelling assumptions rather than published figures for
    the reference vehicle. SpaceX does not publish a maximum dynamic pressure,
    and the payload load factor in the Falcon User's Guide is a mission-specific
    envelope rather than a single number.

    Attributes:
        max_dynamic_pressure_pa: Structural limit on free-stream dynamic
            pressure. The default of 35 kPa is the middle of the 30 kPa to 40 kPa
            band Sutton and Biblarz quote as typical for launch vehicles in
            section 4.4. The sensitivity study reports what the choice is worth:
            a 2 percent change in the limit moves the payload by 264 kg.
        max_load_factor_g: Limit on the axial load factor, thrust less drag over
            mass. The default of 6 is a representative payload limit for an
            expendable launch vehicle. It is not active at the optimum for this
            vehicle, which peaks at 5.16, so it does not affect the reported
            result.
    """

    max_dynamic_pressure_pa: float = 35000.0
    max_load_factor_g: float = 6.0


@dataclass(frozen=True, slots=True)
class ConstraintReport:
    """Constraint values at a candidate solution, in physical units."""

    insertion_altitude_error_m: float
    insertion_radial_velocity_m_s: float
    insertion_speed_error_m_s: float
    peak_dynamic_pressure_pa: float
    peak_load_factor_g: float
    dynamic_pressure_limit_pa: float
    load_factor_limit_g: float

    @property
    def satisfied(self) -> bool:
        """True when both path constraints hold."""
        return (
            self.peak_dynamic_pressure_pa <= self.dynamic_pressure_limit_pa
            and self.peak_load_factor_g <= self.load_factor_limit_g
        )


@dataclass(frozen=True)
class AscentProblem:
    """Objective, constraints and trajectory generation for one vehicle.

    Attributes:
        allow_coast: When true the decision vector carries two further
            variables, the coast duration and the second burn fraction, and the
            second stage flies a burn, coast, burn sequence. The default is the
            direct ascent, whose decision vector, bounds and results are
            unchanged by the presence of this option.
    """

    vehicle: LaunchVehicle
    target: TargetOrbit
    constraints: AscentConstraints = field(default_factory=AscentConstraints)
    time_step_s: float = 0.5
    drag_scale: float = 1.0
    pitch_kick_duration_s: float = 8.0
    cache_size: int = 8
    allow_coast: bool = False
    _cache: dict[tuple[float, ...], TrajectoryTrace] = field(
        default_factory=dict, repr=False, compare=False
    )

    @property
    def scales(self) -> tuple[float, ...]:
        """Scale of each decision variable, one entry per variable."""
        return _COAST_SCALES if self.allow_coast else _SCALES

    @property
    def bounds(self) -> tuple[tuple[float, float], ...]:
        """The search box, one interval per decision variable."""
        return COAST_BOUNDS if self.allow_coast else BOUNDS

    @property
    def parameter_names(self) -> tuple[str, ...]:
        """The name of each decision variable, in order."""
        return COAST_PARAMETER_NAMES if self.allow_coast else PARAMETER_NAMES

    @property
    def default_initial_guess(self) -> tuple[float, ...]:
        """The starting point used when the caller does not supply one."""
        return DEFAULT_COAST_INITIAL_GUESS if self.allow_coast else DEFAULT_INITIAL_GUESS

    @property
    def physics(self) -> PhysicsOptions:
        """Force model switches implied by the target orbit and the vehicle."""
        return PhysicsOptions(
            rotation_rate_rad_s=self.target.planar_rotation_rate_rad_s,
            reference_area_m2=self.vehicle.reference_area_m2,
            drag_scale=self.drag_scale,
        )

    def parameters(self, x: Sequence[float]) -> AscentParameters:
        """Convert a scaled decision vector into physical ascent parameters.

        The burn fractions are clamped so that the two burns can never ask for
        more propellant than the stage carries. The clamp is a floor under the
        physics, not the constraint: the propellant margin returned by
        :meth:`inequality_margins` is what the optimiser steers by, and it turns
        negative before the clamp takes effect.

        Args:
            x: Scaled decision vector, of length six, or eight when this problem
                allows a coast.

        Returns:
            The corresponding :class:`AscentParameters`.

        Raises:
            ValueError: If the decision vector has the wrong length.
        """
        scales = self.scales
        if len(x) != len(scales):
            raise ValueError(f"decision vector must have {len(scales)} entries, got {len(x)}")
        available_s = self.vehicle.stages[1].burn_time_s
        burn_fraction = min(1.0, max(0.0, float(x[4])))
        coast_duration_s = 0.0
        second_burn_fraction = 0.0
        if self.allow_coast:
            coast_duration_s = max(0.0, float(x[6]) * scales[6])
            second_burn_fraction = min(
                1.0 - burn_fraction, max(0.0, float(x[7]) * scales[7])
            )
        return AscentParameters(
            pitch_kick_time_s=float(x[0]) * scales[0],
            pitch_kick_angle_rad=math.radians(float(x[1]) * scales[1]),
            pitch_kick_duration_s=self.pitch_kick_duration_s,
            tangent_intercept=float(x[2]) * scales[2],
            tangent_slope_per_s=float(x[3]) * scales[3],
            second_stage_burn_time_s=burn_fraction * available_s,
            payload_mass_kg=float(x[5]) * scales[5],
            coast_duration_s=coast_duration_s,
            second_burn_time_s=second_burn_fraction * available_s,
        )

    def scaled_vector(self, parameters: AscentParameters) -> tuple[float, ...]:
        """Convert physical ascent parameters back into a scaled decision vector.

        Args:
            parameters: Physical ascent parameters.

        Returns:
            The scaled decision vector, of the length this problem expects.
        """
        scales = self.scales
        available_s = self.vehicle.stages[1].burn_time_s
        direct = (
            parameters.pitch_kick_time_s / scales[0],
            parameters.pitch_kick_angle_deg / scales[1],
            parameters.tangent_intercept,
            parameters.tangent_slope_per_s / scales[3],
            parameters.second_stage_burn_time_s / available_s,
            parameters.payload_mass_kg / scales[5],
        )
        if not self.allow_coast:
            return direct
        return (
            *direct,
            parameters.coast_duration_s / scales[6],
            parameters.second_burn_time_s / (available_s * scales[7]),
        )

    def trace(self, x: Sequence[float]) -> TrajectoryTrace:
        """Return the trajectory for a scaled decision vector, memoised.

        SLSQP evaluates the objective and both constraint vectors at the same
        point, and forward differences revisit points repeatedly. Memoising on
        the exact decision vector removes that duplication without changing any
        result.

        Args:
            x: Scaled decision vector.

        Returns:
            The recorded trajectory.
        """
        key = tuple(float(value) for value in x)
        cached = self._cache.get(key)
        if cached is not None:
            return cached
        result = simulate(self.vehicle, self.parameters(key), self.physics, self.time_step_s)
        if len(self._cache) >= self.cache_size:
            self._cache.clear()
        self._cache[key] = result
        return result

    def objective(self, x: Sequence[float]) -> float:
        """Return the negative scaled payload mass.

        Args:
            x: Scaled decision vector.

        Returns:
            Minus the payload in units of 20 tonnes.
        """
        return -float(x[5])

    def equality_residuals(self, x: Sequence[float]) -> tuple[float, ...]:
        """Return the scaled orbit insertion residuals.

        Args:
            x: Scaled decision vector.

        Returns:
            Radius, radial velocity and transverse velocity residuals, each
            scaled so that unit magnitude is a comparable miss.
        """
        trace = self.trace(x)
        return (
            (trace.final_radius_m - self.target.radius_m) / _RADIUS_RESIDUAL_SCALE_M,
            trace.final_radial_velocity_m_s / _VELOCITY_RESIDUAL_SCALE_M_S,
            (trace.final_transverse_velocity_m_s - self.target.circular_speed_m_s)
            / _VELOCITY_RESIDUAL_SCALE_M_S,
        )

    def inequality_margins(self, x: Sequence[float]) -> tuple[float, ...]:
        """Return the scaled path constraint margins.

        Args:
            x: Scaled decision vector.

        Returns:
            One minus the ratio of the achieved peak to the limit, for dynamic
            pressure and for axial load factor, followed when this problem
            allows a coast by the fraction of the second stage propellant the
            two burns leave unspent. Non-negative means satisfied.
        """
        trace = self.trace(x)
        margins = (
            1.0 - trace.max_dynamic_pressure_pa / self.constraints.max_dynamic_pressure_pa,
            1.0 - trace.max_load_factor_g / self.constraints.max_load_factor_g,
        )
        if not self.allow_coast:
            return margins
        return (*margins, 1.0 - float(x[4]) - float(x[7]))

    def constraint_report(self, x: Sequence[float]) -> ConstraintReport:
        """Return the constraint values in physical units.

        Args:
            x: Scaled decision vector.

        Returns:
            A :class:`ConstraintReport`.
        """
        trace = self.trace(x)
        speed = math.hypot(
            trace.final_radial_velocity_m_s, trace.final_transverse_velocity_m_s
        )
        return ConstraintReport(
            insertion_altitude_error_m=trace.final_radius_m - self.target.radius_m,
            insertion_radial_velocity_m_s=trace.final_radial_velocity_m_s,
            insertion_speed_error_m_s=speed - self.target.circular_speed_m_s,
            peak_dynamic_pressure_pa=trace.max_dynamic_pressure_pa,
            peak_load_factor_g=trace.max_load_factor_g,
            dynamic_pressure_limit_pa=self.constraints.max_dynamic_pressure_pa,
            load_factor_limit_g=self.constraints.max_load_factor_g,
        )


@dataclass(frozen=True, slots=True)
class AscentSolution:
    """The outcome of one maximum payload solve."""

    parameters: AscentParameters
    scaled_vector: tuple[float, ...]
    trace: TrajectoryTrace
    payload_mass_kg: float
    converged: bool
    status: str
    method: str
    iterations: int
    function_evaluations: int
    max_constraint_violation: float
    equality_residuals: tuple[float, ...]
    inequality_margins: tuple[float, ...]
    report: ConstraintReport


def solve_max_payload(
    problem: AscentProblem,
    initial_guess: tuple[float, ...] | None = None,
    coarse: ConstrainedOptimizer | None = None,
    refine: ConstrainedOptimizer | None = None,
) -> AscentSolution:
    """Maximise payload to the target orbit subject to every constraint.

    Args:
        problem: The ascent problem.
        initial_guess: Scaled decision vector to start from. Defaults to the
            problem's own starting point, which depends on whether it allows a
            coast.
        coarse: Derivative free optimiser for the feasibility pass. Defaults to
            :class:`~ascent_optimizer.algorithm.optimizer.NelderMeadOptimizer`.
            Pass ``None`` iterations of zero to skip it.
        refine: Constrained optimiser for the final solve. Defaults to
            :class:`~ascent_optimizer.algorithm.optimizer.SlsqpOptimizer`.

    Returns:
        An :class:`AscentSolution`. The ``converged`` flag is the exit status of
        the refining optimiser; a run that stopped on its iteration limit reports
        ``False`` and its parameters should not be treated as an optimum.
    """
    coarse_optimizer = NelderMeadOptimizer() if coarse is None else coarse
    refine_optimizer = SlsqpOptimizer() if refine is None else refine
    start = problem.default_initial_guess if initial_guess is None else initial_guess
    bounds = problem.bounds

    warm = coarse_optimizer.minimize(
        problem.objective,
        start,
        bounds,
        problem.equality_residuals,
        problem.inequality_margins,
    )
    outcome = refine_optimizer.minimize(
        problem.objective,
        warm.x,
        bounds,
        problem.equality_residuals,
        problem.inequality_margins,
    )

    x = outcome.x
    equalities = problem.equality_residuals(x)
    inequalities = problem.inequality_margins(x)
    parameters = problem.parameters(x)
    return AscentSolution(
        parameters=parameters,
        scaled_vector=x,
        trace=problem.trace(x),
        payload_mass_kg=parameters.payload_mass_kg,
        converged=outcome.converged,
        status=outcome.status,
        method=f"{warm.method} then {outcome.method}",
        iterations=outcome.iterations,
        function_evaluations=warm.function_evaluations + outcome.function_evaluations,
        max_constraint_violation=constraint_violation(equalities, inequalities),
        equality_residuals=equalities,
        inequality_margins=inequalities,
        report=problem.constraint_report(x),
    )
