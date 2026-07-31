"""Sensitivity of the optimised payload to the main design parameters.

Each parameter is perturbed up and down by the same relative amount, the ascent
is re-optimised from the unperturbed solution, and the elasticity

    d log(payload) / d log(parameter)

is taken by central difference. Re-optimising rather than re-flying the nominal
trajectory is the point: a launch vehicle answers a change in a design parameter
by flying a different profile, and only the re-optimised payload says what the
change is worth.

Runs that did not converge are reported as such and excluded from the elasticity,
because the payload of a run that stopped on its iteration limit is not a
converged value.

The warm start is the baseline solution with the payload displaced upward by a
small fraction, not the baseline solution itself. The reason is specific and was
found by comparing against cold starts. When a perturbation relaxes an active
constraint, the baseline point becomes strictly feasible with slack, and SLSQP
terminates on it after one iteration reporting success, because the first
quadratic subproblem predicts an objective improvement below ``ftol``. The
result is a converged run that sits at the old optimum and reports no
sensitivity at all. Raising the payload by half a percent first makes the start
infeasible in exactly the direction the objective wants, so the optimiser has to
restore feasibility and lands on the true optimum of the perturbed problem.
Across all twelve perturbed cases of the reference vehicle the nudged warm start
agrees with a cold start to within 3 kg of payload, which is inside the 5 kg
reproducibility of the solve, at a quarter of the cost.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Final

from ascent_optimizer.algorithm.optimizer import ConstrainedOptimizer, NelderMeadOptimizer
from ascent_optimizer.model.vehicle import LaunchVehicle, Stage
from ascent_optimizer.pipeline.ascent_problem import (
    AscentProblem,
    AscentSolution,
    solve_max_payload,
)

__all__ = [
    "DEFAULT_WARM_START_NUDGE",
    "PERTURBABLE_PARAMETERS",
    "SensitivityCase",
    "SensitivityResult",
    "nudged_warm_start",
    "perturb_problem",
    "sensitivity_scan",
]

PERTURBABLE_PARAMETERS: Final[tuple[str, ...]] = (
    "first stage vacuum specific impulse",
    "second stage vacuum specific impulse",
    "first stage dry mass",
    "second stage dry mass",
    "drag coefficient",
    "dynamic pressure limit",
)

# Fractional displacement applied to the payload variable of the warm start. See
# the module docstring for why it is not zero.
DEFAULT_WARM_START_NUDGE: Final[float] = 0.005

# Index of the payload mass in the scaled decision vector.
_PAYLOAD_INDEX: Final[int] = 5


def _with_stage(vehicle: LaunchVehicle, index: int, stage: Stage) -> LaunchVehicle:
    stages = list(vehicle.stages)
    stages[index] = stage
    return replace(vehicle, stages=tuple(stages))


def perturb_problem(problem: AscentProblem, parameter: str, factor: float) -> AscentProblem:
    """Return a copy of ``problem`` with one design parameter multiplied.

    Args:
        problem: The unperturbed problem.
        parameter: One of :data:`PERTURBABLE_PARAMETERS`.
        factor: Multiplier applied to that parameter.

    Returns:
        A new :class:`~ascent_optimizer.pipeline.ascent_problem.AscentProblem`.

    Raises:
        ValueError: If ``parameter`` is not a known parameter name.
    """
    vehicle = problem.vehicle
    if parameter == "first stage vacuum specific impulse":
        stage = vehicle.stages[0]
        scaled = replace(
            stage,
            vacuum_specific_impulse_s=stage.vacuum_specific_impulse_s * factor,
            sea_level_specific_impulse_s=stage.sea_level_specific_impulse_s * factor,
        )
        return replace(problem, vehicle=_with_stage(vehicle, 0, scaled), _cache={})
    if parameter == "second stage vacuum specific impulse":
        stage = vehicle.stages[1]
        scaled = replace(
            stage,
            vacuum_specific_impulse_s=stage.vacuum_specific_impulse_s * factor,
            sea_level_specific_impulse_s=stage.sea_level_specific_impulse_s * factor,
        )
        return replace(problem, vehicle=_with_stage(vehicle, 1, scaled), _cache={})
    if parameter == "first stage dry mass":
        stage = vehicle.stages[0]
        scaled = replace(stage, dry_mass_kg=stage.dry_mass_kg * factor)
        return replace(problem, vehicle=_with_stage(vehicle, 0, scaled), _cache={})
    if parameter == "second stage dry mass":
        stage = vehicle.stages[1]
        scaled = replace(stage, dry_mass_kg=stage.dry_mass_kg * factor)
        return replace(problem, vehicle=_with_stage(vehicle, 1, scaled), _cache={})
    if parameter == "drag coefficient":
        return replace(problem, drag_scale=problem.drag_scale * factor, _cache={})
    if parameter == "dynamic pressure limit":
        limits = replace(
            problem.constraints,
            max_dynamic_pressure_pa=problem.constraints.max_dynamic_pressure_pa * factor,
        )
        return replace(problem, constraints=limits, _cache={})
    raise ValueError(f"unknown parameter: {parameter!r}")


@dataclass(frozen=True, slots=True)
class SensitivityCase:
    """One perturbed re-optimisation."""

    parameter: str
    factor: float
    payload_mass_kg: float
    converged: bool
    max_constraint_violation: float
    status: str


@dataclass(frozen=True, slots=True)
class SensitivityResult:
    """The up and down cases for one parameter, and the elasticity they imply."""

    parameter: str
    baseline_payload_kg: float
    relative_step: float
    low: SensitivityCase
    high: SensitivityCase

    @property
    def usable(self) -> bool:
        """True when both perturbed runs converged, so the elasticity is meaningful."""
        return self.low.converged and self.high.converged

    @property
    def elasticity(self) -> float:
        """Central difference estimate of ``d log(payload) / d log(parameter)``.

        Returns:
            The elasticity, or NaN when either perturbed run failed to converge.
        """
        if not self.usable:
            return math.nan
        numerator = math.log(self.high.payload_mass_kg) - math.log(self.low.payload_mass_kg)
        denominator = math.log(1.0 + self.relative_step) - math.log(1.0 - self.relative_step)
        return numerator / denominator

    @property
    def payload_change_kg(self) -> float:
        """Payload difference between the high and low cases."""
        return self.high.payload_mass_kg - self.low.payload_mass_kg


def nudged_warm_start(scaled_vector: tuple[float, ...], nudge: float) -> tuple[float, ...]:
    """Return the decision vector with the payload displaced upward.

    Args:
        scaled_vector: A converged scaled decision vector.
        nudge: Fractional increase applied to the payload variable.

    Returns:
        The same vector with the payload entry multiplied by ``1 + nudge``.
    """
    values = list(scaled_vector)
    values[_PAYLOAD_INDEX] *= 1.0 + nudge
    return tuple(values)


def _solve_case(
    problem: AscentProblem,
    parameter: str,
    factor: float,
    warm_start: tuple[float, ...],
    refine: ConstrainedOptimizer | None,
    coarse: ConstrainedOptimizer | None,
) -> SensitivityCase:
    perturbed = perturb_problem(problem, parameter, factor)
    solution = solve_max_payload(perturbed, warm_start, coarse=coarse, refine=refine)
    return SensitivityCase(
        parameter=parameter,
        factor=factor,
        payload_mass_kg=solution.payload_mass_kg,
        converged=solution.converged,
        max_constraint_violation=solution.max_constraint_violation,
        status=solution.status,
    )


def sensitivity_scan(
    problem: AscentProblem,
    baseline: AscentSolution,
    parameters: Sequence[str] = PERTURBABLE_PARAMETERS,
    relative_step: float = 0.02,
    refine: ConstrainedOptimizer | None = None,
    coarse: ConstrainedOptimizer | None = None,
    warm_start_nudge: float = DEFAULT_WARM_START_NUDGE,
) -> tuple[SensitivityResult, ...]:
    """Re-optimise the ascent with each parameter perturbed up and down.

    Args:
        problem: The unperturbed problem.
        baseline: The converged solution of ``problem``, whose decision vector,
            nudged upward in payload, is the warm start for every perturbed run.
        parameters: Which parameters to perturb.
        relative_step: Fractional perturbation applied in each direction.
        refine: Optimiser for the perturbed solves. Defaults to the SLSQP
            settings used for the baseline.
        coarse: Derivative free optimiser for the perturbed solves. Defaults to a
            short Nelder-Mead pass, which is enough given the warm start.
        warm_start_nudge: Fractional increase applied to the payload of the warm
            start. See the module docstring for why it must not be zero.

    Returns:
        One :class:`SensitivityResult` per parameter, in the order given.

    Raises:
        ValueError: If ``relative_step`` is not in the open interval (0, 1), or
            if ``warm_start_nudge`` is negative.
    """
    if not 0.0 < relative_step < 1.0:
        raise ValueError(f"relative step must lie in (0, 1), got {relative_step}")
    if warm_start_nudge < 0.0:
        raise ValueError(f"warm start nudge must not be negative, got {warm_start_nudge}")
    warm_start = nudged_warm_start(baseline.scaled_vector, warm_start_nudge)
    short_coarse = NelderMeadOptimizer(max_iterations=40) if coarse is None else coarse

    results: list[SensitivityResult] = []
    for parameter in parameters:
        low = _solve_case(
            problem, parameter, 1.0 - relative_step, warm_start, refine, short_coarse
        )
        high = _solve_case(
            problem, parameter, 1.0 + relative_step, warm_start, refine, short_coarse
        )
        results.append(
            SensitivityResult(
                parameter=parameter,
                baseline_payload_kg=baseline.payload_mass_kg,
                relative_step=relative_step,
                low=low,
                high=high,
            )
        )
    return tuple(results)
