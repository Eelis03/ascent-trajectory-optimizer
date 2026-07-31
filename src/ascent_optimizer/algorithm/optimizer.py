"""Constrained optimiser wrappers behind a single Protocol.

Two implementations are provided and the ascent solver uses both, in sequence.

``NelderMeadOptimizer`` is derivative free. It minimises the objective plus a
quadratic penalty on the constraint residuals. It is used only to move a rough
initial guess into the neighbourhood of the feasible set. It is chosen for that
job because it never evaluates a gradient, so it is indifferent to the fact that
a badly aimed trial trajectory can fly into the ground and produce a right-hand
side that is only piecewise smooth.

``SlsqpOptimizer`` is gradient based. It is used for the actual solve. Sequential
least squares programming solves, at each iterate, a quadratic model of the
Lagrangian subject to linearisations of the constraints, which is the natural fit
for this problem: a smooth objective, three nonlinear equality constraints for
orbit insertion, two nonlinear inequality constraints for dynamic pressure and
axial load, and simple bounds. Gradients are taken by forward differences, which
costs one trajectory integration per variable per iteration. With six variables
that is affordable, and the trajectory is a continuously differentiable function
of the variables by construction, so the differences are meaningful.

The alternatives that were considered and not chosen are recorded in
docs/design-notes.md.

References:
    Kraft, D., "A Software Package for Sequential Quadratic Programming",
    Technical Report DFVLR-FB 88-28, DLR German Aerospace Center, Institute for
    Flight Mechanics, Cologne, 1988. The SLSQP implementation SciPy wraps.
    Nelder, J. A. and Mead, R., "A Simplex Method for Function Minimization",
    The Computer Journal, vol. 7, no. 4, 1965, pp. 308-313.
    DOI 10.1093/comjnl/7.4.308.
    Virtanen, P. et al., "SciPy 1.0: Fundamental Algorithms for Scientific
    Computing in Python", Nature Methods, vol. 17, 2020, pp. 261-272.
    DOI 10.1038/s41592-019-0686-2.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

import numpy as np
from scipy.optimize import minimize

__all__ = [
    "ConstrainedOptimizer",
    "NelderMeadOptimizer",
    "OptimizationOutcome",
    "SlsqpOptimizer",
    "constraint_violation",
]

ScalarFunction = Callable[[Sequence[float]], float]
VectorFunction = Callable[[Sequence[float]], tuple[float, ...]]


@dataclass(frozen=True, slots=True)
class OptimizationOutcome:
    """What an optimiser run produced, including whether it converged."""

    x: tuple[float, ...]
    objective: float
    converged: bool
    status: str
    iterations: int
    function_evaluations: int
    method: str


def constraint_violation(
    equalities: Sequence[float], inequalities: Sequence[float]
) -> float:
    """Return the largest constraint violation.

    Args:
        equalities: Residuals that should be zero at a feasible point.
        inequalities: Margins that should be non-negative at a feasible point.

    Returns:
        The maximum of ``abs(equality)`` over the equalities and ``-inequality``
        over the inequalities, floored at zero. Zero means feasible.
    """
    worst = 0.0
    for value in equalities:
        worst = max(worst, abs(float(value)))
    for value in inequalities:
        worst = max(worst, -float(value))
    return worst


@runtime_checkable
class ConstrainedOptimizer(Protocol):
    """Minimise a scalar objective subject to bounds and nonlinear constraints."""

    def minimize(
        self,
        objective: ScalarFunction,
        initial_guess: Sequence[float],
        bounds: Sequence[tuple[float, float]],
        equality_constraints: VectorFunction,
        inequality_constraints: VectorFunction,
    ) -> OptimizationOutcome:
        """Return the outcome of one optimiser run."""
        ...


def _clip_to_bounds(
    x: Sequence[float], bounds: Sequence[tuple[float, float]]
) -> tuple[float, ...]:
    pairs = zip(x, bounds, strict=True)
    return tuple(min(max(float(value), lower), upper) for value, (lower, upper) in pairs)


@dataclass(frozen=True, slots=True)
class SlsqpOptimizer:
    """Sequential least squares programming, as implemented by SciPy.

    The default ``tolerance`` is the SLSQP ``ftol``, the threshold on the
    predicted objective decrease at which the run stops. It is set at 1e-4 rather
    than at machine precision because the gradients are forward differences and
    the objective units are 20 tonnes of payload, so 1e-4 is 2 kg. Tightening it
    further does not move the answer: over ftol from 1e-4 to 1e-8 and forward
    difference steps from 1e-6 to 1e-4 the converged payload for the reference
    problem spans 0.03 kg, while the run time rises from half a second to half a
    minute because the runs stop meeting their own termination test and exhaust
    the iteration limit instead. Two kilogrammes is therefore the honest
    reproducibility of this solve and is what the regression test pins to.
    """

    max_iterations: int = 100
    tolerance: float = 1e-4
    finite_difference_step: float = 1e-5

    def minimize(
        self,
        objective: ScalarFunction,
        initial_guess: Sequence[float],
        bounds: Sequence[tuple[float, float]],
        equality_constraints: VectorFunction,
        inequality_constraints: VectorFunction,
    ) -> OptimizationOutcome:
        """Run SLSQP and report the outcome.

        Args:
            objective: Scalar function of the scaled decision vector.
            initial_guess: Starting point, in scaled variables.
            bounds: Lower and upper bound per scaled variable.
            equality_constraints: Residuals that must vanish at the solution.
            inequality_constraints: Margins that must be non-negative.

        Returns:
            An :class:`OptimizationOutcome`. ``converged`` reflects the SLSQP exit
            mode; a run that stopped on the iteration limit reports ``False``.
        """
        constraints: list[dict[str, Any]] = [
            {"type": "eq", "fun": lambda x: np.asarray(equality_constraints(x), dtype=float)},
            {"type": "ineq", "fun": lambda x: np.asarray(inequality_constraints(x), dtype=float)},
        ]
        result = minimize(
            lambda x: float(objective(x)),
            np.asarray(initial_guess, dtype=float),
            method="SLSQP",
            bounds=list(bounds),
            constraints=constraints,
            options={
                "maxiter": self.max_iterations,
                "ftol": self.tolerance,
                "eps": self.finite_difference_step,
            },
        )
        return OptimizationOutcome(
            x=_clip_to_bounds(np.asarray(result.x, dtype=float).tolist(), bounds),
            objective=float(result.fun),
            converged=bool(result.success),
            status=str(result.message),
            iterations=int(getattr(result, "nit", 0)),
            function_evaluations=int(getattr(result, "nfev", 0)),
            method="SLSQP",
        )


@dataclass(frozen=True, slots=True)
class NelderMeadOptimizer:
    """Derivative-free simplex search on a penalised objective."""

    max_iterations: int = 600
    penalty_weight: float = 1.0e2
    tolerance: float = 1e-6

    def minimize(
        self,
        objective: ScalarFunction,
        initial_guess: Sequence[float],
        bounds: Sequence[tuple[float, float]],
        equality_constraints: VectorFunction,
        inequality_constraints: VectorFunction,
    ) -> OptimizationOutcome:
        """Run Nelder-Mead on objective plus quadratic constraint penalty.

        Args:
            objective: Scalar function of the scaled decision vector.
            initial_guess: Starting point, in scaled variables.
            bounds: Lower and upper bound per scaled variable, enforced by SciPy.
            equality_constraints: Residuals penalised quadratically.
            inequality_constraints: Margins penalised quadratically when negative.

        Returns:
            An :class:`OptimizationOutcome` whose ``objective`` field is the true
            objective at the returned point, not the penalised one.
        """

        def penalised(x: Sequence[float]) -> float:
            total = float(objective(x))
            for residual in equality_constraints(x):
                total += self.penalty_weight * residual * residual
            for margin in inequality_constraints(x):
                if margin < 0.0:
                    total += self.penalty_weight * margin * margin
            return total

        result = minimize(
            penalised,
            np.asarray(initial_guess, dtype=float),
            method="Nelder-Mead",
            bounds=list(bounds),
            options={
                "maxiter": self.max_iterations,
                "maxfev": 4 * self.max_iterations,
                "xatol": self.tolerance,
                "fatol": self.tolerance,
            },
        )
        x = _clip_to_bounds(np.asarray(result.x, dtype=float).tolist(), bounds)
        return OptimizationOutcome(
            x=x,
            objective=float(objective(x)),
            converged=bool(result.success),
            status=str(result.message),
            iterations=int(getattr(result, "nit", 0)),
            function_evaluations=int(getattr(result, "nfev", 0)),
            method="Nelder-Mead",
        )
