"""Fixed step Runge-Kutta integration with exact phase boundaries.

Each phase is divided into ``ceil(duration / step)`` equal substeps, so a phase
always ends exactly on its boundary rather than overshooting into the next one.
Two things follow. Staging and fairing jettison happen at the times the schedule
says they do, and the terminal state is a continuous function of the phase
durations, which is what makes forward difference gradients meaningful.

The classical fourth order Runge-Kutta scheme is used. Its global error is
proportional to the fourth power of the step, and the step halving test in
``tests/test_convergence.py`` measures that directly rather than assuming it.

Reference:
    Hairer, E., Norsett, S. P. and Wanner, G., "Solving Ordinary Differential
    Equations I: Nonstiff Problems", 2nd ed., Springer, 1993, section II.1.
    DOI 10.1007/978-3-540-78862-1.
"""

from __future__ import annotations

import math
from collections.abc import Callable

from ascent_optimizer.pipeline.dynamics import State

__all__ = ["Derivative", "rk4_step", "substep_count"]

Derivative = Callable[[float, State], State]


def substep_count(duration_s: float, step_s: float) -> int:
    """Return the number of equal substeps covering a phase.

    Args:
        duration_s: Phase duration. Must be positive.
        step_s: Target step size. Must be positive.

    Returns:
        At least one substep, and enough that no substep exceeds ``step_s``.

    Raises:
        ValueError: If either argument is not positive.
    """
    if duration_s <= 0.0:
        raise ValueError(f"phase duration must be positive, got {duration_s}")
    if step_s <= 0.0:
        raise ValueError(f"integration step must be positive, got {step_s}")
    return max(1, math.ceil(duration_s / step_s))


def rk4_step(derivative: Derivative, time_s: float, y: State, step_s: float) -> State:
    """Advance the state one classical fourth order Runge-Kutta step.

    Args:
        derivative: Right-hand side, taking time and state.
        time_s: Current time.
        y: Current state.
        step_s: Step size.

    Returns:
        The state at ``time_s + step_s``.
    """
    half = 0.5 * step_s
    k1 = derivative(time_s, y)
    k2 = derivative(time_s + half, _axpy(y, k1, half))
    k3 = derivative(time_s + half, _axpy(y, k2, half))
    k4 = derivative(time_s + step_s, _axpy(y, k3, step_s))
    weight = step_s / 6.0
    return tuple(
        value + weight * (a + 2.0 * b + 2.0 * c + d)
        for value, a, b, c, d in zip(y, k1, k2, k3, k4, strict=True)
    )


def _axpy(y: State, k: State, factor: float) -> State:
    return tuple(value + factor * rate for value, rate in zip(y, k, strict=True))
