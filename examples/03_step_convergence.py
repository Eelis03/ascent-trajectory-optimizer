"""Measure the order of the integrator by halving the time step.

This script contains no modelling logic. It flies the same fixed profile at a
sequence of halved time steps and prints how far each result moves from the next,
which is what the tolerances in the test suite are derived from.

Usage:
    uv run python examples/03_step_convergence.py
"""

from __future__ import annotations

import argparse
import math

from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.pipeline.ascent_problem import (
    DEFAULT_INITIAL_GUESS,
    AscentProblem,
    TargetOrbit,
)

TIME_STEPS_S = (4.0, 2.0, 1.0, 0.5, 0.25, 0.125)


def main() -> None:
    """Print the terminal state and budget closure at each time step."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--coarsest",
        type=float,
        default=TIME_STEPS_S[0],
        help="largest time step in the sequence (default 4.0 s)",
    )
    parser.add_argument(
        "--levels",
        type=int,
        default=len(TIME_STEPS_S),
        help="how many halvings to run (default 6)",
    )
    arguments = parser.parse_args()

    target = TargetOrbit(altitude_m=200_000.0, inclination_rad=math.radians(28.5))
    steps = [arguments.coarsest / 2**level for level in range(max(1, arguments.levels))]

    radii: list[float] = []
    speeds: list[float] = []
    print("  step (s)   final radius (m)   final relative speed (m/s)   budget closure (m/s)")
    for step in steps:
        problem = AscentProblem(
            vehicle=FALCON_9_BLOCK_5, target=target, time_step_s=step
        )
        trace = problem.trace(DEFAULT_INITIAL_GUESS)
        budget = delta_v_budget(trace)
        radii.append(trace.final_radius_m)
        speeds.append(float(trace.relative_speed_m_s[-1]))
        print(
            f"  {step:8.4f}   {trace.final_radius_m:16.4f}   "
            f"{trace.relative_speed_m_s[-1]:26.6f}   {budget.closure_residual_m_s:20.3e}"
        )

    print()
    print("  step pair          radius change (m)   speed change (m/s)   ratio to next")
    for index in range(len(steps) - 1):
        radius_change = abs(radii[index] - radii[index + 1])
        speed_change = abs(speeds[index] - speeds[index + 1])
        if index + 2 < len(steps):
            next_change = abs(radii[index + 1] - radii[index + 2])
            ratio = f"{radius_change / next_change:13.2f}" if next_change else "          inf"
        else:
            ratio = "            -"
        print(
            f"  {steps[index]:6.4f} to {steps[index + 1]:6.4f}   {radius_change:17.6f}   "
            f"{speed_change:18.8f}   {ratio}"
        )
    print()
    print(
        "The scheme is fourth order, so each halving should shrink the change by "
        "about 16. The observed ratios fall short of that at the finest steps "
        "because the tabulated drag coefficient and the standard atmosphere lapse "
        "rate are continuous but not continuously differentiable, which reduces "
        "the local order wherever the trajectory crosses a table node. The test "
        "suite derives its tolerances from the measured change, not from the "
        "nominal order."
    )


if __name__ == "__main__":
    main()
