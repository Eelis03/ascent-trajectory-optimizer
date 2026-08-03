"""Fly the same high orbit twice, once directly and once with a ballistic coast.

This script contains no modelling logic. It solves the maximum payload problem
for one target orbit under two profiles, a single second stage burn to insertion
and a burn, coast, burn sequence, and prints the comparison the library returns.

The default target is 600 km, which is well above the natural apogee of the
first second stage burn, so a direct ascent has to thrust its way up while a
burn, coast, burn ascent raises apogee, coasts to it for nothing, and
circularises with a short burn.

The integration step defaults to 1.0 s rather than the 0.5 s used elsewhere
because the coasting profile flies for about an hour instead of nine minutes.
``examples/03_step_convergence.py`` measures what that costs: at a 1.0 s step
the terminal radius of the reference ascent is within 1.5e-06 of its value at
0.5 s.

Usage:
    uv run python examples/05_high_orbit_coast.py
    uv run python examples/05_high_orbit_coast.py --max-iterations 3
"""

from __future__ import annotations

import argparse
import math

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.report import format_coast_comparison, format_solution
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.pipeline.ascent_problem import (
    AscentProblem,
    AscentSolution,
    TargetOrbit,
    solve_max_payload,
)


def main() -> None:
    """Solve both profiles for one target orbit and print the comparison."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--max-iterations",
        type=int,
        default=250,
        help="SLSQP iteration limit for each solve (default 250)",
    )
    parser.add_argument(
        "--coarse-iterations",
        type=int,
        default=900,
        help="Nelder-Mead iteration limit for each feasibility pass (default 900)",
    )
    parser.add_argument(
        "--time-step",
        type=float,
        default=1.0,
        help="integration step in seconds (default 1.0)",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=600_000.0,
        help="target circular orbit altitude in metres (default 600000)",
    )
    arguments = parser.parse_args()

    target = TargetOrbit(altitude_m=arguments.altitude, inclination_rad=math.radians(28.5))

    def solve(allow_coast: bool) -> AscentSolution:
        problem = AscentProblem(
            vehicle=FALCON_9_BLOCK_5,
            target=target,
            time_step_s=arguments.time_step,
            allow_coast=allow_coast,
        )
        return solve_max_payload(
            problem,
            coarse=NelderMeadOptimizer(max_iterations=arguments.coarse_iterations),
            refine=SlsqpOptimizer(max_iterations=arguments.max_iterations),
        )

    direct = solve(allow_coast=False)
    coast = solve(allow_coast=True)

    print(f"Target orbit: {target.altitude_m / 1000:.0f} km circular")
    print()
    print(format_coast_comparison(direct, coast, target))
    print()
    print("The burn, coast, burn ascent in full:")
    print()
    print(format_solution(coast, target, delta_v_budget(coast.trace)))

    for name, solution in (("direct", direct), ("coasting", coast)):
        if not solution.converged:
            print()
            print(
                f"The {name} solve did not converge ({solution.status}). Its "
                "parameters are the last iterate, not an optimum, and should "
                "not be quoted."
            )


if __name__ == "__main__":
    main()
