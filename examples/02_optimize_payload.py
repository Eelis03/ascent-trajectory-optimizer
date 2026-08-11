"""Maximise payload to a 200 km circular orbit and report the delta-v budget.

This script contains no modelling logic. It builds the reference problem, runs
the solver, and prints what the library returns: the trajectory summary, the
delta-v budget, the comparison with the published payload capability, and the
orbit the ascent ended on.

Usage:
    uv run python examples/02_optimize_payload.py
    uv run python examples/02_optimize_payload.py --max-iterations 3
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.orbit import insertion_orbit
from ascent_optimizer.analysis.report import (
    format_insertion_orbit,
    format_published_comparison,
    format_solution,
)
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5, FALCON_9_PUBLISHED
from ascent_optimizer.pipeline.ascent_problem import (
    AscentProblem,
    TargetOrbit,
    solve_max_payload,
)


def main() -> None:
    """Solve the maximum payload problem and print the result."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--max-iterations",
        type=int,
        default=100,
        help="SLSQP iteration limit (default 100)",
    )
    parser.add_argument(
        "--coarse-iterations",
        type=int,
        default=600,
        help="Nelder-Mead iteration limit for the feasibility pass (default 600)",
    )
    parser.add_argument(
        "--time-step",
        type=float,
        default=0.5,
        help="integration step in seconds (default 0.5)",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=200_000.0,
        help="target circular orbit altitude in metres (default 200000)",
    )
    parser.add_argument(
        "--figure-dir",
        type=Path,
        default=None,
        help="write the trajectory and budget figures into this directory",
    )
    arguments = parser.parse_args()

    target = TargetOrbit(altitude_m=arguments.altitude, inclination_rad=math.radians(28.5))
    problem = AscentProblem(
        vehicle=FALCON_9_BLOCK_5, target=target, time_step_s=arguments.time_step
    )
    solution = solve_max_payload(
        problem,
        coarse=NelderMeadOptimizer(max_iterations=arguments.coarse_iterations),
        refine=SlsqpOptimizer(max_iterations=arguments.max_iterations),
    )
    budget = delta_v_budget(solution.trace)

    print(format_solution(solution, target, budget))
    print()
    print(format_published_comparison(solution, FALCON_9_PUBLISHED, FALCON_9_BLOCK_5))

    print()
    if solution.converged:
        print(format_insertion_orbit(insertion_orbit(solution.trace)))
    else:
        print(
            "The refining optimiser did not converge. The parameters above are "
            "the last iterate, not an optimum, and should not be quoted. The "
            "orbit reached is not reported, because a last iterate is not an "
            "insertion."
        )

    if arguments.figure_dir is not None:
        from ascent_optimizer.analysis.figures import plot_delta_v_budget, plot_trajectory

        directory = arguments.figure_dir
        print()
        print(f"figure written to {plot_trajectory(solution.trace, directory / 'ascent.png')}")
        print(f"figure written to {plot_delta_v_budget(budget, directory / 'budget.png')}")


if __name__ == "__main__":
    main()
