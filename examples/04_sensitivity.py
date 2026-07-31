"""Re-optimise the ascent with each design parameter perturbed up and down.

This script contains no modelling logic. It solves the reference problem, hands
the solution to the sensitivity scan as a warm start, and prints the table the
library returns.

Usage:
    uv run python examples/04_sensitivity.py
    uv run python examples/04_sensitivity.py --max-iterations 3 --parameters "drag coefficient"
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.analysis.report import format_sensitivity
from ascent_optimizer.analysis.sensitivity import PERTURBABLE_PARAMETERS, sensitivity_scan
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.pipeline.ascent_problem import (
    AscentProblem,
    TargetOrbit,
    solve_max_payload,
)


def main() -> None:
    """Solve the baseline, scan the parameters, print the elasticities."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--max-iterations",
        type=int,
        default=100,
        help="SLSQP iteration limit for every solve (default 100)",
    )
    parser.add_argument(
        "--coarse-iterations",
        type=int,
        default=600,
        help="Nelder-Mead iteration limit for the baseline solve (default 600)",
    )
    parser.add_argument(
        "--relative-step",
        type=float,
        default=0.02,
        help="fractional perturbation applied in each direction (default 0.02)",
    )
    parser.add_argument(
        "--parameters",
        nargs="*",
        default=list(PERTURBABLE_PARAMETERS),
        help="which parameters to perturb (default all)",
    )
    parser.add_argument(
        "--time-step",
        type=float,
        default=0.5,
        help="integration step in seconds (default 0.5)",
    )
    parser.add_argument(
        "--figure-dir",
        type=Path,
        default=None,
        help="write the elasticity figure into this directory",
    )
    arguments = parser.parse_args()

    target = TargetOrbit(altitude_m=200_000.0, inclination_rad=math.radians(28.5))
    problem = AscentProblem(
        vehicle=FALCON_9_BLOCK_5, target=target, time_step_s=arguments.time_step
    )
    refine = SlsqpOptimizer(max_iterations=arguments.max_iterations)

    baseline = solve_max_payload(
        problem,
        coarse=NelderMeadOptimizer(max_iterations=arguments.coarse_iterations),
        refine=refine,
    )
    print(f"Baseline payload {baseline.payload_mass_kg:.0f} kg, converged: ", end="")
    print("yes" if baseline.converged else f"no ({baseline.status})")
    print()

    results = sensitivity_scan(
        problem,
        baseline,
        parameters=arguments.parameters,
        relative_step=arguments.relative_step,
        refine=refine,
        coarse=NelderMeadOptimizer(max_iterations=40),
    )
    print(format_sensitivity(results))
    print()
    for result in results:
        if not result.usable:
            print(
                f"note: {result.parameter} did not converge in both directions "
                f"(low: {result.low.status}; high: {result.high.status})"
            )

    if arguments.figure_dir is not None:
        from ascent_optimizer.analysis.figures import plot_sensitivity

        written = plot_sensitivity(results, arguments.figure_dir / "sensitivity.png")
        print(f"\nfigure written to {written}")


if __name__ == "__main__":
    main()
