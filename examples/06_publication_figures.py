"""Regenerate the three figures tracked in docs/figures.

This script contains no modelling logic. It solves the reference problem, flies
the pitch kick sweep, and hands what comes back to the plotting functions in
``ascent_optimizer.analysis.figures``.

The figures in docs/figures are snapshots of this command, not build artefacts.
Matplotlib output is not byte reproducible across platforms or versions, so
continuous integration runs this code but does not compare the images it
produces against the tracked ones.

Usage:
    uv run python examples/06_publication_figures.py
    uv run python examples/06_publication_figures.py --figure-dir outputs
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.figures import (
    plot_ascent_profile,
    plot_delta_v_budget,
    plot_kick_angle_sweep,
)
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.pipeline.ascent_problem import (
    DEFAULT_INITIAL_GUESS,
    AscentProblem,
    TargetOrbit,
    solve_max_payload,
)
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

KICK_ANGLES_DEG = (1.0, 1.5, 1.8, 2.0, 2.5, 3.0)


def main() -> None:
    """Write the published figures and print where each one went."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--figure-dir",
        type=Path,
        default=Path("docs/figures"),
        help="directory to write the figures into (default docs/figures)",
    )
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
    arguments = parser.parse_args()

    target = TargetOrbit(altitude_m=200_000.0, inclination_rad=math.radians(28.5))
    problem = AscentProblem(
        vehicle=FALCON_9_BLOCK_5, target=target, time_step_s=arguments.time_step
    )
    solution = solve_max_payload(
        problem,
        coarse=NelderMeadOptimizer(max_iterations=arguments.coarse_iterations),
        refine=SlsqpOptimizer(max_iterations=arguments.max_iterations),
    )

    sweep: list[tuple[float, TrajectoryTrace]] = []
    for kick_deg in KICK_ANGLES_DEG:
        x = list(DEFAULT_INITIAL_GUESS)
        x[1] = kick_deg / 2.0
        sweep.append((kick_deg, problem.trace(tuple(x))))

    directory = arguments.figure_dir
    written = (
        plot_ascent_profile(
            solution.trace,
            directory / "ascent_profile.png",
            problem.constraints.max_dynamic_pressure_pa,
        ),
        plot_delta_v_budget(delta_v_budget(solution.trace), directory / "delta_v_budget.png"),
        plot_kick_angle_sweep(sweep, directory / "pitch_kick_sweep.png"),
    )

    print(f"payload {solution.payload_mass_kg:.0f} kg, converged: ", end="")
    print("yes" if solution.converged else f"no ({solution.status})")
    total_bytes = 0
    for path in written:
        size = path.stat().st_size
        total_bytes += size
        print(f"figure written to {path} ({size / 1024:.0f} kB)")
    print(f"total {total_bytes / 1024:.0f} kB")

    if not solution.converged:
        print(
            "The solve did not converge. These figures show the last iterate, "
            "not an optimum, and must not be published."
        )


if __name__ == "__main__":
    main()
