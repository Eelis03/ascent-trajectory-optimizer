"""Fly the reference vehicle on a fixed gravity turn and sweep the kick angle.

This script contains no modelling logic. It builds the reference problem, flies a
few fixed profiles, and prints what the library returns.

Usage:
    uv run python examples/01_reference_trajectory.py
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.report import format_delta_v_budget
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.pipeline.ascent_problem import (
    DEFAULT_INITIAL_GUESS,
    AscentProblem,
    TargetOrbit,
)

KICK_ANGLES_DEG = (1.0, 1.5, 1.8, 2.0, 2.5, 3.0)


def main() -> None:
    """Print the vehicle summary, a kick angle sweep, and one budget."""
    parser = argparse.ArgumentParser(description=__doc__)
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
        help="write the trajectory figure into this directory",
    )
    arguments = parser.parse_args()

    vehicle = FALCON_9_BLOCK_5
    target = TargetOrbit(altitude_m=200_000.0, inclination_rad=math.radians(28.5))
    problem = AscentProblem(vehicle=vehicle, target=target, time_step_s=arguments.time_step)

    first, second = vehicle.stages
    print(f"Vehicle: {vehicle.name}")
    print(f"  stack mass without payload      {vehicle.stack_mass_kg:10.0f} kg")
    print(f"  first stage mass flow           {first.mass_flow_kg_s:10.2f} kg/s")
    print(f"  first stage burn time           {first.burn_time_s:10.2f} s")
    print(f"  first stage sea level thrust    {first.sea_level_thrust_n / 1e6:10.3f} MN")
    print(f"  second stage mass flow          {second.mass_flow_kg_s:10.2f} kg/s")
    print(f"  second stage burn time          {second.burn_time_s:10.2f} s")
    print(f"  reference frontal area          {vehicle.reference_area_m2:10.2f} m^2")
    print()
    print(f"Target orbit: {target.altitude_m / 1000:.0f} km circular")
    print(f"  inertial circular speed         {target.circular_speed_m_s:10.1f} m/s")
    print(f"  Earth rotation credit           {target.earth_rotation_credit_m_s:10.1f} m/s")
    print(f"  required relative speed         {target.required_relative_speed_m_s:10.1f} m/s")
    print()

    print("Pitch kick sweep, all other parameters at the initial guess:")
    header = (
        "  kick angle   impact   max altitude   peak q     cut-off altitude   "
        "cut-off relative speed"
    )
    print(header)
    for kick_deg in KICK_ANGLES_DEG:
        x = list(DEFAULT_INITIAL_GUESS)
        x[1] = kick_deg / 2.0
        trace = problem.trace(tuple(x))
        cut_off = trace.phase_end_index("gravity turn")
        print(
            f"  {kick_deg:6.2f} deg   {'yes' if trace.impacted else ' no':>5}   "
            f"{trace.altitude_m.max() / 1000:9.1f} km   "
            f"{trace.max_dynamic_pressure_pa / 1000:6.1f} kPa   "
            f"{trace.altitude_m[cut_off] / 1000:12.1f} km   "
            f"{trace.relative_speed_m_s[cut_off]:15.0f} m/s"
        )
    print()

    trace = problem.trace(DEFAULT_INITIAL_GUESS)
    budget = delta_v_budget(trace)
    print("Delta-v budget of the initial guess trajectory, which does not reach orbit:")
    print(format_delta_v_budget(budget))

    if arguments.figure_dir is not None:
        from ascent_optimizer.analysis.figures import plot_trajectory

        written = plot_trajectory(trace, arguments.figure_dir / "reference_trajectory.png")
        print(f"\nfigure written to {written}")


if __name__ == "__main__":
    main()
