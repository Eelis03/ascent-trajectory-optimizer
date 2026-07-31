"""Text rendering of results.

Every function here returns a string. Nothing prints, so the example scripts stay
the only place that writes to a stream and the tests can assert on the text.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from ascent_optimizer.analysis.budget import DeltaVBudget
from ascent_optimizer.analysis.sensitivity import SensitivityResult
from ascent_optimizer.model.reference import PublishedPerformance
from ascent_optimizer.pipeline.ascent_problem import AscentSolution, TargetOrbit

__all__ = [
    "format_delta_v_budget",
    "format_published_comparison",
    "format_sensitivity",
    "format_solution",
    "format_trajectory_summary",
]


def _rule(widths: Sequence[int]) -> str:
    return "| " + " | ".join("-" * width for width in widths) + " |"


def _row(cells: Sequence[str], widths: Sequence[int]) -> str:
    padded = [
        cell.ljust(width) if index == 0 else cell.rjust(width)
        for index, (cell, width) in enumerate(zip(cells, widths, strict=True))
    ]
    return "| " + " | ".join(padded) + " |"


def format_delta_v_budget(budget: DeltaVBudget) -> str:
    """Render the delta-v budget as a Markdown table.

    Args:
        budget: The budget to render.

    Returns:
        A table whose rows sum to the ideal delta-v, with the closure residual
        shown so the reader can check that they do.
    """
    rows = [
        ("Ideal delta-v (integral of thrust over mass)", budget.ideal_m_s),
        ("Gravity loss", budget.gravity_loss_m_s),
        ("Drag loss", budget.drag_loss_m_s),
        ("Steering loss", budget.steering_loss_m_s),
        ("Earth rotation credit (centrifugal term)", -budget.rotation_credit_m_s),
        ("Delta-v delivered (Earth-relative speed gain)", budget.delivered_m_s),
    ]
    widths = (46, 12)
    lines = [
        _row(("Term", "m/s"), widths),
        _rule(widths),
    ]
    for label, value in rows[1:5]:
        lines.append(_row((label, f"{value:.1f}"), widths))
    lines.append(_row(("Total losses", f"{budget.total_loss_m_s:.1f}"), widths))
    lines.append(_row((rows[5][0], f"{budget.delivered_m_s:.1f}"), widths))
    lines.append(_row((rows[0][0], f"{budget.ideal_m_s:.1f}"), widths))
    lines.append(
        _row(("Closure residual", f"{budget.closure_residual_m_s:.2e}"), widths)
    )
    return "\n".join(lines)


def format_trajectory_summary(solution: AscentSolution, target: TargetOrbit) -> str:
    """Render the flown profile and the constraint verdicts.

    Args:
        solution: A solved ascent.
        target: The orbit that was targeted.

    Returns:
        A Markdown table of the trajectory summary.
    """
    trace = solution.trace
    report = solution.report
    meco = trace.phase_end_index("gravity turn")
    rows = [
        ("Payload to target orbit", f"{solution.payload_mass_kg:.0f} kg"),
        ("Target orbit", f"{target.altitude_m / 1000:.0f} km circular"),
        ("Pitch kick time", f"{solution.parameters.pitch_kick_time_s:.2f} s"),
        ("Pitch kick angle", f"{solution.parameters.pitch_kick_angle_deg:.3f} deg"),
        ("First stage cut-off time", f"{trace.time_s[meco]:.1f} s"),
        ("Altitude at cut-off", f"{trace.altitude_m[meco] / 1000:.1f} km"),
        ("Relative speed at cut-off", f"{trace.relative_speed_m_s[meco]:.0f} m/s"),
        ("Second stage burn time", f"{solution.parameters.second_stage_burn_time_s:.1f} s"),
        ("Time of insertion", f"{trace.time_s[-1]:.1f} s"),
        ("Peak dynamic pressure", f"{report.peak_dynamic_pressure_pa / 1000:.2f} kPa"),
        ("Dynamic pressure limit", f"{report.dynamic_pressure_limit_pa / 1000:.2f} kPa"),
        ("Peak axial load factor", f"{report.peak_load_factor_g:.3f} g"),
        ("Axial load factor limit", f"{report.load_factor_limit_g:.3f} g"),
        ("Insertion altitude error", f"{report.insertion_altitude_error_m:.3e} m"),
        ("Insertion radial velocity", f"{report.insertion_radial_velocity_m_s:.3e} m/s"),
        ("Insertion speed error", f"{report.insertion_speed_error_m_s:.3e} m/s"),
        ("Largest constraint violation", f"{solution.max_constraint_violation:.3e}"),
        ("Optimiser", solution.method),
        ("Converged", "yes" if solution.converged else "no"),
        ("Optimiser status", solution.status),
        ("SLSQP iterations", str(solution.iterations)),
        ("Trajectory evaluations", str(solution.function_evaluations)),
    ]
    widths = (30, 38)
    lines = [_row(("Quantity", "Value"), widths), _rule(widths)]
    lines.extend(_row(row, widths) for row in rows)
    return "\n".join(lines)


def format_published_comparison(
    solution: AscentSolution, published: PublishedPerformance
) -> str:
    """Render the model result against the published capability.

    Args:
        solution: A solved ascent.
        published: The published figures for the same vehicle.

    Returns:
        A Markdown table with the absolute and relative discrepancy.
    """
    modelled = solution.payload_mass_kg
    reference = published.payload_mass_kg
    widths = (24, 52)
    lines = [_row(("Quantity", "Value"), widths), _rule(widths)]
    lines.extend(
        _row(row, widths)
        for row in (
            ("Published payload", f"{reference:.0f} kg"),
            ("Modelled payload", f"{modelled:.0f} kg"),
            ("Discrepancy", f"{modelled - reference:+.0f} kg"),
            ("Discrepancy, relative", f"{100.0 * (modelled - reference) / reference:+.1f} %"),
            ("Published orbit", published.orbit_description),
            ("Source", published.source),
        )
    )
    return "\n".join(lines)


def format_solution(solution: AscentSolution, target: TargetOrbit, budget: DeltaVBudget) -> str:
    """Render the full result of one solve.

    Args:
        solution: A solved ascent.
        target: The orbit that was targeted.
        budget: The delta-v budget of the solved ascent.

    Returns:
        The trajectory summary followed by the delta-v budget.
    """
    return "\n\n".join(
        (
            format_trajectory_summary(solution, target),
            format_delta_v_budget(budget),
        )
    )


def format_sensitivity(results: Sequence[SensitivityResult]) -> str:
    """Render a sensitivity scan as a Markdown table.

    Args:
        results: One result per perturbed parameter.

    Returns:
        A table of payloads and elasticities. Parameters whose perturbed runs did
        not converge show their elasticity as ``not converged`` rather than as a
        number.
    """
    widths = (42, 11, 11, 11, 13)
    lines = [
        _row(
            ("Parameter", "Low (kg)", "High (kg)", "Range (kg)", "Elasticity"),
            widths,
        ),
        _rule(widths),
    ]
    for result in results:
        elasticity = result.elasticity
        rendered = "not converged" if math.isnan(elasticity) else f"{elasticity:+.3f}"
        lines.append(
            _row(
                (
                    f"{result.parameter} ({result.relative_step:.0%})",
                    f"{result.low.payload_mass_kg:.0f}",
                    f"{result.high.payload_mass_kg:.0f}",
                    f"{result.payload_change_kg:+.0f}",
                    rendered,
                ),
                widths,
            )
        )
    return "\n".join(lines)
