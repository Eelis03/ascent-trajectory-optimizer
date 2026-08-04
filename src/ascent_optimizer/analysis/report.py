"""Text rendering of results.

Every function here returns a string. Nothing prints, so the example scripts stay
the only place that writes to a stream and the tests can assert on the text.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from ascent_optimizer.analysis.budget import DeltaVBudget
from ascent_optimizer.analysis.orbit import OsculatingOrbit
from ascent_optimizer.analysis.sensitivity import SensitivityResult
from ascent_optimizer.model.reference import PublishedPerformance
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.ascent_problem import AscentSolution, TargetOrbit

__all__ = [
    "format_coast_comparison",
    "format_delta_v_budget",
    "format_insertion_orbit",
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
    parameters = solution.parameters
    meco = trace.phase_end_index("gravity turn")
    coast_rows = (
        [
            ("Ballistic coast duration", f"{parameters.coast_duration_s:.1f} s"),
            ("Second stage second burn", f"{parameters.second_burn_time_s:.1f} s"),
        ]
        if parameters.has_coast
        else []
    )
    rows = [
        ("Payload to target orbit", f"{solution.payload_mass_kg:.0f} kg"),
        ("Target orbit", f"{target.altitude_m / 1000:.0f} km circular"),
        ("Pitch kick time", f"{parameters.pitch_kick_time_s:.2f} s"),
        ("Pitch kick angle", f"{parameters.pitch_kick_angle_deg:.3f} deg"),
        ("First stage cut-off time", f"{trace.time_s[meco]:.1f} s"),
        ("Altitude at cut-off", f"{trace.altitude_m[meco] / 1000:.1f} km"),
        ("Relative speed at cut-off", f"{trace.relative_speed_m_s[meco]:.0f} m/s"),
        ("Second stage burn time", f"{parameters.second_stage_burn_time_s:.1f} s"),
        *coast_rows,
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


def format_insertion_orbit(orbit: OsculatingOrbit) -> str:
    """Render the orbit an ascent ended on as a Markdown table.

    Args:
        orbit: The osculating orbit at insertion.

    Returns:
        A Markdown table of the elements a mission is quoted in. The two apsides
        say what the three insertion residuals add up to, and the circularisation
        impulse says the same thing in metres per second.
    """
    widths = (32, 18)
    rows = (
        ("Semi-major axis", f"{orbit.semi_major_axis_m / 1000:.3f} km"),
        ("Eccentricity", f"{orbit.eccentricity:.3e}"),
        ("Perigee altitude", f"{orbit.perigee_altitude_m / 1000:.3f} km"),
        ("Apogee altitude", f"{orbit.apogee_altitude_m / 1000:.3f} km"),
        ("Orbital period", f"{orbit.period_s:.1f} s"),
        (
            "Delta-v to circularise at apogee",
            f"{orbit.circularisation_delta_v_m_s:.3e} m/s",
        ),
        ("Perigee above the surface", "yes" if orbit.reaches_orbit else "no"),
    )
    lines = [_row(("Quantity", "Value"), widths), _rule(widths)]
    lines.extend(_row(row, widths) for row in rows)
    return "\n".join(lines)


def format_coast_comparison(
    direct: AscentSolution, coast: AscentSolution, target: TargetOrbit
) -> str:
    """Render a direct ascent against a burn, coast, burn ascent to the same orbit.

    Args:
        direct: The solved direct ascent.
        coast: The solved burn, coast, burn ascent.
        target: The orbit both were flown to.

    Returns:
        A Markdown table with one column per profile and the payload difference
        between them. Payload figures from a run that did not converge are
        reported as such rather than as a number, because a last iterate is not
        an optimum.
    """

    def payload(solution: AscentSolution) -> str:
        if not solution.converged:
            return "did not converge"
        return f"{solution.payload_mass_kg:.0f} kg"

    gain_kg = coast.payload_mass_kg - direct.payload_mass_kg
    both_converged = direct.converged and coast.converged
    orbit = f"{target.altitude_m / 1000:.0f} km circular"
    widths = (30, 22, 22)
    rows = [
        ("Target orbit", orbit, orbit),
        ("Payload to target orbit", payload(direct), payload(coast)),
        (
            "Second stage first burn",
            f"{direct.parameters.second_stage_burn_time_s:.1f} s",
            f"{coast.parameters.second_stage_burn_time_s:.1f} s",
        ),
        (
            "Ballistic coast",
            "none",
            f"{coast.parameters.coast_duration_s:.1f} s",
        ),
        (
            "Second stage second burn",
            "none",
            f"{coast.parameters.second_burn_time_s:.1f} s",
        ),
        (
            "Time of insertion",
            f"{direct.trace.time_s[-1]:.1f} s",
            f"{coast.trace.time_s[-1]:.1f} s",
        ),
        (
            "Peak dynamic pressure",
            f"{direct.report.peak_dynamic_pressure_pa / 1000:.2f} kPa",
            f"{coast.report.peak_dynamic_pressure_pa / 1000:.2f} kPa",
        ),
        (
            "Largest constraint violation",
            f"{direct.max_constraint_violation:.3e}",
            f"{coast.max_constraint_violation:.3e}",
        ),
        (
            "Converged",
            "yes" if direct.converged else "no",
            "yes" if coast.converged else "no",
        ),
        (
            "Payload gained by coasting",
            "",
            f"{gain_kg:+.0f} kg" if both_converged else "not comparable",
        ),
    ]
    lines = [
        _row(("Quantity", "Direct ascent", "Burn, coast, burn"), widths),
        _rule(widths),
    ]
    lines.extend(_row(row, widths) for row in rows)
    return "\n".join(lines)


def format_published_comparison(
    solution: AscentSolution,
    published: PublishedPerformance,
    vehicle: LaunchVehicle,
) -> str:
    """Render the model result against the published capability.

    Three comparisons are made rather than one. The payload is the headline, but
    a payload that agrees for the wrong reasons is worth little, so the liftoff
    mass and the first stage sea level thrust are shown beside it. Both of those
    are inputs rather than results: the first says how far the third-party stage
    mass estimates are from the operator's published vehicle mass, and the second
    says how far the four published propulsion figures are from being mutually
    consistent through one nozzle relation.

    Args:
        solution: A solved ascent.
        published: The published figures for the same vehicle.
        vehicle: The modelled vehicle, for the liftoff mass and the thrust the
            published specific impulses imply.

    Returns:
        A Markdown table with the absolute and relative discrepancy of each.
    """

    def relative(modelled: float, reference: float) -> str:
        return f"{100.0 * (modelled - reference) / reference:+.1f} %"

    modelled = solution.payload_mass_kg
    reference = published.payload_mass_kg
    liftoff_kg = vehicle.liftoff_mass_kg(modelled)
    thrust_n = vehicle.stages[0].sea_level_thrust_n
    widths = (38, 52)
    lines = [_row(("Quantity", "Value"), widths), _rule(widths)]
    lines.extend(
        _row(row, widths)
        for row in (
            ("Published payload", f"{reference:.0f} kg"),
            ("Modelled payload", f"{modelled:.0f} kg"),
            ("Payload discrepancy", f"{modelled - reference:+.0f} kg"),
            ("Payload discrepancy, relative", relative(modelled, reference)),
            ("Published liftoff mass", f"{published.liftoff_mass_kg:.0f} kg"),
            ("Modelled liftoff mass", f"{liftoff_kg:.0f} kg"),
            (
                "Liftoff mass discrepancy, relative",
                relative(liftoff_kg, published.liftoff_mass_kg),
            ),
            (
                "Published first stage sea level thrust",
                f"{published.first_stage_sea_level_thrust_n / 1e6:.3f} MN",
            ),
            ("Sea level thrust from the impulses", f"{thrust_n / 1e6:.3f} MN"),
            (
                "Sea level thrust discrepancy, relative",
                relative(thrust_n, published.first_stage_sea_level_thrust_n),
            ),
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
