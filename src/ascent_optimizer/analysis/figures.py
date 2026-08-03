"""Figures.

Matplotlib is imported with the Agg backend so the module works with no display
attached, which is the case in continuous integration. Every function writes a
file and returns its path; nothing opens a window.

The three functions the published figures come from are
:func:`plot_ascent_profile`, :func:`plot_delta_v_budget` and
:func:`plot_kick_angle_sweep`. They are written at a size and a resolution that
keeps the tracked figures inside the 250 kB budget the portfolio validator
enforces, which is why the published resolution is a separate constant from the
default: nothing here compresses, crops or post-processes an image, and no
compression dependency is added to do so.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from ascent_optimizer.analysis.budget import DeltaVBudget
from ascent_optimizer.analysis.sensitivity import SensitivityResult
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

__all__ = [
    "PUBLISHED_FIGURE_DPI",
    "plot_ascent_profile",
    "plot_delta_v_budget",
    "plot_kick_angle_sweep",
    "plot_sensitivity",
    "plot_trajectory",
]

_FIGURE_DPI = 140

# Resolution of the figures tracked in docs/figures. See the module docstring.
PUBLISHED_FIGURE_DPI = 110

_ALTITUDE_COLOUR = "#1f4e79"
_PRESSURE_COLOUR = "#b45f06"
_LIMIT_COLOUR = "#741b47"


def plot_trajectory(trace: TrajectoryTrace, path: Path) -> Path:
    """Plot altitude, speed, dynamic pressure and load factor against time.

    Args:
        trace: A recorded ascent.
        path: Destination file. Parent directories are created.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(2, 2, figsize=(10.0, 7.0), constrained_layout=True)
    time_s = trace.time_s

    axes[0][0].plot(time_s, trace.altitude_m / 1000.0, color="#1f4e79")
    axes[0][0].set_ylabel("altitude (km)")

    axes[0][1].plot(time_s, trace.relative_speed_m_s, color="#1f4e79", label="relative")
    axes[0][1].plot(time_s, trace.inertial_speed_m_s, color="#b45f06", label="inertial")
    axes[0][1].set_ylabel("speed (m/s)")
    axes[0][1].legend(loc="upper left", frameon=False)

    axes[1][0].plot(time_s, trace.dynamic_pressure_pa / 1000.0, color="#1f4e79")
    axes[1][0].set_ylabel("dynamic pressure (kPa)")

    axes[1][1].plot(time_s, trace.load_factor_g, color="#1f4e79")
    axes[1][1].set_ylabel("axial load factor (g)")

    for row in axes:
        for axis in row:
            axis.set_xlabel("time from liftoff (s)")
            axis.grid(alpha=0.3)
    figure.suptitle("Optimised ascent profile")
    figure.savefig(path, dpi=_FIGURE_DPI)
    plt.close(figure)
    return path


def plot_ascent_profile(
    trace: TrajectoryTrace,
    path: Path,
    dynamic_pressure_limit_pa: float,
    dpi: int = PUBLISHED_FIGURE_DPI,
) -> Path:
    """Plot altitude and dynamic pressure against time against the pressure limit.

    The two panels share a time axis so the reader can see where in the ascent
    the dynamic pressure peak falls, and the limit is drawn as a line rather
    than quoted, because whether the trajectory rides it or clears it is the
    thing a single peak value cannot show.

    Args:
        trace: A recorded ascent.
        path: Destination file. Parent directories are created.
        dynamic_pressure_limit_pa: The constraint to draw, in Pa.
        dpi: Output resolution.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(
        2, 1, figsize=(7.2, 5.0), sharex=True, constrained_layout=True
    )
    time_s = trace.time_s
    peak_pa = trace.max_dynamic_pressure_pa
    peak_time_s = float(time_s[int(trace.dynamic_pressure_pa.argmax())])

    axes[0].plot(time_s, trace.altitude_m / 1000.0, color=_ALTITUDE_COLOUR, linewidth=1.6)
    axes[0].set_ylabel("altitude (km)")
    axes[0].set_title("Optimised ascent: the dynamic pressure limit is the active constraint")

    axes[1].plot(
        time_s, trace.dynamic_pressure_pa / 1000.0, color=_PRESSURE_COLOUR, linewidth=1.6
    )
    axes[1].axhline(
        dynamic_pressure_limit_pa / 1000.0,
        color=_LIMIT_COLOUR,
        linestyle="--",
        linewidth=1.2,
        label=f"limit {dynamic_pressure_limit_pa / 1000.0:.2f} kPa",
    )
    axes[1].annotate(
        f"peak {peak_pa / 1000.0:.2f} kPa at {peak_time_s:.0f} s",
        xy=(peak_time_s, peak_pa / 1000.0),
        xytext=(peak_time_s + 0.12 * float(time_s[-1]), 0.62 * peak_pa / 1000.0),
        arrowprops={"arrowstyle": "->", "color": "#444444", "linewidth": 0.9},
        fontsize=9,
    )
    axes[1].set_ylabel("dynamic pressure (kPa)")
    axes[1].set_xlabel("time from liftoff (s)")
    axes[1].legend(loc="upper right", frameon=False)

    for axis in axes:
        axis.grid(alpha=0.3)
        axis.set_xlim(0.0, float(time_s[-1]))
    figure.savefig(path, dpi=dpi)
    plt.close(figure)
    return path


def plot_kick_angle_sweep(
    sweep: Sequence[tuple[float, TrajectoryTrace]],
    path: Path,
    dpi: int = PUBLISHED_FIGURE_DPI,
) -> Path:
    """Plot altitude against time for a family of pitch kick angles.

    Args:
        sweep: ``(kick angle in degrees, trace)`` pairs, in increasing angle.
        path: Destination file. Parent directories are created.
        dpi: Output resolution.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    figure, axis = plt.subplots(figsize=(7.2, 4.4), constrained_layout=True)
    colours = plt.get_cmap("viridis")

    span = max(len(sweep) - 1, 1)
    for index, (angle_deg, trace) in enumerate(sweep):
        label = f"{angle_deg:.2f} deg, apogee {trace.altitude_m.max() / 1000.0:.0f} km"
        if trace.impacted:
            label = f"{angle_deg:.2f} deg, flies into the ground"
        axis.plot(
            trace.time_s,
            trace.altitude_m / 1000.0,
            # The top of viridis is a pale yellow that reads poorly on white, so
            # the ramp stops short of it.
            color=colours(0.85 * index / span),
            linewidth=1.5,
            label=label,
        )
    axis.axhline(0.0, color="#444444", linewidth=0.9)
    axis.set_xlabel("time from liftoff (s)")
    axis.set_ylabel("altitude (km)")
    axis.set_title(
        "Two degrees of pitch kick separates orbit from impact\n"
        "every other parameter held at the initial guess",
        fontsize=11,
    )
    axis.grid(alpha=0.3)
    axis.legend(loc="upper left", frameon=False, fontsize=9)
    figure.savefig(path, dpi=dpi)
    plt.close(figure)
    return path


def plot_delta_v_budget(
    budget: DeltaVBudget, path: Path, dpi: int = PUBLISHED_FIGURE_DPI
) -> Path:
    """Plot what the propulsion system produced against where it went.

    The left bar is the ideal delta-v, the integral of thrust over mass. The
    right bar is the same quantity accounted for: the Earth-relative speed
    delivered plus each loss. The two bars differ by the Earth rotation credit,
    which the budget subtracts, and by the closure residual, which is the
    truncation error of the integrator and is annotated rather than drawn
    because it is one part in 1e10.

    Args:
        budget: The budget to plot.
        path: Destination file. Parent directories are created.
        dpi: Output resolution.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    ideal = budget.ideal_m_s
    segments = (
        ("delivered to orbit", budget.delivered_m_s, "#1f4e79"),
        ("gravity loss", budget.gravity_loss_m_s, "#b45f06"),
        ("drag loss", budget.drag_loss_m_s, "#38761d"),
        ("steering loss", budget.steering_loss_m_s, "#741b47"),
    )

    figure, axis = plt.subplots(figsize=(7.2, 4.6), constrained_layout=True)
    axis.bar(
        ("produced",),
        (ideal,),
        width=0.5,
        color="#c9ced6",
        edgecolor="#6b7280",
        label=f"ideal delta-v {ideal:.1f} m/s",
    )
    bottom = 0.0
    for label, value, colour in segments:
        share = 100.0 * value / ideal if ideal else 0.0
        axis.bar(
            ("accounted for",),
            (value,),
            bottom=(bottom,),
            width=0.5,
            color=colour,
            label=f"{label} {value:.1f} m/s ({share:.1f} percent)",
        )
        # Only the two segments tall enough to hold text are labelled in place.
        # That drag and steering are too thin to label is the finding, not a
        # defect of the drawing.
        if share > 10.0:
            axis.text(
                1.0,
                bottom + 0.5 * value,
                f"{label}\n{value:.1f} m/s",
                ha="center",
                va="center",
                color="white",
                fontsize=9,
            )
        bottom += value
    axis.axhline(ideal, color="black", linestyle="--", linewidth=1.0)
    axis.annotate(
        f"less {budget.rotation_credit_m_s:.1f} m/s\nEarth rotation credit;\n"
        f"closure residual\n{budget.closure_residual_m_s:.2e} m/s",
        xy=(0.5, 0.42),
        xycoords="axes fraction",
        ha="center",
        va="center",
        fontsize=9,
        color="#333333",
    )
    gravity_share = (
        100.0 * budget.gravity_loss_m_s / budget.total_loss_m_s if budget.total_loss_m_s else 0.0
    )
    axis.set_ylabel("delta-v (m/s)")
    axis.set_title(
        f"Where the delta-v goes: gravity is {gravity_share:.0f} percent of the losses"
    )
    axis.legend(loc="upper center", bbox_to_anchor=(0.5, -0.06), frameon=False, ncol=2)
    axis.grid(axis="y", alpha=0.3)
    figure.savefig(path, dpi=dpi)
    plt.close(figure)
    return path


def plot_sensitivity(results: Sequence[SensitivityResult], path: Path) -> Path:
    """Plot the payload elasticity of each perturbed parameter.

    Args:
        results: One result per perturbed parameter.
        path: Destination file. Parent directories are created.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    usable = [result for result in results if result.usable]
    labels = [result.parameter for result in usable]
    values = [result.elasticity for result in usable]

    figure, axis = plt.subplots(figsize=(8.0, 4.5), constrained_layout=True)
    positions = range(len(labels))
    axis.barh(list(positions), values, color="#1f4e79", height=0.55)
    axis.set_yticks(list(positions), labels)
    axis.axvline(0.0, color="black", linewidth=0.8)
    axis.set_xlabel("d log(payload) / d log(parameter)")
    axis.set_title("Payload elasticity")
    axis.grid(axis="x", alpha=0.3)
    figure.savefig(path, dpi=_FIGURE_DPI)
    plt.close(figure)
    return path
