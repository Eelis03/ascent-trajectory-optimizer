"""Figures.

Matplotlib is imported with the Agg backend so the module works with no display
attached, which is the case in continuous integration. Every function writes a
file and returns its path; nothing opens a window.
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

__all__ = ["plot_delta_v_budget", "plot_sensitivity", "plot_trajectory"]

_FIGURE_DPI = 140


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


def plot_delta_v_budget(budget: DeltaVBudget, path: Path) -> Path:
    """Plot the delta-v budget as a stacked bar against the ideal delta-v.

    Args:
        budget: The budget to plot.
        path: Destination file. Parent directories are created.

    Returns:
        The path written.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    labels = ("delivered", "gravity loss", "drag loss", "steering loss")
    values = (
        budget.delivered_m_s,
        budget.gravity_loss_m_s,
        budget.drag_loss_m_s,
        budget.steering_loss_m_s,
    )
    colours = ("#1f4e79", "#b45f06", "#38761d", "#741b47")

    figure, axis = plt.subplots(figsize=(7.0, 4.5), constrained_layout=True)
    bottom = 0.0
    for label, value, colour in zip(labels, values, colours, strict=True):
        axis.bar(("ascent",), (value,), bottom=(bottom,), label=label, color=colour, width=0.4)
        bottom += value
    axis.axhline(
        budget.ideal_m_s,
        color="black",
        linestyle="--",
        linewidth=1.0,
        label=f"ideal {budget.ideal_m_s:.0f} m/s",
    )
    axis.set_ylabel("delta-v (m/s)")
    axis.set_title("Where the delta-v goes")
    axis.legend(loc="lower right", frameon=False)
    axis.grid(axis="y", alpha=0.3)
    figure.savefig(path, dpi=_FIGURE_DPI)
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
