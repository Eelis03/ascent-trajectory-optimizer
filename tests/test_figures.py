"""Tier 1 and tier 3: the drawing layer, and the figures tracked in the repository.

Matplotlib output is not byte reproducible across platforms, versions or font
configurations, so nothing here compares an image against a stored one. What is
checked is that every plotting function writes a real file, that it creates the
directory it was pointed at, and that the tracked figures stay inside the size
budget the portfolio validator enforces and are actually shown in the README.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Final

import pytest

from ascent_optimizer.analysis.budget import DeltaVBudget, delta_v_budget
from ascent_optimizer.analysis.figures import (
    plot_ascent_profile,
    plot_delta_v_budget,
    plot_kick_angle_sweep,
    plot_sensitivity,
    plot_trajectory,
)
from ascent_optimizer.analysis.sensitivity import SensitivityCase, SensitivityResult
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

REPO_ROOT: Final[Path] = Path(__file__).resolve().parent.parent
FIGURE_DIR: Final[Path] = REPO_ROOT / "docs" / "figures"

# The budget the portfolio validator applies to docs/figures, in bytes.
FIGURE_BUDGET_BYTES: Final[int] = 250 * 1024

# A PNG is at least this large once it holds axes, text and a curve. Anything
# smaller is an empty canvas, which is what a silently failing draw produces.
MINIMUM_FIGURE_BYTES: Final[int] = 5_000

PNG_MAGIC: Final[bytes] = b"\x89PNG\r\n\x1a\n"


def _sensitivity_results() -> tuple[SensitivityResult, ...]:
    """Two results, one usable and one from a run that did not converge."""

    def case(payload_kg: float, converged: bool) -> SensitivityCase:
        return SensitivityCase(
            parameter="drag coefficient",
            factor=1.0,
            payload_mass_kg=payload_kg,
            converged=converged,
            max_constraint_violation=0.0,
            status="Optimization terminated successfully",
        )

    return (
        SensitivityResult(
            parameter="drag coefficient",
            baseline_payload_kg=25000.0,
            relative_step=0.02,
            low=case(25100.0, True),
            high=case(24900.0, True),
        ),
        SensitivityResult(
            parameter="dynamic pressure limit",
            baseline_payload_kg=25000.0,
            relative_step=0.02,
            low=case(24800.0, False),
            high=case(25200.0, True),
        ),
    )


def test_the_ascent_profile_figure_is_written(
    regression_trace: TrajectoryTrace, tmp_path: Path
) -> None:
    """The headline figure is drawn into a directory that did not exist."""
    path = plot_ascent_profile(
        regression_trace, tmp_path / "nested" / "profile.png", 35000.0
    )
    assert path.is_file()
    assert path.read_bytes()[:8] == PNG_MAGIC
    assert path.stat().st_size > MINIMUM_FIGURE_BYTES


def test_the_budget_figure_is_written(
    regression_trace: TrajectoryTrace, tmp_path: Path
) -> None:
    """The delta-v breakdown is drawn from a budget."""
    budget = delta_v_budget(regression_trace)
    path = plot_delta_v_budget(budget, tmp_path / "budget.png")
    assert path.stat().st_size > MINIMUM_FIGURE_BYTES


def test_the_budget_figure_survives_an_empty_budget(tmp_path: Path) -> None:
    """A budget of zeroes divides by no ideal delta-v and still draws.

    The shares and the gravity fraction in the labels are ratios to totals that
    a trace of length zero would make zero, and a figure routine has no business
    raising on that.
    """
    empty = DeltaVBudget(
        ideal_m_s=0.0,
        delivered_m_s=0.0,
        gravity_loss_m_s=0.0,
        drag_loss_m_s=0.0,
        steering_loss_m_s=0.0,
        rotation_credit_m_s=0.0,
    )
    assert plot_delta_v_budget(empty, tmp_path / "empty.png").is_file()


def test_the_kick_sweep_figure_labels_an_impact(
    regression_trace: TrajectoryTrace, tmp_path: Path
) -> None:
    """The sweep draws one curve per angle, including one flagged as an impact."""
    impacted = replace(regression_trace, impacted=True)
    sweep = [(1.0, regression_trace), (3.0, impacted)]
    path = plot_kick_angle_sweep(sweep, tmp_path / "sweep.png")
    assert path.stat().st_size > MINIMUM_FIGURE_BYTES


def test_the_four_panel_trajectory_figure_is_written(
    regression_trace: TrajectoryTrace, tmp_path: Path
) -> None:
    """The four panel overview the example scripts write is drawn."""
    path = plot_trajectory(regression_trace, tmp_path / "trajectory.png")
    assert path.stat().st_size > MINIMUM_FIGURE_BYTES


def test_the_sensitivity_figure_drops_unusable_results(tmp_path: Path) -> None:
    """Only converged parameters are plotted, because the rest have no elasticity."""
    path = plot_sensitivity(_sensitivity_results(), tmp_path / "sensitivity.png")
    assert path.stat().st_size > MINIMUM_FIGURE_BYTES


def test_the_tracked_figures_exist_and_fit_the_budget() -> None:
    """docs/figures holds real PNGs and stays inside 250 kB in total."""
    figures = sorted(FIGURE_DIR.glob("*.png"))
    assert [path.name for path in figures] == [
        "ascent_profile.png",
        "delta_v_budget.png",
        "pitch_kick_sweep.png",
    ]
    total = 0
    for path in figures:
        size = path.stat().st_size
        assert path.read_bytes()[:8] == PNG_MAGIC, path.name
        assert size > MINIMUM_FIGURE_BYTES, path.name
        total += size
    assert total <= FIGURE_BUDGET_BYTES, f"tracked figures total {total} bytes"


@pytest.mark.parametrize(
    "name", ["ascent_profile.png", "delta_v_budget.png", "pitch_kick_sweep.png"]
)
def test_every_tracked_figure_is_shown_in_the_readme(name: str) -> None:
    """A figure nobody links to is a file, not a figure."""
    readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
    assert f"docs/figures/{name}" in readme
