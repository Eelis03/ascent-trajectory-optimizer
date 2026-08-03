"""Tier 3: every example script runs to completion.

The optimiser budgets are cut right down so the suite stays inside its time
budget. That means the payload solves in these runs do not converge, which is
deliberate: it exercises the path that reports non-convergence instead of
quoting a number from a run that never reached an optimum.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

EXAMPLES_DIR = Path(__file__).resolve().parent.parent / "examples"

CASES = [
    ("01_reference_trajectory.py", ["--time-step", "2.0"]),
    (
        "02_optimize_payload.py",
        ["--max-iterations", "2", "--coarse-iterations", "15", "--time-step", "2.0"],
    ),
    ("03_step_convergence.py", ["--coarsest", "4.0", "--levels", "3"]),
    (
        "04_sensitivity.py",
        [
            "--max-iterations",
            "2",
            "--coarse-iterations",
            "15",
            "--time-step",
            "2.0",
            "--parameters",
            "drag coefficient",
        ],
    ),
    (
        "05_high_orbit_coast.py",
        ["--max-iterations", "2", "--coarse-iterations", "10", "--time-step", "4.0"],
    ),
    (
        "06_publication_figures.py",
        ["--max-iterations", "2", "--coarse-iterations", "15", "--time-step", "2.0"],
    ),
]

# Scripts that take no ``--figure-dir``. Everything else is given a temporary
# directory so that a test run never writes over the tracked figures.
NO_FIGURE_DIR = frozenset({"03_step_convergence.py", "05_high_orbit_coast.py"})


def test_every_example_is_covered() -> None:
    """No example script is left without an integration test."""
    scripts = sorted(path.name for path in EXAMPLES_DIR.glob("*.py"))
    assert scripts == sorted(name for name, _ in CASES)


@pytest.mark.parametrize(("script", "arguments"), CASES, ids=[name for name, _ in CASES])
def test_example_runs(script: str, arguments: list[str], tmp_path: Path) -> None:
    """The script exits zero and writes something to standard output."""
    command = [sys.executable, str(EXAMPLES_DIR / script), *arguments]
    if script not in NO_FIGURE_DIR:
        command.extend(["--figure-dir", str(tmp_path)])
    completed = subprocess.run(
        command, capture_output=True, text=True, timeout=300, check=False
    )
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.strip()


def test_the_optimising_example_reports_non_convergence(tmp_path: Path) -> None:
    """With two SLSQP iterations the script says so rather than quoting a result."""
    completed = subprocess.run(
        [
            sys.executable,
            str(EXAMPLES_DIR / "02_optimize_payload.py"),
            "--max-iterations",
            "2",
            "--coarse-iterations",
            "15",
            "--time-step",
            "2.0",
        ],
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert "did not converge" in completed.stdout


def test_the_figure_directory_is_populated(tmp_path: Path) -> None:
    """The trajectory example writes a figure when asked for one."""
    completed = subprocess.run(
        [
            sys.executable,
            str(EXAMPLES_DIR / "01_reference_trajectory.py"),
            "--time-step",
            "2.0",
            "--figure-dir",
            str(tmp_path),
        ],
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    written = list(tmp_path.glob("*.png"))
    assert written, "no figure was written"
    assert written[0].stat().st_size > 1000
