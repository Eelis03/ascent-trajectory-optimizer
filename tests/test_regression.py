"""Tier 2: regression baselines.

Two kinds of value are pinned here and they are pinned at different tolerances,
for different reasons.

The first kind is the output of a fixed-parameter trajectory integration. There
is no iteration and no search, so the arithmetic is identical on every machine
apart from the last-bit behaviour of the platform library functions. The
trajectory evaluates about 4300 calls to ``exp``, ``pow``, ``sin``, ``cos`` and
``atan2``; at one unit in the last place each, the accumulated relative
perturbation is about 1e-12. Perturbing the pitch kick angle by a known relative
amount and measuring the response shows that the dynamics amplify an early
relative perturbation by a factor of at most 0.3 by the end of the flight, so the
cross-platform spread of these values is around 3e-13 relative. They are pinned
at 1e-8 relative, four orders above that bound and still thirty times below the
2.7e-7 relative change that halving the time step produces, so the pins detect a
change in the model without pinning the discretisation.

The second kind is the output of an optimiser. That value is only reproducible to
the optimiser's own convergence criterion, and only if the run converged at all,
so this module asserts convergence first and pins the objective at a tolerance
derived from the criterion. It does not pin the parameter vector, because the
path an SLSQP run takes through a flat region near the optimum depends on the
order a BLAS kernel reduces a dot product and the parameters therefore are not
reproducible even when the objective is.
"""

from __future__ import annotations

import pytest

from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.report import format_delta_v_budget
from ascent_optimizer.pipeline.ascent_problem import AscentSolution
from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

# Tolerance for the deterministic trajectory pins. See the module docstring for
# the derivation.
TRAJECTORY_TOLERANCE = 1e-8

# Tolerance for the converged optimiser objective, in kilogrammes of payload.
#
# Derivation. SLSQP stops when the predicted objective decrease falls below
# ``ftol``, which this project sets at 1e-4 in an objective measured in units of
# 20 tonnes, that is 2 kg. Running the same problem across ``ftol`` from 1e-3 to
# 1e-6 and forward difference steps from 1e-4 to 1e-6 gives twelve converged runs
# whose payloads span 2.5 kg, so 2.5 kg is the honest reproducibility of this
# solve. The tolerance is set at 5 kg, twice that spread, so the comparison does
# not sit on its own boundary. It remains an order of magnitude below the 48 kg
# that a change of one part in a thousand in second stage specific impulse
# produces, so a real change in the model still fails this test.
PAYLOAD_TOLERANCE_KG = 5.0

# Recorded from the fixed-parameter trajectory in tests/conftest.py at a 0.5 s
# step, target orbit 200 km circular at 28.5 degrees.
BASELINE_TRAJECTORY = {
    "final_radius_m": 6574721.6219528215,
    "final_radial_velocity_m_s": -88.82497952207854,
    "final_transverse_velocity_m_s": 7872.064140098984,
    "max_dynamic_pressure_pa": 34889.053557787345,
    "max_load_factor_g": 5.185843158002895,
    "cut_off_altitude_m": 70478.48331074417,
    "cut_off_relative_speed_m_s": 2618.7324199091518,
}

BASELINE_BUDGET = {
    "ideal_m_s": 9076.485284907203,
    "gravity_loss_m_s": 1533.9586650993847,
    "drag_loss_m_s": 47.972679091127524,
    "steering_loss_m_s": 47.487990728258126,
    "rotation_credit_m_s": 4.190851367245716,
    "delivered_m_s": 7451.256800413249,
}

# The converged maximum payload for the reference problem, in kilogrammes.
BASELINE_PAYLOAD_KG = 25713.3


def test_fixed_trajectory_terminal_state(regression_trace: TrajectoryTrace) -> None:
    """The recorded terminal state of the fixed-parameter ascent."""
    cut_off = regression_trace.phase_end_index("gravity turn")
    measured = {
        "final_radius_m": regression_trace.final_radius_m,
        "final_radial_velocity_m_s": regression_trace.final_radial_velocity_m_s,
        "final_transverse_velocity_m_s": regression_trace.final_transverse_velocity_m_s,
        "max_dynamic_pressure_pa": regression_trace.max_dynamic_pressure_pa,
        "max_load_factor_g": regression_trace.max_load_factor_g,
        "cut_off_altitude_m": float(regression_trace.altitude_m[cut_off]),
        "cut_off_relative_speed_m_s": float(regression_trace.relative_speed_m_s[cut_off]),
    }
    for name, expected in BASELINE_TRAJECTORY.items():
        assert measured[name] == pytest.approx(expected, rel=TRAJECTORY_TOLERANCE), name


def test_fixed_trajectory_delta_v_budget(regression_trace: TrajectoryTrace) -> None:
    """The recorded delta-v budget of the fixed-parameter ascent."""
    budget = delta_v_budget(regression_trace)
    measured = {
        "ideal_m_s": budget.ideal_m_s,
        "gravity_loss_m_s": budget.gravity_loss_m_s,
        "drag_loss_m_s": budget.drag_loss_m_s,
        "steering_loss_m_s": budget.steering_loss_m_s,
        "rotation_credit_m_s": budget.rotation_credit_m_s,
        "delivered_m_s": budget.delivered_m_s,
    }
    for name, expected in BASELINE_BUDGET.items():
        assert measured[name] == pytest.approx(expected, rel=TRAJECTORY_TOLERANCE), name


def test_fixed_trajectory_sample_count(regression_trace: TrajectoryTrace) -> None:
    """The number of recorded samples is a property of the phase schedule."""
    assert len(regression_trace.time_s) == 1063
    assert regression_trace.phase_names == (
        "vertical rise",
        "pitch kick",
        "gravity turn",
        "staging coast",
        "second stage burn to fairing jettison",
        "second stage burn to insertion",
    )


def test_converged_maximum_payload(reference_solution: AscentSolution) -> None:
    """The converged objective of the maximum payload solve.

    The convergence assertion comes first. A payload from a run that stopped on
    its iteration limit is not a number to compare against a baseline, so this
    test reports non-convergence rather than pinning whatever the last iterate
    happened to be.
    """
    assert reference_solution.converged, (
        f"the solve did not converge ({reference_solution.status}); "
        f"the payload {reference_solution.payload_mass_kg:.1f} kg is the last "
        "iterate, not an optimum, and is not compared against the baseline"
    )
    assert reference_solution.payload_mass_kg == pytest.approx(
        BASELINE_PAYLOAD_KG, abs=PAYLOAD_TOLERANCE_KG
    )


def test_converged_constraint_verdicts(reference_solution: AscentSolution) -> None:
    """The constraint verdicts at the optimum, which are reproducible.

    Unlike the parameter vector, whether each constraint is active or slack at
    the solution is a property of the problem rather than of the search path.
    """
    assert reference_solution.converged, reference_solution.status
    dynamic_pressure_margin, load_factor_margin = reference_solution.inequality_margins
    assert dynamic_pressure_margin == pytest.approx(0.0, abs=1e-3)
    assert 0.05 < load_factor_margin < 0.30
    assert reference_solution.report.satisfied or (
        reference_solution.max_constraint_violation < 1e-3
    )


def test_the_budget_table_renders(regression_trace: TrajectoryTrace) -> None:
    """The headline table is produced and carries the recorded numbers."""
    text = format_delta_v_budget(delta_v_budget(regression_trace))
    lines = text.splitlines()
    assert lines[0].startswith("| Term")
    assert "Gravity loss" in text
    assert "Drag loss" in text
    assert "Steering loss" in text
    assert "Closure residual" in text
    assert "9076.5" in text
