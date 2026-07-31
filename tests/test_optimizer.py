"""Tier 1: the optimiser converges, improves, and respects every constraint."""

from __future__ import annotations

import math

import pytest

from ascent_optimizer.algorithm.optimizer import (
    NelderMeadOptimizer,
    SlsqpOptimizer,
    constraint_violation,
)
from ascent_optimizer.pipeline.ascent_problem import (
    BOUNDS,
    DEFAULT_INITIAL_GUESS,
    AscentProblem,
    AscentSolution,
)

# The constraint residuals are scaled so that unit magnitude is a kilometre of
# insertion altitude, ten metres per second of insertion velocity, or the whole
# path constraint limit. The solve is required to reach 1e-3, which is a metre of
# altitude, a centimetre per second of velocity, and a tenth of a percent of the
# dynamic pressure limit. That is far tighter than the modelling accuracy and is
# reached in practice by three orders of magnitude.
MAX_CONSTRAINT_VIOLATION = 1e-3


def test_the_solve_converges(reference_solution: AscentSolution) -> None:
    """SLSQP reports success, so the parameters describe an optimum.

    A run that stopped on its iteration limit is a result to report, not an
    optimum, and every number this test suite pins downstream depends on this
    assertion holding.
    """
    assert reference_solution.converged, reference_solution.status
    assert reference_solution.iterations > 0
    assert reference_solution.function_evaluations > 0


def test_the_solution_improves_on_the_initial_guess(
    reference_problem: AscentProblem, reference_solution: AscentSolution
) -> None:
    """The objective is better at the solution and the solution is feasible.

    Both halves matter. The initial guess carries 20 tonnes but misses the target
    orbit by tens of kilometres, so a lower objective alone would prove nothing.
    """
    initial_objective = reference_problem.objective(DEFAULT_INITIAL_GUESS)
    final_objective = reference_problem.objective(reference_solution.scaled_vector)
    assert final_objective < initial_objective

    initial_violation = constraint_violation(
        reference_problem.equality_residuals(DEFAULT_INITIAL_GUESS),
        reference_problem.inequality_margins(DEFAULT_INITIAL_GUESS),
    )
    assert initial_violation > 1.0
    assert reference_solution.max_constraint_violation < initial_violation
    assert reference_solution.payload_mass_kg > 20000.0


def test_every_constraint_is_satisfied_at_the_solution(
    reference_solution: AscentSolution,
) -> None:
    """The violation is reported, not assumed, and it is inside the tolerance."""
    assert reference_solution.max_constraint_violation < MAX_CONSTRAINT_VIOLATION, (
        f"largest violation {reference_solution.max_constraint_violation:.3e}; "
        f"equalities {reference_solution.equality_residuals}; "
        f"inequalities {reference_solution.inequality_margins}"
    )
    for residual in reference_solution.equality_residuals:
        assert abs(residual) < MAX_CONSTRAINT_VIOLATION
    for margin in reference_solution.inequality_margins:
        assert margin > -MAX_CONSTRAINT_VIOLATION


def test_the_path_constraints_hold_in_physical_units(
    reference_solution: AscentSolution,
) -> None:
    """Peak dynamic pressure and peak load factor are inside their limits."""
    report = reference_solution.report
    trace = reference_solution.trace
    assert report.peak_dynamic_pressure_pa <= report.dynamic_pressure_limit_pa * (
        1.0 + MAX_CONSTRAINT_VIOLATION
    )
    assert report.peak_load_factor_g <= report.load_factor_limit_g * (
        1.0 + MAX_CONSTRAINT_VIOLATION
    )
    assert not trace.impacted
    assert float(trace.altitude_m.min()) >= 0.0


def test_the_insertion_conditions_are_met(
    reference_solution: AscentSolution, target_orbit: object
) -> None:
    """The vehicle arrives at the target radius on a circular orbit."""
    report = reference_solution.report
    assert abs(report.insertion_altitude_error_m) < 1.0
    assert abs(report.insertion_radial_velocity_m_s) < 0.01
    assert abs(report.insertion_speed_error_m_s) < 0.01


def test_the_dynamic_pressure_constraint_binds(
    reference_solution: AscentSolution,
) -> None:
    """The optimum sits on the dynamic pressure limit, which is the expected shape.

    A shallower ascent spends less delta-v on gravity but stays low and fast for
    longer, so the maximum payload profile is the shallowest one the structural
    limit allows. If this stopped being true the trade would have changed and the
    result would need re-reading.
    """
    margin = reference_solution.inequality_margins[0]
    assert abs(margin) < 1e-3


def test_the_second_stage_burns_its_propellant_to_depletion(
    reference_solution: AscentSolution, reference_vehicle: object
) -> None:
    """Leftover propellant would be payload, so the optimum burns all of it."""
    fraction = reference_solution.scaled_vector[4]
    assert fraction == pytest.approx(1.0, abs=1e-3)


def test_constraint_violation_helper() -> None:
    """The helper reports the worst of the equality and inequality breaches."""
    assert constraint_violation((), ()) == 0.0
    assert constraint_violation((0.0, -0.2), (1.0,)) == pytest.approx(0.2)
    assert constraint_violation((0.1,), (-0.5, 2.0)) == pytest.approx(0.5)
    assert constraint_violation((0.0,), (3.0,)) == 0.0


def test_a_starved_optimiser_reports_that_it_did_not_converge(
    reference_problem: AscentProblem,
) -> None:
    """An iteration limit that cannot be met is reported, not silently accepted.

    This is the path the sensitivity study and the example scripts rely on to
    avoid quoting a number from a run that never reached an optimum.
    """
    from ascent_optimizer.pipeline.ascent_problem import solve_max_payload

    starved = solve_max_payload(
        reference_problem,
        coarse=NelderMeadOptimizer(max_iterations=5),
        refine=SlsqpOptimizer(max_iterations=1),
    )
    assert not starved.converged
    assert "iteration" in starved.status.lower()


def test_bounds_and_the_initial_guess_are_consistent() -> None:
    """The default starting point lies inside the search box."""
    assert len(DEFAULT_INITIAL_GUESS) == len(BOUNDS)
    for value, (lower, upper) in zip(DEFAULT_INITIAL_GUESS, BOUNDS, strict=True):
        assert lower <= value <= upper


def test_the_decision_vector_round_trips_through_physical_units(
    reference_problem: AscentProblem,
) -> None:
    """Scaling and unscaling the decision vector is an identity."""
    parameters = reference_problem.parameters(DEFAULT_INITIAL_GUESS)
    recovered = reference_problem.scaled_vector(parameters)
    for original, value in zip(DEFAULT_INITIAL_GUESS, recovered, strict=True):
        assert value == pytest.approx(original)
    assert parameters.pitch_kick_angle_deg == pytest.approx(
        math.degrees(parameters.pitch_kick_angle_rad)
    )


def test_a_wrong_length_decision_vector_is_rejected(reference_problem: AscentProblem) -> None:
    """The problem refuses a decision vector of the wrong size."""
    with pytest.raises(ValueError, match="decision vector"):
        reference_problem.parameters((1.0, 2.0))
