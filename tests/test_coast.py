"""Tier 1 and tier 2: the burn, coast, burn ascent.

The second stage may fly an unpowered arc between two burns. These tests cover
three things in order of cost: that a schedule built without a coast is the
direct ascent exactly, that a schedule built with one is physically consistent,
and that the capability is worth what it claims to be worth, which is a payload
comparison at an orbit well above the natural apogee of the first burn.

The comparison warm starts from recorded optima rather than solving cold. Both
runs must still converge and satisfy every constraint for the test to pass, and
the payload variable is displaced upward first so the optimiser has to restore
feasibility rather than accepting the point it was handed. Solving both profiles
cold takes several minutes, which is what ``examples/05_high_orbit_coast.py`` is
for.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Final

import numpy as np
import pytest

from ascent_optimizer.algorithm.optimizer import NelderMeadOptimizer, SlsqpOptimizer
from ascent_optimizer.analysis.budget import delta_v_budget
from ascent_optimizer.analysis.report import format_coast_comparison, format_trajectory_summary
from ascent_optimizer.analysis.sensitivity import nudged_warm_start
from ascent_optimizer.model.reference import FALCON_9_BLOCK_5
from ascent_optimizer.model.vehicle import LaunchVehicle
from ascent_optimizer.pipeline.ascent_problem import (
    COAST_BOUNDS,
    DEFAULT_COAST_INITIAL_GUESS,
    AscentProblem,
    AscentSolution,
    TargetOrbit,
    solve_max_payload,
)
from ascent_optimizer.pipeline.dynamics import PhysicsOptions
from ascent_optimizer.pipeline.phases import AscentParameters, build_phases
from ascent_optimizer.pipeline.trajectory import simulate

# The orbit the comparison is flown to. It is well above the natural apogee of
# the first second stage burn, which is the regime the coast exists for.
HIGH_ORBIT_ALTITUDE_M: Final[float] = 600_000.0

# Integration step for the comparison. One second rather than the 0.5 s used for
# the reference ascent, because the coasting profile flies for an hour.
COMPARISON_TIME_STEP_S: Final[float] = 1.0

# Converged optima recorded from examples/05_high_orbit_coast.py at the same
# target orbit and step. They are warm starts, not baselines: nothing is
# compared against them, and both solves must converge from them on their own.
DIRECT_WARM_START: Final[tuple[float, ...]] = (
    1.6284,
    1.5037,
    1.2914,
    -4.833,
    1.0,
    0.8235,
)
COAST_WARM_START: Final[tuple[float, ...]] = (
    1.3904,
    1.3762,
    0.1921,
    -0.0823,
    0.9888,
    1.2002,
    31.0121,
    0.0112,
)

MAX_CONSTRAINT_VIOLATION: Final[float] = 1e-3


def _parameters(**overrides: float) -> AscentParameters:
    """Return a flyable set of ascent parameters with fields overridden."""
    base = AscentParameters(
        pitch_kick_time_s=12.0,
        pitch_kick_angle_rad=math.radians(1.8),
        pitch_kick_duration_s=8.0,
        tangent_intercept=0.50,
        tangent_slope_per_s=-1.3e-3,
        second_stage_burn_time_s=0.9 * FALCON_9_BLOCK_5.stages[1].burn_time_s,
        payload_mass_kg=20000.0,
    )
    return replace(base, **overrides)


def test_a_schedule_without_a_coast_is_the_direct_ascent(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> None:
    """Zero coast and zero second burn reproduce the direct schedule exactly.

    The coast is an addition, not a change. If this fails, every regression
    baseline recorded before the coast existed is measuring something else.
    """
    rate = target_orbit.planar_rotation_rate_rad_s
    parameters = _parameters()
    phases = build_phases(reference_vehicle, parameters, rate)
    assert tuple(phase.name for phase in phases) == (
        "vertical rise",
        "pitch kick",
        "gravity turn",
        "staging coast",
        "second stage burn to fairing jettison",
        "second stage burn to insertion",
    )
    assert parameters.coast_duration_s == 0.0
    assert not parameters.has_coast
    assert sum(phase.duration_s for phase in phases[4:]) == pytest.approx(
        parameters.second_stage_burn_time_s
    )


def test_a_coasting_schedule_carries_an_unpowered_arc_between_the_burns(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> None:
    """The coast is a phase of its own, with no stage attached to it."""
    available_s = reference_vehicle.stages[1].burn_time_s
    parameters = _parameters(
        second_stage_burn_time_s=0.8 * available_s,
        coast_duration_s=400.0,
        second_burn_time_s=0.1 * available_s,
    )
    phases = build_phases(
        reference_vehicle, parameters, target_orbit.planar_rotation_rate_rad_s
    )
    names = [phase.name for phase in phases]
    assert "ballistic coast" in names
    assert names[-1] == "second stage burn to insertion"
    assert len(names) == len(set(names)), f"phase names must be unique, got {names}"

    coast = phases[names.index("ballistic coast")]
    assert coast.stage is None
    assert coast.duration_s == pytest.approx(400.0)
    assert parameters.has_coast
    assert parameters.total_second_stage_burn_time_s == pytest.approx(0.9 * available_s)

    powered = [phase for phase in phases if phase.stage is reference_vehicle.stages[1]]
    assert sum(phase.duration_s for phase in powered) == pytest.approx(
        parameters.total_second_stage_burn_time_s
    )
    assert sum(phase.mass_drop_kg for phase in phases[3:]) == pytest.approx(
        reference_vehicle.fairing_mass_kg
    )


def test_the_fairing_is_jettisoned_once_wherever_it_falls(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> None:
    """A jettison inside the coast is still applied exactly once.

    The jettison time is fixed by the vehicle, so a short first burn puts it
    inside the coast rather than inside a burn. The mass has to leave the stack
    once and only once wherever that lands.
    """
    ignition_s = (
        reference_vehicle.stages[0].burn_time_s
        + reference_vehicle.stage_separation_coast_s
    )
    offset_s = reference_vehicle.fairing_jettison_time_s - ignition_s
    parameters = _parameters(
        second_stage_burn_time_s=0.5 * offset_s,
        coast_duration_s=400.0,
        second_burn_time_s=60.0,
    )
    phases = build_phases(
        reference_vehicle, parameters, target_orbit.planar_rotation_rate_rad_s
    )
    dropping = [phase for phase in phases[3:] if phase.mass_drop_kg > 0.0]
    assert len(dropping) == 1
    assert dropping[0].name == "ballistic coast to fairing jettison"
    assert dropping[0].mass_drop_kg == pytest.approx(reference_vehicle.fairing_mass_kg)


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"coast_duration_s": -1.0}, "coast duration"),
        ({"second_burn_time_s": -1.0}, "second burn time"),
        (
            {
                "second_stage_burn_time_s": 0.9 * FALCON_9_BLOCK_5.stages[1].burn_time_s,
                "second_burn_time_s": 0.2 * FALCON_9_BLOCK_5.stages[1].burn_time_s,
            },
            "exceeds",
        ),
    ],
)
def test_an_impossible_coast_schedule_is_rejected(
    overrides: dict[str, float],
    message: str,
    reference_vehicle: LaunchVehicle,
    target_orbit: TargetOrbit,
) -> None:
    """Negative durations and overdrawn propellant raise rather than fly."""
    with pytest.raises(ValueError, match=message):
        build_phases(
            reference_vehicle,
            _parameters(**overrides),
            target_orbit.planar_rotation_rate_rad_s,
        )


def test_nothing_is_spent_during_the_coast(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """Mass, thrust and the ideal delta-v are constant across the unpowered arc.

    This is the check that the coast is genuinely unpowered rather than a phase
    that happens to be named one. The gravity term keeps accruing, and its sign
    follows the sign of the altitude change: climbing on momentum alone still
    costs ``g sin(gamma)`` against the relative velocity, and descending pays it
    back. That the propulsion terms stop while the gravity term does not is the
    whole reason a coast is cheaper than thrusting the same altitude.
    """
    available_s = reference_vehicle.stages[1].burn_time_s
    parameters = _parameters(
        second_stage_burn_time_s=0.85 * available_s,
        coast_duration_s=300.0,
        second_burn_time_s=0.1 * available_s,
    )
    trace = simulate(reference_vehicle, parameters, physics, 2.0)
    coast_index = trace.phase_names.index("ballistic coast")
    inside = np.flatnonzero(trace.phase_index == coast_index)
    assert inside.size > 100

    first, last = int(inside[0]), int(inside[-1])
    assert trace.mass_kg[first] == pytest.approx(trace.mass_kg[last], rel=1e-15)
    assert float(np.max(trace.thrust_n[inside])) == 0.0
    assert trace.ideal_delta_v_m_s[first] == pytest.approx(
        trace.ideal_delta_v_m_s[last], rel=1e-15
    )

    climb_m = float(trace.altitude_m[last] - trace.altitude_m[first])
    accrued_m_s = float(trace.gravity_loss_m_s[last] - trace.gravity_loss_m_s[first])
    assert abs(climb_m) > 1000.0
    assert abs(accrued_m_s) > 1.0
    assert climb_m * accrued_m_s > 0.0


def test_the_budget_still_closes_across_a_coast(
    reference_vehicle: LaunchVehicle, physics: PhysicsOptions
) -> None:
    """The delta-v identity holds through an unpowered arc.

    The identity is checked elsewhere for a continuous burn. A coast exercises
    the branch of the right-hand side where thrust and mass flow are both zero,
    and that branch has to keep the accounting exact too.
    """
    available_s = reference_vehicle.stages[1].burn_time_s
    parameters = _parameters(
        second_stage_burn_time_s=0.85 * available_s,
        coast_duration_s=300.0,
        second_burn_time_s=0.1 * available_s,
    )
    budget = delta_v_budget(simulate(reference_vehicle, parameters, physics, 1.0))
    assert budget.relative_closure_residual < 1e-8


def test_the_coasting_decision_vector_round_trips(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> None:
    """Eight scaled variables convert to parameters and back unchanged."""
    problem = AscentProblem(
        vehicle=reference_vehicle, target=target_orbit, time_step_s=2.0, allow_coast=True
    )
    assert len(problem.bounds) == 8
    assert len(problem.parameter_names) == 8
    assert problem.default_initial_guess == DEFAULT_COAST_INITIAL_GUESS
    assert problem.bounds == COAST_BOUNDS
    for value, (lower, upper) in zip(DEFAULT_COAST_INITIAL_GUESS, COAST_BOUNDS, strict=True):
        assert lower <= value <= upper

    recovered = problem.scaled_vector(problem.parameters(DEFAULT_COAST_INITIAL_GUESS))
    for original, value in zip(DEFAULT_COAST_INITIAL_GUESS, recovered, strict=True):
        assert value == pytest.approx(original)

    with pytest.raises(ValueError, match="decision vector must have 8"):
        problem.parameters(DEFAULT_COAST_INITIAL_GUESS[:6])


def test_the_propellant_margin_reports_an_overdrawn_second_stage(
    reference_vehicle: LaunchVehicle, target_orbit: TargetOrbit
) -> None:
    """The two burns together are held inside the propellant by a constraint.

    The clamp inside ``parameters`` keeps the trajectory flyable, so the
    optimiser would see no penalty for asking for more propellant than the stage
    carries unless the margin said so. This is the check that it does.
    """
    problem = AscentProblem(
        vehicle=reference_vehicle, target=target_orbit, time_step_s=4.0, allow_coast=True
    )
    feasible = (1.2, 0.9, 0.47, -1.4, 0.70, 1.0, 3.0, 0.2)
    overdrawn = (1.2, 0.9, 0.47, -1.4, 0.90, 1.0, 3.0, 0.3)
    assert problem.inequality_margins(feasible)[2] == pytest.approx(0.10)
    assert problem.inequality_margins(overdrawn)[2] == pytest.approx(-0.20)

    available_s = reference_vehicle.stages[1].burn_time_s
    clamped = problem.parameters(overdrawn)
    assert clamped.total_second_stage_burn_time_s == pytest.approx(available_s)


@pytest.fixture(scope="session")
def high_orbit_solutions() -> tuple[AscentSolution, AscentSolution]:
    """The direct and coasting solves for the high orbit, warm started."""
    target = TargetOrbit(
        altitude_m=HIGH_ORBIT_ALTITUDE_M, inclination_rad=math.radians(28.5)
    )

    def solve(allow_coast: bool, warm_start: tuple[float, ...]) -> AscentSolution:
        problem = AscentProblem(
            vehicle=FALCON_9_BLOCK_5,
            target=target,
            time_step_s=COMPARISON_TIME_STEP_S,
            allow_coast=allow_coast,
        )
        return solve_max_payload(
            problem,
            nudged_warm_start(warm_start, 0.005),
            coarse=NelderMeadOptimizer(max_iterations=0),
            refine=SlsqpOptimizer(max_iterations=60),
        )

    return solve(False, DIRECT_WARM_START), solve(True, COAST_WARM_START)


def test_coasting_carries_more_payload_to_a_high_orbit(
    high_orbit_solutions: tuple[AscentSolution, AscentSolution],
) -> None:
    """A burn, coast, burn ascent beats a direct ascent to 600 km.

    Both solves must converge and satisfy every constraint before their payloads
    are compared, because the payload of a run that stopped on its iteration
    limit is not an optimum. The recorded gain is about 7500 kg on a 16500 kg
    direct ascent; the threshold is set at 5000 kg, far enough below the measured
    value to survive a change of optimiser settings and far enough above zero to
    fail if the coast stopped helping.
    """
    direct, coast = high_orbit_solutions
    for name, solution in (("direct", direct), ("coasting", coast)):
        assert solution.converged, f"the {name} solve did not converge: {solution.status}"
        assert solution.max_constraint_violation < MAX_CONSTRAINT_VIOLATION, (
            f"{name}: largest violation {solution.max_constraint_violation:.3e}"
        )
    assert coast.payload_mass_kg - direct.payload_mass_kg > 5000.0


def test_the_coasting_optimum_is_a_transfer_ellipse(
    high_orbit_solutions: tuple[AscentSolution, AscentSolution],
) -> None:
    """The solve finds the textbook profile rather than an arbitrary one.

    The optimiser is free to choose any coast at all, including none. What it
    chooses is a long first burn onto an ellipse, a coast of most of an hour,
    and a short circularisation burn, which is the transfer the problem has when
    it is solved by hand. The coast also has to be strictly inside its bounds,
    or the reported optimum would be the search box speaking rather than the
    physics.
    """
    _, coast = high_orbit_solutions
    parameters = coast.parameters
    lower, upper = COAST_BOUNDS[6]
    scaled_coast = coast.scaled_vector[6]
    assert lower < scaled_coast < upper
    assert parameters.coast_duration_s > 1000.0
    assert 0.0 < parameters.second_burn_time_s < 0.1 * parameters.second_stage_burn_time_s
    assert "ballistic coast" in coast.trace.phase_names
    assert coast.trace.time_s[-1] > 3000.0


def test_the_comparison_table_reports_both_profiles(
    high_orbit_solutions: tuple[AscentSolution, AscentSolution],
) -> None:
    """The table names the coast on one side and nothing on the other."""
    direct, coast = high_orbit_solutions
    target = TargetOrbit(
        altitude_m=HIGH_ORBIT_ALTITUDE_M, inclination_rad=math.radians(28.5)
    )
    text = format_coast_comparison(direct, coast, target)
    assert "| Quantity" in text
    assert "Direct ascent" in text
    assert "Burn, coast, burn" in text
    assert f"{coast.parameters.coast_duration_s:.1f} s" in text
    assert "none" in text
    gain_kg = coast.payload_mass_kg - direct.payload_mass_kg
    assert f"{gain_kg:+.0f} kg" in text

    summary = format_trajectory_summary(coast, target)
    assert "Ballistic coast duration" in summary
    assert "Second stage second burn" in summary
