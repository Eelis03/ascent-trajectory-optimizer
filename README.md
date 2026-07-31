# Ascent Trajectory Optimizer

Gravity turn ascent profile optimization with a staged delta-v budget model.

[![CI](https://github.com/Eelis03/ascent-trajectory-optimizer/actions/workflows/ci.yml/badge.svg)](https://github.com/Eelis03/ascent-trajectory-optimizer/actions/workflows/ci.yml)
[![Python](https://img.shields.io/badge/python-3.12-blue)](https://www.python.org/downloads/)
[![License](https://img.shields.io/badge/license-MIT-green)](LICENSE)

## Overview

This library flies a multi-stage launch vehicle from the pad to a circular orbit
over a spherical rotating Earth, and reports where every metre per second of the
propulsion system's delta-v went: into orbital speed, into gravity loss, into
drag loss, or into steering loss. It then searches the guidance parameters for
the profile that carries the most payload to a chosen orbit without exceeding the
dynamic pressure and axial load limits.

It is aimed at launch vehicle performance and mission analysis work, where the
question is usually not what one trajectory does but how much payload a design
change is worth, and where the delta-v budget is the shared language for
answering it.

## Problem

A launch vehicle has to convert propellant into orbital speed. The rocket
equation says how much delta-v the propulsion system can produce from its mass
ratio and specific impulse. It does not say how much of that reaches the orbit.
The rest is spent holding the vehicle up against gravity while it accelerates,
pushing it through the atmosphere, and pointing the thrust away from the velocity
vector in order to steer. For a vehicle reaching low Earth orbit those three
losses come to somewhere near 1500 to 2000 m/s, which is 15 to 20 percent of the
total, and they trade against one another: turning over earlier cuts the gravity
loss and raises the dynamic pressure, turning over later does the reverse.

The problem this project solves is therefore stated as an optimisation:

- given a staged vehicle with published masses, thrusts and specific impulses,
- given a standard atmosphere and a Mach dependent drag coefficient,
- find the pitch kick time, the pitch kick angle, the second stage steering
  programme and the second stage burn duration
- that maximise the payload inserted into a target circular orbit,
- subject to the insertion conditions being met exactly, and to the peak dynamic
  pressure and peak axial load factor staying inside their limits,

and then report the delta-v budget of the solution so that the answer can be read
rather than merely accepted.

## Approach

The ascent is integrated in Earth-centred inertial planar polar coordinates over
a spherical, rotating Earth. The Earth rotation enters the plane as an effective
rate `omega cos(i)`, which is exact for a due east launch from a site at latitude
equal to the target inclination. The atmosphere is the U.S. Standard Atmosphere
1976, implemented exactly below 86 km from its published lapse rates and layer
base conditions, and extended above that by an exponential fitted to the 1976
tabulated densities at 86 km and 100 km. Drag is zero-lift, referenced to the
maximum frontal area, with a drag coefficient tabulated against Mach number after
the shape common to slender axisymmetric bodies. Thrust and specific impulse
follow the nozzle relation `F(p) = F_vac - A_e p` with a constant mass flow rate,
so the two published specific impulses of a stage fix its effective exit area.

Guidance is a gravity turn: a vertical rise, a pitch kick of a few degrees held
over a short window, then a zero-lift turn with the thrust along the relative
velocity vector, followed after staging by Lawden's linear tangent steering law
for the second stage. The linear tangent law is the exact optimal steering
programme for the flat Earth, uniform gravity, vacuum, constant thrust problem,
which makes it the natural two-parameter family for the vacuum phase rather than
an arbitrary curve fit.

The delta-v budget is not reconstructed after the fact. Five accumulators are
integrated alongside the state, one for each term, so the budget carries the same
order of accuracy as the trajectory and satisfies

```
ideal = delivered + gravity loss + drag loss + steering loss - rotation credit
```

to the truncation error of the integrator. On the optimised ascent that residual
is 9.3e-07 m/s against a 9001.5 m/s total, and the test suite checks that it
falls at the order of the scheme when the step is halved.

The optimisation runs in two stages. A derivative free Nelder-Mead pass on a
penalised objective moves the initial guess close to the feasible set, because a
badly aimed trial trajectory flies into the ground and the resulting terminal
state is a poor place to take a finite difference. SLSQP then solves the
constrained problem from there. SLSQP is the choice for the second stage because
the problem is exactly what it is built for: a smooth objective, three nonlinear
equality constraints for orbit insertion, two nonlinear inequality constraints for
the path limits, and simple bounds, in six variables. Gradients are forward
differences, which costs one trajectory integration per variable per iteration
and is affordable at six variables. The alternatives that were considered and
rejected are recorded in [docs/design-notes.md](docs/design-notes.md).

## Installation

Requires Python 3.12 or later.

```bash
git clone https://github.com/Eelis03/ascent-trajectory-optimizer.git
cd ascent-trajectory-optimizer
uv sync
```

Using pip instead of uv:

```bash
python -m venv .venv
.venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
```

## Usage

```python
import math

from ascent_optimizer import (
    FALCON_9_BLOCK_5,
    AscentProblem,
    TargetOrbit,
    delta_v_budget,
    format_delta_v_budget,
    solve_max_payload,
)

problem = AscentProblem(
    vehicle=FALCON_9_BLOCK_5,
    target=TargetOrbit(altitude_m=200_000.0, inclination_rad=math.radians(28.5)),
    time_step_s=0.5,
)
solution = solve_max_payload(problem)

print(f"converged: {solution.converged}")
print(f"payload: {solution.payload_mass_kg:.0f} kg")
print(format_delta_v_budget(delta_v_budget(solution.trace)))
```

Runnable examples live in `examples/`:

```bash
uv run python examples/01_reference_trajectory.py
uv run python examples/02_optimize_payload.py
uv run python examples/03_step_convergence.py
uv run python examples/04_sensitivity.py
```

Each accepts `--figure-dir outputs` to write figures, and the two that optimise
accept `--max-iterations` and `--coarse-iterations` to shorten the search.

## Results

Every number in this section is the output of a command shown above, at the
default configuration: the Falcon 9 Block 5 in its expendable configuration, a
200 km circular target orbit at 28.5 degrees inclination, a 0.5 s integration
step, a 35 kPa dynamic pressure limit and a 6 g axial load factor limit.

### The delta-v budget

This is the headline result, from `examples/02_optimize_payload.py`.

| Term                                           |          m/s |
| ---------------------------------------------- | ------------ |
| Gravity loss                                   |       1528.3 |
| Drag loss                                      |         48.4 |
| Steering loss                                  |         66.3 |
| Earth rotation credit (centrifugal term)       |         -4.2 |
| Total losses                                   |       1638.8 |
| Delta-v delivered (Earth-relative speed gain)  |       7362.7 |
| Ideal delta-v (integral of thrust over mass)   |       9001.5 |
| Closure residual                               |     9.32e-07 |

The propulsion system produces 9001.5 m/s. The vehicle keeps 7362.7 m/s of it,
which is the Earth-relative speed needed for a 200 km circular orbit once the
421.6 m/s the rotating Earth contributes at that radius is taken off the 7784.3
m/s inertial circular speed. The other 1638.8 m/s is spent, 93 percent of it on
gravity. The rows sum to the ideal delta-v with a residual of 9.3e-07 m/s, which
is one part in 1e10 and is the truncation error of the integrator, not a
modelling gap.

The large gravity loss and small drag loss are the expected shape for a vehicle
of this thrust to weight ratio. Drag costs less than 1 percent of the budget
because the maximum dynamic pressure constraint keeps the vehicle out of the
dense atmosphere; the sensitivity study below shows the constraint is worth about
24 times more payload than the drag coefficient itself.

### The optimised ascent

| Quantity                       |                                  Value |
| ------------------------------ | -------------------------------------- |
| Payload to target orbit        |                               25713 kg |
| Target orbit                   |                        200 km circular |
| Pitch kick time                |                                11.83 s |
| Pitch kick angle               |                              1.730 deg |
| First stage cut-off time       |                                152.3 s |
| Altitude at cut-off            |                                69.2 km |
| Relative speed at cut-off      |                               2617 m/s |
| Second stage burn time         |                                374.0 s |
| Time of insertion              |                                530.3 s |
| Peak dynamic pressure          |                              34.99 kPa |
| Dynamic pressure limit         |                              35.00 kPa |
| Peak axial load factor         |                                5.163 g |
| Axial load factor limit        |                                6.000 g |
| Insertion altitude error       |                           -4.587e-02 m |
| Insertion radial velocity      |                         -1.556e-04 m/s |
| Insertion speed error          |                         -3.037e-05 m/s |
| Largest constraint violation   |                              4.587e-05 |
| Optimiser                      |                 Nelder-Mead then SLSQP |
| Converged                      |                                    yes |
| Optimiser status               |   Optimization terminated successfully |
| SLSQP iterations               |                                     53 |
| Trajectory evaluations         |                                    899 |

The solve converges. The dynamic pressure constraint is active at the optimum,
which is the expected shape of the trade: a shallower ascent spends less delta-v
on gravity but stays low and fast for longer, so the maximum payload profile is
the shallowest one the structural limit allows. The axial load factor is slack at
5.163 g. Insertion is met to 4.6 cm of altitude and 1.6e-04 m/s of radial
velocity.

### Comparison with the published capability

| Quantity                 |                                                Value |
| ------------------------ | ---------------------------------------------------- |
| Published payload        |                                             22800 kg |
| Modelled payload         |                                             25713 kg |
| Discrepancy              |                                             +2913 kg |
| Discrepancy, relative    |                                              +12.8 % |
| Published orbit          | low Earth orbit, 28.5 degree inclination, expendable |
| Source                   |          SpaceX, Falcon User's Guide, September 2021 |

The model over-predicts by 12.8 percent, and it should. It carries no flight
performance reserve, which for a vehicle of this size is roughly 1.5 percent of
second stage propellant held back against dispersions, or about 1600 kg of
payload. It carries no residual or unusable propellant, no pressurant and no
attitude control propellant, which is another 700 kg or so. It does not throttle
through maximum dynamic pressure or before cut-off, so it flies a higher average
thrust than the real vehicle does. It is planar, so it spends nothing on out of
plane steering. Those items account for most of the gap.

Two further disagreements are worth stating rather than hiding.

- The stage masses are third-party estimates, not published data. SpaceX does not
  publish a stage mass breakdown. Summing the estimated stage masses with the
  modelled payload gives a liftoff mass of 572013 kg against the 549054 kg SpaceX
  publishes for this vehicle, a 4.2 percent disagreement. Since the payload
  elasticity to second stage dry mass is -0.155, a mass estimate wrong by a few
  percent moves the answer by a few hundred kilogrammes on its own.
- The published thrust and specific impulse figures are not exactly
  self-consistent. Taking the mass flow rate from the vacuum thrust and vacuum
  specific impulse, and the sea level thrust from the sea level specific impulse,
  gives a first stage sea level thrust of 7.460 MN against a published 7.607 MN, a
  1.9 percent difference. The model uses the derived value so that all four
  published numbers are used consistently through one nozzle relation.

### The pitch kick is what the trajectory turns on

From `examples/01_reference_trajectory.py`, holding every other parameter at the
initial guess and varying only the kick angle:

| Kick angle | Reached the ground | Maximum altitude | Peak dynamic pressure | Altitude at cut-off | Relative speed at cut-off |
| --- | --- | --- | --- | --- | --- |
| 1.00 deg | no | 519.2 km | 31.1 kPa | 102.5 km | 2438 m/s |
| 1.50 deg | no | 381.9 km | 32.7 kPa | 89.2 km | 2553 m/s |
| 1.80 deg | no | 285.3 km | 34.1 kPa | 80.0 km | 2630 m/s |
| 2.00 deg | no | 224.7 km | 35.2 kPa | 73.6 km | 2681 m/s |
| 2.50 deg | no | 114.3 km | 38.9 kPa | 57.6 km | 2802 m/s |
| 3.00 deg | yes | 53.2 km | 1512.1 kPa | 42.3 km | 2901 m/s |

Two degrees of kick angle is the difference between a trajectory that overshoots
to 519 km and one that flies into the ground. That sensitivity is the reason the
search box on the kick angle is narrow, and the reason the solve begins with a
derivative free pass rather than handing a raw initial guess to a gradient
method.

### Integration convergence

From `examples/03_step_convergence.py`, flying the same fixed profile at halving
time steps:

| Step | Final radius | Final relative speed | Budget closure residual |
| --- | --- | --- | --- |
| 4.000 s | 6658475.4688 m | 7836.483858 m/s | 1.828e-03 m/s |
| 2.000 s | 6663372.1680 m | 7821.122123 m/s | 1.355e-04 m/s |
| 1.000 s | 6663422.5762 m | 7820.950868 m/s | 1.168e-05 m/s |
| 0.500 s | 6663412.6613 m | 7820.979552 m/s | 8.369e-07 m/s |
| 0.250 s | 6663411.4905 m | 7820.982761 m/s | 5.556e-08 m/s |
| 0.125 s | 6663411.2328 m | 7820.983372 m/s | 3.567e-09 m/s |

The budget closure residual falls by a factor of between 14 and 16 per halving,
which is the fourth order behaviour of the scheme. The terminal state converges
more slowly, at between four and eight per halving, because the tabulated drag
coefficient and the standard atmosphere lapse rate are continuous but not
continuously differentiable and contribute a lower order term wherever the
trajectory crosses a table node. At the 0.5 s step used throughout, halving the
step moves the final radius by 2.7e-07 of its value and the final relative speed
by 5.6e-07 of its value, both inside the 1e-05 integration tolerance this project
works to.

### Sensitivity

From `examples/04_sensitivity.py`, perturbing each parameter by 2 percent in each
direction and re-optimising the whole ascent for every case. Elasticity is
`d log(payload) / d log(parameter)`, by central difference. All twelve perturbed
solves converged.

| Parameter                                  |    Low (kg) |   High (kg) |  Range (kg) |    Elasticity |
| ------------------------------------------ | ----------- | ----------- | ----------- | ------------- |
| first stage vacuum specific impulse (2%)   |       24819 |       26485 |       +1666 |        +1.624 |
| second stage vacuum specific impulse (2%)  |       24803 |       26611 |       +1808 |        +1.758 |
| first stage dry mass (2%)                  |       25783 |       25647 |        -136 |        -0.132 |
| second stage dry mass (2%)                 |       25793 |       25633 |        -160 |        -0.155 |
| drag coefficient (2%)                      |       25718 |       25707 |         -11 |        -0.010 |
| dynamic pressure limit (2%)                |       25475 |       25740 |        +264 |        +0.258 |

The conclusion the numbers support is that this design is propulsion limited, not
aerodynamics limited. Specific impulse dominates everything else by an order of
magnitude, and second stage specific impulse slightly beats first stage specific
impulse because it acts on the whole remaining mass all the way to insertion. The
drag coefficient is worth almost nothing: a 20 percent error in the drag data,
far larger than the tabulated curve is likely to be wrong by, would move the
payload by about 50 kg. The dynamic pressure limit is worth about 24 times more
than the drag coefficient, which is the same point stated the other way round:
what the atmosphere costs this vehicle is not the drag it produces but the
constraint it imposes on how early the vehicle may turn over. The elasticity of
the dynamic pressure limit is also one-sided in a way the table hides: relaxing
the limit above about 35.3 kPa buys nothing at all, because at that point the
constraint stops being active and the unconstrained optimum takes over at 25740
kg.

## Architecture

Five layers, each with one job. Nothing in `model` or `algorithm` performs input
or output; nothing outside `analysis` formats text or draws; nothing in
`examples` contains logic.

| Module | Responsibility |
| --- | --- |
| `src/ascent_optimizer/model/constants.py` | Earth and standard-gravity constants, each with its source |
| `src/ascent_optimizer/model/atmosphere.py` | U.S. Standard Atmosphere 1976, layer base pressures computed by recursion |
| `src/ascent_optimizer/model/aerodynamics.py` | Mach dependent drag coefficient, dynamic pressure, drag force |
| `src/ascent_optimizer/model/gravity.py` | Inverse-square gravity for a spherical Earth |
| `src/ascent_optimizer/model/vehicle.py` | Stage and vehicle records, thrust and specific impulse against ambient pressure |
| `src/ascent_optimizer/model/reference.py` | The Falcon 9 Block 5 built from published specifications, and the figures it is compared against |
| `src/ascent_optimizer/algorithm/state.py` | The flight state a guidance law is allowed to see |
| `src/ascent_optimizer/algorithm/guidance.py` | `GuidanceLaw` Protocol, vertical rise, pitch kick, zero-lift turn, linear tangent steering |
| `src/ascent_optimizer/algorithm/optimizer.py` | `ConstrainedOptimizer` Protocol, SLSQP and Nelder-Mead wrappers, constraint violation |
| `src/ascent_optimizer/pipeline/phases.py` | The free parameters of an ascent and the phase schedule they define |
| `src/ascent_optimizer/pipeline/dynamics.py` | Planar equations of motion plus the five delta-v budget accumulators |
| `src/ascent_optimizer/pipeline/integrator.py` | Fixed step Runge-Kutta with exact phase boundaries |
| `src/ascent_optimizer/pipeline/trajectory.py` | Trajectory integration producing a structured trace |
| `src/ascent_optimizer/pipeline/ascent_problem.py` | Objective, constraints, scaling and the maximum payload solve |
| `src/ascent_optimizer/analysis/budget.py` | The delta-v budget read off a trace, with its closure residual |
| `src/ascent_optimizer/analysis/sensitivity.py` | Parameter perturbation, re-optimisation and elasticities |
| `src/ascent_optimizer/analysis/report.py` | Text tables, returned as strings rather than printed |
| `src/ascent_optimizer/analysis/figures.py` | Matplotlib figures, written to disk with the Agg backend |
| `examples/` | Four wiring scripts that build a problem, call the library and print what comes back |

## Testing

```bash
uv run pytest
uv run ruff check .
uv run mypy
```

The suite has three tiers: property and invariant tests covering the mathematics,
regression tests pinning recorded behaviour, and integration tests running each
example script under a reduced iteration count. It runs 105 tests in about 30
seconds.

The invariant tier includes the checks that matter most for a project of this
kind. With gravity, drag, atmosphere and Earth rotation all switched off and the
thrust held along the velocity vector, the integrator reproduces the Tsiolkovsky
rocket equation to 1e-06 m/s out of 9157 m/s. Mass decreases monotonically and
ends exactly at the payload plus second stage dry mass. The atmosphere reproduces
all eight published layer base pressures to one unit in the last published digit
and the published densities to five significant figures. The delta-v budget terms
sum to the ideal delta-v with a residual below 1e-08 of it, and that residual
falls at the order of the scheme when the step is halved. The optimiser is
required to converge, to improve on its initial guess, and to satisfy every
constraint at the solution, with the largest violation reported in the failure
message rather than assumed to be zero.

Two rules govern every tolerance in the suite, and both are written into the
docstrings of the tests they apply to.

The first is that only reproducible values are pinned. A value produced by an
iterative solve that did not converge is not reproducible, because the path an
SLSQP run takes through a flat region near an optimum depends on the order in
which a BLAS kernel reduces a dot product. The regression tier therefore pins two
different kinds of thing at two different tolerances. Fixed-parameter trajectory
outputs, which involve no search, are pinned at 1e-08 relative. The optimiser
result is pinned only as a converged objective, at 5 kg of payload, and the test
asserts convergence first and reports the status if it fails rather than
comparing a last iterate against a baseline. The parameter vector is never
pinned.

The second is that tolerances come from the measurement, not from the error that
happened to be observed. The rocket equation tolerance is derived by fitting the
fourth order error constant across three step sizes and taking thirty times the
value it predicts at the step in use. The regression tolerance of 1e-08 relative
comes from counting the transcendental function evaluations along the trajectory,
about 4300, bounding the accumulated last-bit spread at 1e-12 relative, and
measuring how much the dynamics amplify an early perturbation, which is a factor
of at most 0.3. The payload tolerance of 5 kg is twice the 2.5 kg spread measured
across twelve converged runs at different `ftol` and finite difference settings,
so the comparison does not sit on its own boundary, and it is an order of
magnitude below the 48 kg that a change of one part in a thousand in second stage
specific impulse produces, so it still fails on a real model change.

## References

Models and methods:

- NOAA, NASA and USAF. "U.S. Standard Atmosphere, 1976". NOAA-S/T 76-1562,
  U.S. Government Printing Office, Washington DC, 1976.
  https://ntrs.nasa.gov/citations/19770009539
- National Imagery and Mapping Agency. "Department of Defense World Geodetic
  System 1984". NIMA TR8350.2, 3rd edition, amendment 1, 2000. Earth radius,
  gravitational parameter and rotation rate.
  https://earth-info.nga.mil/php/download.php?file=coord-wgs84
- Culler, G. J. and Fried, B. D. "Universal Gravity Turn Trajectories". Journal
  of Applied Physics, volume 28, number 6, 1957, pages 672 to 676.
  DOI [10.1063/1.1722828](https://doi.org/10.1063/1.1722828)
- Lawden, D. F. "Optimal Trajectories for Space Navigation". Butterworths,
  London, 1963, chapter 3. The linear tangent steering law.
  https://catalog.hathitrust.org/Record/001620792
- McHenry, R. L., Long, A. D., Cockrell, B. F., Thibodeau, J. R. and Brand, T. J.
  "Space Shuttle Ascent Guidance, Navigation and Control". Journal of the
  Astronautical Sciences, volume 27, number 1, 1979, pages 1 to 38.
  https://ntrs.nasa.gov/citations/19790048206
- Sutton, G. P. and Biblarz, O. "Rocket Propulsion Elements". 9th edition, Wiley,
  2017. ISBN 978-1-118-75388-0. Nozzle thrust against ambient pressure in section
  3.3, launch vehicle drag coefficient and dynamic pressure in section 4.4.
- Hoerner, S. F. "Fluid-Dynamic Drag". Published by the author, Bakersfield CA,
  1965, chapters 6 and 16. Drag of bodies of revolution, transonic and supersonic
  wave drag. https://catalog.hathitrust.org/Record/001621843
- Wiesel, W. E. "Spaceflight Dynamics". 3rd edition, Aphelion Press, 2010,
  chapter 4. The loss decomposition of a powered ascent.
  ISBN 978-1-4524-8938-1.
- Kraft, D. "A Software Package for Sequential Quadratic Programming". Technical
  Report DFVLR-FB 88-28, DLR German Aerospace Center, Institute for Flight
  Mechanics, Cologne, 1988. The SLSQP implementation SciPy wraps.
  https://degenerateconic.com/uploads/2018/03/DFVLR_FB_88_28.pdf
- Nelder, J. A. and Mead, R. "A Simplex Method for Function Minimization". The
  Computer Journal, volume 7, number 4, 1965, pages 308 to 313.
  DOI [10.1093/comjnl/7.4.308](https://doi.org/10.1093/comjnl/7.4.308)
- Hairer, E., Norsett, S. P. and Wanner, G. "Solving Ordinary Differential
  Equations I: Nonstiff Problems". 2nd edition, Springer, 1993, section II.1.
  DOI [10.1007/978-3-540-78862-1](https://doi.org/10.1007/978-3-540-78862-1)
- Betts, J. T. "Survey of Numerical Methods for Trajectory Optimization". Journal
  of Guidance, Control, and Dynamics, volume 21, number 2, 1998, pages 193 to 207.
  DOI [10.2514/2.4231](https://doi.org/10.2514/2.4231)
- Ross, I. M. and Karpenko, M. "A review of pseudospectral optimal control: from
  theory to flight". Annual Reviews in Control, volume 36, number 2, 2012, pages
  182 to 197.
  DOI [10.1016/j.arcontrol.2012.09.002](https://doi.org/10.1016/j.arcontrol.2012.09.002)
- Rao, A. V. "A Survey of Numerical Methods for Optimal Control". Advances in the
  Astronautical Sciences, volume 135, 2009, pages 497 to 528. AAS paper 09-334.
  https://www.anilvrao.com/Publications/ConferencePublications/trajectorySurveyAAS.pdf

Vehicle data:

- SpaceX. "Falcon User's Guide". Revision of September 2021. Thrusts, fairing
  diameter, total vehicle mass and payload capability.
  https://snebulos.mit.edu/projects/reference/commercial/falcon-users-guide-2021-09.pdf
- Kyle, E. "SpaceX Falcon 9 v1.2 Data Sheet". Space Launch Report, 2018. Stage
  gross and empty masses and engine specific impulses. These are third-party
  estimates, not published data, and are treated as such throughout.
  https://web.archive.org/web/2021/http://www.spacelaunchreport.com/falcon9ft.html

Dependencies:

- [numpy](https://numpy.org/) 2.0 or later. Trace storage and array reductions.
  BSD 3-Clause. Harris, C. R. et al. "Array programming with NumPy". Nature,
  volume 585, 2020, pages 357 to 362.
  DOI [10.1038/s41586-020-2649-2](https://doi.org/10.1038/s41586-020-2649-2)
- [scipy](https://scipy.org/) 1.14 or later. `scipy.optimize.minimize` for SLSQP
  and Nelder-Mead. BSD 3-Clause. Virtanen, P. et al. "SciPy 1.0: fundamental
  algorithms for scientific computing in Python". Nature Methods, volume 17,
  2020, pages 261 to 272.
  DOI [10.1038/s41592-019-0686-2](https://doi.org/10.1038/s41592-019-0686-2)
- [matplotlib](https://matplotlib.org/) 3.9 or later. Figures, Agg backend only.
  Matplotlib license, a BSD-compatible license derived from the Python Software
  Foundation license. Hunter, J. D. "Matplotlib: a 2D graphics environment".
  Computing in Science and Engineering, volume 9, number 3, 2007, pages 90 to 95.
  DOI [10.1109/MCSE.2007.55](https://doi.org/10.1109/MCSE.2007.55)
- [pytest](https://docs.pytest.org/) 8.3 or later. Test runner. MIT.
- [ruff](https://docs.astral.sh/ruff/) 0.8 or later. Linting and import order. MIT.
- [mypy](https://mypy-lang.org/) 1.13 or later. Static type checking in strict
  mode. MIT.

## License

Released under the MIT license. See [LICENSE](LICENSE).
