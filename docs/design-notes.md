# Design notes for Ascent Trajectory Optimizer

## Method selection

### The trajectory model

The ascent is integrated in Earth-centred inertial planar polar coordinates over
a spherical, rotating Earth. The state is the radius, the downrange angle, the
radial and transverse components of the inertial velocity, and the mass. Five
further components integrate the delta-v budget alongside the state.

The equations of motion are the standard polar form with the applied specific
force from thrust and drag and the inverse-square gravitational acceleration.
Carrying the budget accumulators in the same state vector, rather than computing
them by a separate quadrature over the recorded trace, is a deliberate choice. It
makes the budget carry the same order of accuracy as the trajectory, and it turns
the budget identity into a real consistency check on the whole right-hand side
rather than a check on one post-processing routine. The identity closes to
9.3e-07 m/s on a 9001.5 m/s budget, and the test suite verifies that this residual
falls at the order of the integration scheme when the step is halved.

The budget is written in the Earth-relative frame because that is the frame launch
vehicle budgets are conventionally quoted in, and because in that frame drag is
exactly antiparallel to the velocity and a zero-lift gravity turn has exactly zero
steering loss. Writing the rate of change of relative speed in the rotating frame
gives

```
d|u|/dt = (F/m) cos(alpha) - D/m - g sin(gamma) + omega^2 r sin(gamma)
```

The Coriolis term drops out because it is perpendicular to the relative velocity
and therefore cannot change its magnitude. The remaining frame term, the
centrifugal one, is small and is reported as a separate row so the table sums
exactly. The much larger benefit of launching from a rotating Earth appears in the
delivered term instead, because the relative speed needed at insertion is the
inertial circular speed less `omega r`, which is 421.6 m/s at 200 km.

Assumptions this depends on, and where they hold: the vehicle flies at zero
incidence except during the pitch kick, so lift is not modelled and the small
commanded angle of attack is charged to the budget as a steering loss rather than
as induced drag. That is a good approximation for a gravity turn, which exists
precisely to keep the angle of attack near zero, and a poor one for any ascent
that deliberately flies at incidence.

Reference: Wiesel, W. E., "Spaceflight Dynamics", 3rd edition, Aphelion Press,
2010, chapter 4, for the loss decomposition of a powered ascent.

### The atmosphere

The U.S. Standard Atmosphere 1976 is implemented exactly below 86 km. The layer
base pressures are computed by recursion from the sea level value through the
published lapse rates rather than typed in from the table, so the published table
acts as an independent check on the implementation rather than as its input. All
eight base pressures come out within one unit in the last published digit.

Above 86 km the standard is defined by diffusive equilibrium of the individual
species, which requires a numerical integration of the number densities. That
region is replaced by an exponential extrapolation whose scale height is fitted to
the densities the standard tabulates at 86 km and 100 km. The substitution is not
assumed harmless; it is measured. Over the reference ascent the region above 86 km
contributes 0.004 m/s of drag loss out of 48 m/s, and a test asserts that it stays
below 0.05 m/s.

Reference: NOAA, NASA and USAF, "U.S. Standard Atmosphere, 1976", NOAA-S/T
76-1562, 1976.

### The guidance parameterisation

The first stage flies a classical gravity turn: a vertical rise, a pitch kick, and
then a zero-lift turn with the thrust along the relative velocity vector. The kick
is a raised sine squared bump rather than a step, so the commanded attitude enters
and leaves the kick window without a corner, which keeps the trajectory a
continuously differentiable function of the kick angle. That matters because the
gradients are forward differences.

The second stage flies Lawden's linear tangent law, `tan(pitch) = A + B t`. For a
flat Earth with uniform gravity, no atmosphere and constant thrust this is the
exact optimal steering programme obtained from the Euler-Lagrange equations of the
minimum-propellant problem. It is therefore the natural two-parameter family for a
vacuum phase, and it is the family the Space Shuttle powered explicit guidance and
its operational descendants linearise about. Using it means the second stage
programme is a restriction of the true optimal control rather than an arbitrary
curve with two knobs.

References: Culler, G. J. and Fried, B. D., "Universal Gravity Turn Trajectories",
Journal of Applied Physics, volume 28, number 6, 1957, pages 672 to 676,
DOI 10.1063/1.1722828. Lawden, D. F., "Optimal Trajectories for Space Navigation",
Butterworths, 1963, chapter 3.

### The optimiser

The solve runs in two stages: a derivative free Nelder-Mead pass on a penalised
objective, then SLSQP on the constrained problem.

SLSQP is the choice for the actual solve. The problem is a smooth objective, three
nonlinear equality constraints for orbit insertion, two nonlinear inequality
constraints for the path limits, and simple bounds, in six variables. Sequential
quadratic programming solves exactly that: at each iterate it builds a quadratic
model of the Lagrangian subject to linearisations of the constraints. Nothing
about the problem suggests a method that treats constraints by penalty or by
projection would do better. Gradients are forward differences, costing one
trajectory integration per variable per iteration, which at six variables is about
seven integrations per iteration and about 900 for a whole solve, or fifteen
seconds.

The derivative free first pass exists for a specific reason rather than as a
precaution. A gravity turn is extremely sensitive to the kick angle: with every
other parameter held fixed, 1.0 degrees overshoots to a 519 km apogee and 3.0
degrees flies into the ground. Any initial guess that is even slightly off puts the
vehicle in a region where the terminal state is the impact point, and a finite
difference taken there says nothing useful about the optimum. Nelder-Mead does not
evaluate gradients, so it is indifferent to that, and about 280 evaluations of a
penalised objective are enough to reach the neighbourhood of the feasible set.

The objective is the negative payload, scaled to units of 20 tonnes. Because that
is linear in the decision vector, all the nonlinearity of the problem sits in the
constraints, which is the well-conditioned place for it. Every variable is scaled
so that a unit change is a change of comparable physical significance, so a single
forward difference step serves all six.

References: Kraft, D., "A Software Package for Sequential Quadratic Programming",
DFVLR-FB 88-28, 1988. Nelder, J. A. and Mead, R., "A Simplex Method for Function
Minimization", The Computer Journal, volume 7, number 4, 1965, pages 308 to 313,
DOI 10.1093/comjnl/7.4.308.

### The coast between the two second stage burns

The second stage may fly either a single burn to insertion or a burn, coast, burn
sequence. The coast is described by two parameters, its duration and the duration
of the burn that follows it, and both default to zero, so a schedule built
without them is the direct ascent exactly. That is deliberate: the coast is an
addition to the model rather than a change to it, and every result recorded
before it existed is still the result of the same code path. A test asserts the
phase schedule is unchanged when the coast is zero.

Two decisions inside it are worth recording.

The same linear tangent steering law spans both burns from one epoch rather than
each burn carrying its own coefficients. In Lawden's theory the thrust direction
follows the primer vector, which evolves continuously through a coast arc because
the coast is unpowered rather than absent from the problem. A single linear
tangent programme across the whole vacuum phase is therefore the restriction of
the optimal control to a two-parameter family, in the same sense that the single
burn version is. Giving the second burn its own intercept and slope would have
added two more variables to a search that already costs one trajectory
integration per variable per iteration, and would have made the guidance a
piecewise curve fit rather than a restriction of anything.

The propellant limit is a constraint, not only a clamp. The two burns together
cannot exceed what the stage carries, and the decision vector is clamped so that
a trial point can never ask for propellant that does not exist and produce an
unflyable trajectory. A clamp alone would be invisible to the optimiser, which
would see no penalty for asking, so the fraction of propellant left unspent is
also returned as an inequality margin. The clamp keeps the trajectory flyable;
the margin is what the optimiser steers by.

### The orbit reached at insertion

The solve constrains insertion as three residuals, in radius, radial velocity and
transverse velocity, because that is the form SLSQP wants. The same information
read as a conic is the form a mission is quoted in, so the terminal state is also
converted into its osculating two-body orbit and reported as a perigee, an
apogee, an eccentricity and a period.

Three decisions inside that are worth recording.

The velocity used is the inertial one, not the Earth-relative one the delta-v
budget is written in. An orbit is an inertial object; the relative velocity would
give a conic that no body follows. The two differ by 421.6 m/s at the reference
insertion, which is large enough that using the wrong one would not look wrong,
it would look like a slightly eccentric orbit.

A state whose specific energy is not negative raises rather than returning. The
semi-major axis is `-mu / (2 E)`, so a parabola or a hyperbola gives a
non-positive value and a period that is the square root of a negative number. A
solve that flew off is a real possibility for an optimiser handed a bad start,
and reporting it as an orbit with a NaN period would hide it. The parabola itself
is never reached in practice: squaring the rounded escape speed lands about
7e-09 J/kg below zero, which is a genuine ellipse of 2.7e22 m and is reported as
one.

The eccentricity comes from the eccentricity vector rather than from the energy
and the angular momentum. The two expressions

```
e = |(v x h) / mu - r_hat|
e = sqrt(1 + 2 E h^2 / mu^2)
```

are the same quantity rearranged, and they behave completely differently at a
circle. The bracket in the second is a difference of terms of order one holding a
value of `e^2`: at an eccentricity of 1e-04 it has spent eight of its sixteen
digits, and at 1e-08 it rounds to zero and reports a perfect circle, or to a
negative number whose square root is a NaN, depending on which way the last bits
fell. The components of the eccentricity vector are each a small residue of
quantities of order mu, so they hold their absolute accuracy however near the
orbit is to a circle. On a constructed ellipse of eccentricity 1e-07 the vector
returns 1.000000e-07 and the bracket returns 9.88e-08; at the reference insertion
the vector returns 2.485e-08 and the bracket returns 1.490e-08, which is not a
smaller answer but a noisier one. Insertion into a circular orbit is the ordinary
case in this package rather than an edge case, which is what makes the choice
worth recording. `tests/test_orbit.py` recovers a constructed eccentricity from
1e-08 to 1e-02 to one part in a million.

What the elements are not is a prediction. They are osculating, so they describe
the conic the vehicle is on at the last sample, under a point-mass gravity field
with no J2 term and with the atmosphere it is still in ignored. At 200 km both
of those matter over hours rather than over the ascent, but the number is a
statement about the state at insertion and not about where the payload is later.

Reference: Bate, R. R., Mueller, D. D. and White, J. E., "Fundamentals of
Astrodynamics", Dover, 1971, chapter 1.

### The integrator

Classical fourth order Runge-Kutta at a fixed step, with each phase divided into a
whole number of equal substeps so that a phase always ends exactly on its
boundary. That matters twice over: staging and fairing jettison happen at the
times the schedule says they do, and the terminal state is a continuous function
of the phase durations, which is what makes the forward differences meaningful.

The same reasoning drove a change to the guidance layer that is worth recording,
because it was found by measurement rather than by inspection. The gravity turn
was first written as a single law with a branch on the kick time. That put a step
discontinuity in the right-hand side at a time that did not coincide with an
integrator step boundary, and it cost three orders of convergence: the final radius
moved by 380 m per halving at a 0.5 s step instead of 1.2 m. Giving the vertical
rise, the pitch kick and the zero-lift turn each their own phase puts every
guidance switch exactly on a step boundary, and the fourth order behaviour comes
back. The residual departure from fourth order at the finest steps is the
tabulated drag coefficient and the standard atmosphere lapse rate, which are
continuous but not continuously differentiable at table nodes. That is a property
of the published data, not a modelling choice, and smoothing it would replace a
documented standard with an undocumented fit.

Reference: Hairer, E., Norsett, S. P. and Wanner, G., "Solving Ordinary
Differential Equations I: Nonstiff Problems", 2nd edition, Springer, 1993, section
II.1, DOI 10.1007/978-3-540-78862-1.

## Rejected alternatives

### Adaptive step integration

An embedded Runge-Kutta pair with error control, or SciPy's `solve_ivp`, would
give a step size chosen by the solver rather than by the analyst. It was rejected
because an adaptive integrator makes the terminal state a discontinuous function
of the parameters. The step sequence changes when the error estimate crosses its
threshold, and the resulting jumps are small but are of the same order as a
forward difference perturbation, which destroys the gradients. It would have
bought a slightly cheaper integration for a given accuracy, and would have cost
the ability to differentiate the trajectory at all. The fixed step is verified
instead: the step halving test measures whether it meets the stated tolerance.

### Differential evolution or another global optimiser

`scipy.optimize.differential_evolution` would remove the need for an initial guess
and would be robust against the impact region. It was rejected on cost. A
population-based search over six variables needs of the order of ten thousand
objective evaluations, and each evaluation is a 13 ms trajectory integration, so a
single solve would take two to three minutes and the twelve-case sensitivity study
would take half an hour. The two-stage Nelder-Mead then SLSQP solve reaches the
same answer in fifteen seconds. It would have bought independence from the initial
guess; the bounded search box and the derivative free first pass buy most of that
for a fraction of the cost.

### Trust region constrained optimisation

`scipy.optimize.minimize` with `method="trust-constr"` handles the same constraint
structure as SLSQP and generally has better global convergence properties. It was
rejected because it wants second derivative information or a good Hessian
approximation to earn that advantage, and with forward difference gradients the
Hessian would be finite differenced twice, which for six variables is
twenty-eight integrations per Hessian. The BFGS update SLSQP applies to the
Lagrangian gets the same job done from first derivatives alone. It would have
bought a stronger convergence guarantee at roughly four times the cost per
iteration.

### Analytic or algorithmic derivatives

Hand-differentiating the trajectory, or running the integration under an automatic
differentiation tool, would give exact gradients and would remove the finite
difference step from the tolerance discussion entirely. It was rejected because
the dependency list is fixed at numpy, scipy and matplotlib, and because
hand-differentiating an integration through a phase schedule with discrete mass
drops is a large amount of code whose correctness is hard to establish. It would
have bought exact gradients and a factor of about six in solve time.

### An indirect formulation

Deriving the costate equations and solving the two-point boundary value problem
would give the true optimal control rather than the best member of a
parameterised family. It was rejected for this project because the indirect
approach needs an initial guess for the costates, which have no physical
interpretation and no obvious starting value, and because path constraints such as
a maximum dynamic pressure enter an indirect formulation as constrained arcs whose
entry and exit times have to be found as part of the solution. That is the right
tool for a production ascent optimisation and the wrong one for a project whose
purpose is to show where the delta-v goes. What it would have bought is discussed
under limitations below.

### Pinning the optimiser's parameter vector in the regression tests

The obvious regression test for an optimiser is to pin the solution vector. It was
rejected because that vector is not reproducible. Near a smooth optimum the
objective is flat, so the iterate path through that region depends on details as
small as the order in which a BLAS kernel reduces a dot product, and two machines
running identical code reach different points with the same objective value. What
is pinned instead is the converged objective, at a tolerance derived from the
optimiser's own convergence criterion, together with the constraint verdicts,
which are a property of the problem rather than of the search path. Convergence is
asserted before any comparison is made, so a run that stopped on its iteration
limit is reported rather than compared.

### Warm-starting the sensitivity solves from the baseline point itself

The sensitivity study re-optimises the ascent for each perturbed parameter, and
the obvious warm start is the baseline solution. That was tried and it gives wrong
answers in a specific, quiet way. When a perturbation relaxes an active
constraint, the baseline point becomes strictly feasible with slack, and SLSQP
terminates on it after one iteration reporting success, because the first
quadratic subproblem predicts an objective improvement below `ftol`. The result is
a converged run sitting at the old optimum, reporting no sensitivity at all. For
the dynamic pressure limit that turned a real elasticity of +0.258 into a reported
+0.231, with the high case unchanged from the baseline. The fix is to displace the
payload variable upward by half a percent before refining, so the start is
infeasible in exactly the direction the objective wants and the optimiser has to
work. Across all twelve perturbed cases the nudged warm start agrees with a cold
start to within 3 kg, at a quarter of the cost.

## Limitations closed

### Direct ascent only, no coast phase

Known limitations below carried an entry recording that the second stage burned
continuously from ignition to insertion, that there was no provision for a burn,
coast, burn sequence, and that the model was therefore restricted to low orbits
reachable by direct ascent. It is closed, and this is the record of what that
took.

What it took. One more phase in the schedule and two more variables in the
decision vector, the coast duration and the second burn duration, which is what
the limitation predicted it would take. It also took one more inequality
constraint, holding the two burns inside the propellant the stage carries, and a
generalisation of the fairing jettison logic, which previously split the single
burn in two and now splits whichever segment the jettison time falls in,
including the coast. The terminal time became free, as predicted, but the
structure of the insertion constraints did not change: they are still evaluated
at the last sample of the trace, and the last sample is now the end of the second
burn instead of the end of the only burn.

What it bought. To a 600 km circular orbit the direct ascent carries 16470 kg and
the burn, coast, burn ascent carries 24005 kg, a gain of 7536 kg, or 46 percent.
The profile the optimiser finds is the textbook one and was not prescribed
anywhere: a 369.8 s first burn onto a transfer ellipse, a 3110.5 s ballistic
coast, and a 4.2 s circularisation burn at the top. Insertion happens at 3640.8 s
instead of 530.3 s. The coast is strictly inside its bounds, so the number is the
physics speaking and not the search box.

What it cost. The reference 200 km ascent is untouched: the decision vector,
the constraint set, the phase schedule and every recorded result are the same,
and a test asserts that a schedule built with a zero coast is the direct schedule
exactly. The cost falls entirely on the coasting solve, which has eight variables
instead of six and integrates a trajectory seven times longer in flight time. The
600 km solve takes 3304 trajectory evaluations against 899 for the reference
problem, and running both profiles cold from the default initial guess takes
several minutes rather than fifteen seconds. The test suite therefore warm starts
the comparison from recorded optima and still requires both runs to converge and
to satisfy every constraint on their own.

What remains. The schedule allows one coast and two burns, not an arbitrary
sequence, so a mission needing three burns is still out of reach. The coast is
ballistic and free: nothing models the battery capacity, the thermal environment,
the propellant settling or the restart hardware that bound how long a real upper
stage may coast, so a 3110 s coast is charged nothing and a real one would be.
The steering across the coast is still the two-parameter linear tangent family
discussed above, so the same caveat that applies to the direct ascent applies
here.

## Known limitations

### The model is planar

The whole trajectory lies in one plane. The Earth rotation is carried into that
plane as an effective rate `omega cos(i)`, which is exact for a due east launch
from a site at latitude equal to the target inclination and approximate
thereafter. A real ascent is three dimensional: the launch azimuth is chosen to
reach the target inclination from the actual launch site latitude, the vehicle
performs some out of plane steering, and a dogleg may be flown to satisfy range
safety. None of that is modelled, and all of it costs delta-v the model does not
spend. Removing this limitation means integrating in three dimensions with a full
inertial to Earth-fixed transformation and adding a yaw command to the guidance,
which roughly doubles the state and adds one or two variables to the search.

### No structural or thermal limits are modelled

The only path constraints are a maximum dynamic pressure and a maximum axial load
factor, and both are modelling assumptions rather than published figures for the
reference vehicle. A real vehicle is also limited by the product of dynamic
pressure and angle of attack, which bounds the lateral bending moment; by
aerodynamic and base heating, which bounds where the fairing may be jettisoned;
by acoustic and vibration environments; and by lateral load factor. None of these
appear here. In particular, nothing prevents the optimiser from choosing a profile
that would exceed a bending moment limit during the pitch kick, because no bending
moment is computed. Removing this limitation means adding a load indicator to the
trace for each limit and a corresponding inequality constraint, which is
straightforward, plus the vehicle data to set the limits, which is not public for
the reference vehicle.

### No throttling

Both stages burn at constant mass flow to propellant depletion. The real vehicle
throttles down through maximum dynamic pressure and again before cut-off to
respect load limits, which costs performance the model does not pay. This is one
of the reasons the modelled payload exceeds the published capability by 12.8
percent. Removing it means adding a throttle profile to the decision vector, which
in turn makes the axial load factor constraint an active shaping constraint rather
than the slack one it is here.

### No propellant reserves or residuals

Every kilogramme of propellant loaded is burned. A real vehicle holds back a
flight performance reserve against dispersions, cannot use the last of its
propellant, and spends some on pressurisation and attitude control. Together these
account for most of the remaining gap against the published capability. They are
omitted rather than guessed, because guessing them would tune the model to match a
number it should be predicting.

### The guidance is a two-parameter family, not an optimal control

The second stage flies a linear tangent law with two free coefficients. That is
the exact optimal steering for a flat Earth vacuum problem, and a good
approximation for a real upper stage, but it is not the optimal control for the
problem actually being solved, which has a spherical rotating Earth, a varying
gravitational acceleration and a target that is not a plane. The payload reported
here is therefore a lower bound on what an unrestricted control could achieve. The
gap is expected to be small, of the order of tens of kilogrammes, but this
implementation does not measure it.

A production ascent optimisation would not use a parameterised guidance family at
all. It would use one of two approaches, and it is worth naming what each buys.

An **indirect method** applies Pontryagin's maximum principle, introduces costate
variables, and derives the optimal control as an explicit function of the states
and costates. The resulting two-point boundary value problem is solved by
shooting. What this buys is a solution that satisfies the first order necessary
conditions of optimality exactly, and a certificate to that effect in the form of
the costates and the transversality conditions. It also buys very high accuracy in
the control, because the control is not discretised at all. What it costs is
robustness: the costates have no physical meaning, so there is no natural initial
guess, and the shooting problem is notoriously sensitive. Path constraints require
the solution to be split into constrained and unconstrained arcs whose junction
times are additional unknowns.

A **pseudospectral direct method** discretises the states and controls at the
nodes of a Gauss, Radau or Lobatto quadrature rule, approximates the dynamics by
differentiating the interpolating polynomial, and solves the resulting large
sparse nonlinear program. What this buys is spectral convergence, meaning the
error falls faster than any power of the number of nodes for smooth problems, so a
few tens of nodes give accuracy that a fixed step shooting method would need
thousands of steps for. It buys a control that is free to be whatever the problem
wants rather than a member of an assumed family. It buys straightforward handling
of path constraints, which become node-wise inequalities. And through the covector
mapping theorem it recovers estimates of the costates, so it delivers much of the
verification an indirect method offers without needing the costate guess. What it
costs is a nonlinear program with hundreds to thousands of variables, which needs a
sparse interior point or SQP solver such as IPOPT or SNOPT and careful scaling,
neither of which is available from the fixed dependency set here.

References: Betts, J. T., "Survey of Numerical Methods for Trajectory
Optimization", Journal of Guidance, Control, and Dynamics, volume 21, number 2,
1998, pages 193 to 207, DOI 10.2514/2.4231. Rao, A. V., "A Survey of Numerical
Methods for Optimal Control", Advances in the Astronautical Sciences, volume 135,
2009, pages 497 to 528. Ross, I. M. and Karpenko, M., "A review of pseudospectral
optimal control: from theory to flight", Annual Reviews in Control, volume 36,
number 2, 2012, pages 182 to 197, DOI 10.1016/j.arcontrol.2012.09.002.

### Gravity is a point mass

The oblateness term J2 is not modelled. It changes the surface acceleration by
about 0.05 percent and the ascent gravity loss by less than 1 m/s, which is below
the resolution of the mass and drag data the model is built from. It is recorded
here because it is an omission, not because it matters at this level of fidelity.

### The vehicle data are partly third-party estimates

SpaceX does not publish a stage mass breakdown for the Falcon 9. The stage gross
and empty masses used here come from a third-party data sheet. The sum of those
estimates plus the modelled payload gives a liftoff mass 4.2 percent above the
figure SpaceX publishes. Since the payload elasticity to second stage dry mass is
-0.155, an estimate wrong by a few percent moves the answer by a few hundred
kilogrammes on its own. Any conclusion drawn from the absolute payload number
should be read with that in mind; the elasticities and the shape of the delta-v
budget are much less exposed to it.
