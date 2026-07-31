"""The delta-v budget: where the delta-v goes.

The budget is the headline result of the project. It is read straight off the
accumulators that the integrator carries alongside the state, so it is
consistent with the trajectory by construction rather than reconstructed from it
afterwards.

The identity the terms satisfy is

    ideal = delivered + gravity loss + drag loss + steering loss - rotation credit

Each term is a line integral along the trajectory:

    ideal            integral of thrust over mass, the delta-v the propulsion
                     system produced, equal to the rocket equation value when
                     specific impulse is constant
    delivered        the gain in Earth-relative speed from release to insertion
    gravity loss     integral of g sin(gamma), the component of gravity opposing
                     the relative velocity
    drag loss        integral of drag over mass, which acts exactly opposite the
                     relative velocity
    steering loss    integral of (F/m)(1 - cos(alpha)), the thrust thrown away by
                     not pointing along the velocity
    rotation credit  integral of omega^2 r sin(gamma), the centrifugal term of the
                     rotating frame. It is small. The much larger benefit of
                     launching from a rotating Earth appears instead in the
                     delivered term, because the relative speed needed at
                     insertion is the inertial circular speed less omega r.

Reference:
    Wiesel, W. E., "Spaceflight Dynamics", 3rd ed., Aphelion Press, 2010,
    chapter 4, for the loss decomposition of a powered ascent.
"""

from __future__ import annotations

from dataclasses import dataclass

from ascent_optimizer.pipeline.trajectory import TrajectoryTrace

__all__ = ["DeltaVBudget", "delta_v_budget"]


@dataclass(frozen=True, slots=True)
class DeltaVBudget:
    """The delta-v accounting for one ascent, in metres per second."""

    ideal_m_s: float
    delivered_m_s: float
    gravity_loss_m_s: float
    drag_loss_m_s: float
    steering_loss_m_s: float
    rotation_credit_m_s: float

    @property
    def total_loss_m_s(self) -> float:
        """Gravity, drag and steering losses less the rotation credit."""
        return (
            self.gravity_loss_m_s
            + self.drag_loss_m_s
            + self.steering_loss_m_s
            - self.rotation_credit_m_s
        )

    @property
    def closure_residual_m_s(self) -> float:
        """How far the terms are from summing to the ideal delta-v.

        A non-zero value is the truncation error of the integration scheme, not a
        modelling choice. ``tests/test_budget.py`` checks that it falls with the
        step size at the order of the scheme.
        """
        return self.ideal_m_s - (self.delivered_m_s + self.total_loss_m_s)

    @property
    def relative_closure_residual(self) -> float:
        """The closure residual as a fraction of the ideal delta-v."""
        return abs(self.closure_residual_m_s) / self.ideal_m_s if self.ideal_m_s else 0.0


def delta_v_budget(trace: TrajectoryTrace) -> DeltaVBudget:
    """Read the delta-v budget off a trajectory trace.

    Args:
        trace: A recorded ascent.

    Returns:
        The :class:`DeltaVBudget` for the whole flight.
    """
    return DeltaVBudget(
        ideal_m_s=float(trace.ideal_delta_v_m_s[-1]),
        delivered_m_s=trace.delivered_delta_v_m_s,
        gravity_loss_m_s=float(trace.gravity_loss_m_s[-1]),
        drag_loss_m_s=float(trace.drag_loss_m_s[-1]),
        steering_loss_m_s=float(trace.steering_loss_m_s[-1]),
        rotation_credit_m_s=float(trace.rotation_credit_m_s[-1]),
    )
