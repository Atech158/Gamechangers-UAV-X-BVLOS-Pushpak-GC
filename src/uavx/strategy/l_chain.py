"""Pure geometry and endurance primitives for a future L-chain executor.

Coordinates are runtime local metres; no aircraft commands or scenario data are used.
Every proposed pose must be checked before it is admitted for execution.
"""
from dataclasses import dataclass
from math import dist, isfinite, sqrt
from typing import Callable, Optional, Sequence

from .base import StrategyPlugin


@dataclass(frozen=True)
class ChainGeometry:
    root: tuple[float, float, float]
    bounds: tuple[float, float, float, float]
    altitude: float
    link_budget: float
    root_range: float
    separation: float = 20.0
    pose_allowed: Optional[Callable[[tuple[float, float, float]], bool]] = None

    def slots(self, count: int, sweep_y: float) -> tuple[tuple[float, float, float], ...]:
        """Sample equal arc-length positions on the west-to-east opening polyline."""
        if not 1 <= count <= 14:
            raise ValueError("chain fleet must contain 1 to 14 aircraft")
        xmin, xmax, ymin, ymax = self.bounds
        values = (*self.root, *self.bounds, self.altitude, self.link_budget,
                  self.root_range, self.separation, sweep_y)
        if not all(isfinite(v) for v in values) or not (xmin < xmax and ymin < ymax and ymin <= sweep_y <= ymax):
            raise ValueError("invalid chain geometry")
        if self.separation < 20 or self.link_budget <= 0 or self.root_range <= 0:
            raise ValueError("invalid separation or communications range")
        dz = self.altitude - self.root[2]
        root_link = min(self.root_range, self.link_budget)
        if abs(dz) >= root_link:
            raise ValueError("root radio range cannot reach chain altitude")
        west = min(xmin + 30.0, xmax)
        vertices = ((self.root[0], self.root[1]), (west, self.root[1]),
                    (west, sweep_y), (xmax, sweep_y), (xmax, ymax))
        if not ymin <= self.root[1] <= ymax:
            raise ValueError("root is outside the chain corridor")
        lengths = [dist(a, b) for a, b in zip(vertices, vertices[1:])]
        first = sqrt(root_link ** 2 - dz ** 2)
        points = []
        for i in range(count):
            remaining = first + i * self.link_budget
            for a, b, length in zip(vertices, vertices[1:], lengths):
                if length and remaining <= length:
                    t = remaining / length
                    points.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), self.altitude))
                    break
                remaining -= length
            else:
                raise ValueError("chain polyline is too short")
        self.validate(points)
        return tuple(points)

    def validate(self, points: Sequence[tuple[float, float, float]]) -> None:
        xmin, xmax, ymin, ymax = self.bounds
        if any(not (all(isfinite(v) for v in (x, y, z)) and z == self.altitude
                    and (self.pose_allowed((x, y, z)) if self.pose_allowed is not None
                         else xmin <= x <= xmax and ymin <= y <= ymax))
               for x, y, z in points):
            raise ValueError("chain target outside bounds")
        if points and dist(self.root, points[0]) > min(self.root_range, self.link_budget) + 1e-8:
            raise ValueError("root disconnected")
        if any(dist(a, b) > self.link_budget + 1e-8 for a, b in zip(points, points[1:])):
            raise ValueError("chain disconnected")
        if any(dist(a, b) < self.separation - 1e-8 for i, a in enumerate(points) for b in points[i + 1:]):
            raise ValueError("chain separation violation")


def recovery_deadline(endurance_s: float, recovery_s: float, reserve_fraction: float,
                      critical_fraction: float, inflation: float = 1.35) -> float:
    """Latest airborne elapsed time to begin recovery, including existing reserves."""
    values = (endurance_s, recovery_s, reserve_fraction, critical_fraction, inflation)
    if (not all(isfinite(v) for v in values) or endurance_s <= 0 or recovery_s < 0
            or not 0.25 <= reserve_fraction < 1 or not 0.20 <= critical_fraction < 1
            or inflation < 1.35):
        raise ValueError("invalid or insufficient recovery reserves")
    return endurance_s * (1 - max(reserve_fraction, critical_fraction)) - 60 - inflation * recovery_s


class LChainStrategy(StrategyPlugin):
    """Planner primitives only; no executable handover contract exists yet."""


@dataclass(frozen=True)
class RotationDecision:
    action: str
    index: int | None
    remaining_s: float


def ordered_rotation_decision(airtimes_s: Sequence[float], recovery_estimates_s: Sequence[float],
                              cycle_s: float, endurance_s: float, reserve_fraction: float,
                              critical_fraction: float, *, inflation: float = 1.35,
                              next_index: int = 0, in_transit: bool = False) -> RotationDecision:
    """Return the next ordered handover action using live airborne ages.

    An in-progress handover is never followed by another release. A negative
    remaining margin signals that the fleet must recover rather than launch a
    rotation that cannot satisfy the supplied conservative queue estimate.
    """
    n = len(airtimes_s)
    if not n or len(recovery_estimates_s) != n or not 0 <= next_index <= n:
        raise ValueError("invalid rotation fleet or index")
    if not isfinite(cycle_s) or cycle_s < 0 or any(not isfinite(t) or t < 0 for t in airtimes_s):
        raise ValueError("invalid live airtime or cycle")
    if next_index == n:
        return RotationDecision("complete", None, 0.0)
    margins = [recovery_deadline(endurance_s, recovery_estimates_s[i] + (i - next_index) * cycle_s,
                                 reserve_fraction, critical_fraction, inflation) - airtimes_s[i]
               for i in range(next_index, n)]
    remaining = min(margins)
    if in_transit:
        return RotationDecision("wait", next_index, remaining)
    if remaining < 0:
        return RotationDecision("recover", None, remaining)
    # Start at least one tick before the deadline; waiting for exact equality
    # would miss it under a discrete 1 Hz mission clock.
    if remaining <= 1.0:
        return RotationDecision("rotate", next_index, remaining)
    return RotationDecision("sweep", None, remaining)
