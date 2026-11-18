"""
Flight-envelope speed evidence (Phase 2D).

The adapter feeds EVERY autopilot velocity message here (takeoff, mission and return-to-spawn alike),
so the result does not depend on the orchestrator's 10 Hz loop, which repeats stale values and does
not run during takeoff or the return leg.

Terms kept separate:
  limit        the rule (horizontal ground speed, m/s)
  commanded    what the autopilot was asked to fly (limit - margin)
  tolerance    telemetry noise allowance above the limit, before a sample counts as a violation.
               Derived from Phase 2C telemetry (hover noise sd 0.05 m/s, peak 0.004 m/s above the
               10 m/s setpoint), so 0.10 m/s = 2 sigma. Samples above the limit but inside the
               tolerance are still counted and reported (`over_limit_samples`).
  vertical     tracked separately: the configured limit is a horizontal rule.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Optional


@dataclass
class SpeedReport:
    limit_mps: float
    tolerance_mps: float
    commanded_mps: Optional[float]
    samples: int
    max_horizontal_mps: float
    max_climb_mps: float
    max_descent_mps: float
    max_3d_mps: float
    over_limit_samples: int      # > limit
    violation_samples: int       # > limit + tolerance
    violation_episodes: int
    violation_sim_s: float
    max_sample_gap_sim_s: float

    def as_dict(self) -> dict:
        return {k: (round(v, 4) if isinstance(v, float) else v) for k, v in asdict(self).items()}


class SpeedComplianceTracker:
    def __init__(self, limit_mps: float, tolerance_mps: float = 0.0, commanded_mps: Optional[float] = None):
        self.limit = float(limit_mps)
        self.tolerance = float(tolerance_mps)
        self.commanded = commanded_mps
        self.samples = 0
        self.max_h = self.max_up = self.max_down = self.max_3d = 0.0
        self.over_limit = self.violations = self.episodes = 0
        self.violation_sim_s = 0.0
        self.max_gap = 0.0
        self._last_t: Optional[float] = None
        self._in_episode = False

    def add(self, sim_t: Optional[float], vn: float, ve: float, vd: float) -> None:
        """One airborne velocity sample (NED, m/s) stamped with autopilot time."""
        horiz = math.hypot(vn, ve)
        self.samples += 1
        self.max_h = max(self.max_h, horiz)
        self.max_up = max(self.max_up, -vd)
        self.max_down = max(self.max_down, vd)
        self.max_3d = max(self.max_3d, math.sqrt(horiz * horiz + vd * vd))
        dt = 0.0
        if sim_t is not None:
            if self._last_t is not None and sim_t > self._last_t:
                dt = sim_t - self._last_t
                self.max_gap = max(self.max_gap, dt)
            self._last_t = sim_t
        if horiz > self.limit:
            self.over_limit += 1
        if horiz > self.limit + self.tolerance:
            self.violations += 1
            self.violation_sim_s += dt
            if not self._in_episode:
                self.episodes += 1
                self._in_episode = True
        else:
            self._in_episode = False

    def report(self) -> SpeedReport:
        return SpeedReport(self.limit, self.tolerance, self.commanded, self.samples, self.max_h, self.max_up,
                           self.max_down, self.max_3d, self.over_limit, self.violations, self.episodes,
                           self.violation_sim_s, self.max_gap)
