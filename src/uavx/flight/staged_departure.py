"""PROVISIONAL — pending organizer written confirmation.

Pure serial-departure decisions. This module does not dispatch commands and is
not yet an authorization to fly; the orchestrator's staged preflight remains closed.
"""
from __future__ import annotations

import math
import logging

logger = logging.getLogger(__name__)
from dataclasses import dataclass
from enum import Enum
from typing import Mapping, Sequence

from uavx.flight.fleet_safety import VehicleIdentity
from uavx.flight.staged_geometry import _point_segment, predicted_closest_distance


class State(str, Enum):
    PARKED = "PARKED"
    ARM_GATE = "ARM_GATE"
    ARMED_ON_PAD = "ARMED_ON_PAD"
    CLIMBING = "CLIMBING"
    EXITING = "EXITING"
    TO_HOLD = "TO_HOLD"
    HOLDING = "HOLDING"
    ABORT_HOLD = "ABORT_HOLD"
    ABORTED = "ABORTED"


@dataclass(frozen=True)
class Sample:
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]
    age_s: float
    armed: bool
    gps_healthy: bool
    ekf_healthy: bool


@dataclass(frozen=True)
class Action:
    vehicle: str | None
    command: str
    reason: str = ""


@dataclass(frozen=True)
class StoppingBudget:
    a_min_mps2: float
    processing_delay_s: float
    command_response_latency_s: float
    position_uncertainty_m: float
    tracking_error_m: float

    def __post_init__(self):
        values = (self.a_min_mps2, self.processing_delay_s, self.command_response_latency_s,
                  self.position_uncertainty_m, self.tracking_error_m)
        if not all(math.isfinite(v) and v >= 0 for v in values) or self.a_min_mps2 <= 0:
            raise ValueError("invalid measured stopping budget")

    def distance(self, speed: float, age: float) -> float:
        if not all(math.isfinite(v) and v >= 0 for v in (speed, age)):
            raise ValueError("invalid speed or telemetry age")
        delay = age + self.processing_delay_s + self.command_response_latency_s
        return speed * delay + speed * speed / (2 * self.a_min_mps2) + self.position_uncertainty_m + self.tracking_error_m


class StagedDepartureSequencer:
    """Compute one action per call; transitions require observed telemetry.

    Caller supplies fresh, explicitly healthy EKF/GPS observations and calls
    this continuously while moving. The executor must enforce the serial-motion
    and holder-drift assumptions before using these decisions for flight.
    """
    def __init__(self, fleet: Sequence[VehicleIdentity], layers: Mapping[str, float],
                 holding: Mapping[str, tuple[float, float]], r_safe: float, position_error_m: float,
                 budget: StoppingBudget, commanded_speed_mps: float, *, max_age_s: float = 1.0,
                 budget_age_s: float | None = None,
                 arrival_tolerance_m: float = 1.5, arrival_speed_mps: float = 0.3,
                 hold_drift_m: float = 1.5, hold_speed_max_mps: float = 0.5):
        budget_age_s = max_age_s if budget_age_s is None else budget_age_s
        if not math.isfinite(budget_age_s) or budget_age_s < 0:
            raise ValueError("invalid stopping-budget telemetry age")
        self.budget_age = budget_age_s
        self.fleet = sorted(fleet, key=lambda v: v.sysid)
        if not self.fleet or len({v.name for v in fleet}) != len(fleet) or len({v.sysid for v in fleet}) != len(fleet):
            raise ValueError("invalid vehicle identities")
        vals = (r_safe, position_error_m, commanded_speed_mps, max_age_s, arrival_tolerance_m, arrival_speed_mps,
                hold_drift_m, hold_speed_max_mps)
        if not all(math.isfinite(v) and v >= 0 for v in vals) or r_safe <= 0 or commanded_speed_mps <= 0 or max_age_s <= 0:
            raise ValueError("invalid sequencer limits")
        self.layers, self.holding = dict(layers), dict(holding)
        for v in self.fleet:
            if len(self.holding[v.name]) != 2 or not all(math.isfinite(x) for x in (*v.pad, self.layers[v.name], *self.holding[v.name])) or self.layers[v.name] <= 0:
                raise ValueError("invalid trajectory")
        self.base = r_safe + 2 * max(position_error_m, 1.0)
        self.pad_tolerance = position_error_m
        self.budget, self.speed, self.max_age = budget, commanded_speed_mps, max_age_s
        self.tolerance, self.arrival_speed = arrival_tolerance_m, arrival_speed_mps
        self.hold_drift, self.hold_speed = hold_drift_m, hold_speed_max_mps
        self.states = {v.name: State.PARKED for v in self.fleet}
        self.aborted = False
        self.degraded = False

    def _valid(self, s):
        return (isinstance(s, Sample) and len(s.position) == len(s.velocity) == 3 and
                all(math.isfinite(x) for x in (*s.position, *s.velocity, s.age_s)) and
                0 <= s.age_s <= self.max_age and s.gps_healthy is True and s.ekf_healthy is True)

    def next_action(self, snapshot: Mapping[str, Sample]) -> Action:
        if self.aborted:
            return Action(None, "BLOCK", "departure aborted")
        active = next((v for v in self.fleet if self.states[v.name] != State.HOLDING), None)
        if active is None:
            return Action(None, "COMPLETE")
        name, state = active.name, self.states[active.name]
        samples = [snapshot.get(v.name) for v in self.fleet]
        if not all(self._valid(s) for s in samples):
            self.aborted = self.degraded = True
            return Action(name, "BLOCK", "stale or degraded telemetry")
        s = snapshot[name]
        armed = [(v, snapshot[v.name]) for v in self.fleet if v.name != name and snapshot[v.name].armed]
        if any(self.states[v.name] != State.HOLDING for v, _ in armed):
            self.aborted = True
            return Action(name, 'BLOCK', 'unexpected armed aircraft')
        for v in self.fleet:
            if self.states[v.name] == State.HOLDING:
                held = snapshot[v.name]
                target = (*self.holding[v.name], self.layers[v.name])
                if (not held.armed or math.dist(held.position, target) > self.hold_drift or
                        math.hypot(*held.velocity[:2]) > self.hold_speed):
                    self.aborted = self.degraded = True
                    return Action(name, "BLOCK", "held aircraft no longer confirmed")
        age = max(x.age_s for x in samples)
        stop = self.budget.distance(self.speed, self.budget_age)
        required = (self.base + stop + self.hold_drift + self.budget.position_uncertainty_m
                    + self.budget.tracking_error_m)
        if state in (State.CLIMBING, State.EXITING, State.TO_HOLD):
            horizon = age + self.budget.processing_delay_s + self.budget.command_response_latency_s + self.speed / self.budget.a_min_mps2
            for v, _ in armed:
                distance = predicted_closest_distance(s.position, s.velocity,
                    (*self.holding[v.name], self.layers[v.name]), (0, 0, 0), horizon)
                if distance < required:
                    logger.warning("Predictive safety warning (mission continues): %s/%s predicted separation %.2f m < %.2f m", name, v.name, distance, required)
        if state in (State.PARKED, State.ARM_GATE):
            self.states[name] = State.ARM_GATE
            if s.armed:
                return Action(name, "BLOCK", "unexpected armed vehicle")
            if math.dist(s.position[:2], active.pad) > self.pad_tolerance:
                return Action(name, 'BLOCK', 'vehicle moved away from its verified pad')
            pad = s.position
            top = (*s.position[:2], self.layers[name])
            target = (*self.holding[name], self.layers[name])
            if any(not snapshot[v.name].armed and v.name != name and
                   math.dist(s.position[:2], snapshot[v.name].position[:2]) < 2.7 for v in self.fleet):
                return Action(name, 'BLOCK', 'parked aircraft obstructs climb column')
            # Treat any observed motion of an already armed vehicle as unbounded
            # for the full trajectory: do not authorize departure until settled.
            for v, _ in armed:
                distance = min(_point_segment((*self.holding[v.name], self.layers[v.name]), pad, top),
                               _point_segment((*self.holding[v.name], self.layers[v.name]), top, target))
                if distance < required:
                    logger.warning("Predictive safety warning (mission continues): %s/%s trajectory clearance %.2f m < %.2f m", name, v.name, distance, required)
            self.states[name] = State.CLIMBING
            return Action(name, "TAKEOFF")
        if not s.armed:
            return Action(name, "WAIT")
        if state == State.CLIMBING:
            top = (*active.pad, self.layers[name])
            if math.dist(s.position, top) <= self.tolerance and math.dist(s.velocity, (0, 0, 0)) <= self.arrival_speed:
                self.states[name] = State.EXITING
                return Action(name, "GOTO_EXIT")
            return Action(name, "WAIT")
        target = (*self.holding[name], self.layers[name])
        if state == State.EXITING:
            midpoint = tuple((x + y) / 2 for x, y in zip((*active.pad, self.layers[name]), target))
            if math.dist(s.position, midpoint) <= self.tolerance and math.dist(s.velocity, (0, 0, 0)) <= self.arrival_speed:
                self.states[name] = State.TO_HOLD
                return Action(name, 'GOTO_HOLD')
            return Action(name, 'WAIT')
        if math.dist(s.position, target) <= self.tolerance and math.dist(s.velocity, (0, 0, 0)) <= self.arrival_speed:
            self.states[name] = State.HOLDING
            return Action(name, "ARRIVED")
        return Action(name, "WAIT")
