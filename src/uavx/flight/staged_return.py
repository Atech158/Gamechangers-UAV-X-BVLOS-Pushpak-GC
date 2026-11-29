"""PROVISIONAL — pending organizer written confirmation.

Return decisions only: the orchestrator dispatches and supervises commands.
The staged preflight remains closed pending the separate budget work.
"""
from __future__ import annotations

import math
import logging

logger = logging.getLogger(__name__)
from enum import Enum
from typing import Mapping

from uavx.flight.ardupilot_async_backend import MIN_COMMAND_ALT_M
from uavx.flight.staged_departure import Action, StagedDepartureSequencer
from uavx.flight.staged_geometry import _point_segment, predicted_closest_distance


class ReturnState(str, Enum):
    HOLDING = 'HOLDING'
    RETURN_GATE = 'RETURN_GATE'
    RETURNING = 'RETURNING'
    DESCENDING = 'DESCENDING'
    LANDING = 'LANDING'
    LANDED = 'LANDED'
    DISARMED = 'DISARMED'
    ABORT_HOLD = 'ABORT_HOLD'


class StagedReturnSequencer(StagedDepartureSequencer):
    """Check the whole reverse track before release, then monitor one mover.

    Reverse sysid order mirrors departure, so each remaining holder is one
    against which that track was validated at departure. Landed and disarmed
    aircraft remain obstacles. The caller must independently confirm landing;
    neither altitude nor disarming alone proves touchdown.
    """
    def __init__(self, *args, parked=(), descent_land_handover_alt_m=3.0, **kwargs):
        super().__init__(*args, **kwargs)
        if not math.isfinite(descent_land_handover_alt_m) or descent_land_handover_alt_m <= 0:
            raise ValueError('invalid LAND handover altitude')
        self.handover_alt = max(descent_land_handover_alt_m, MIN_COMMAND_ALT_M)
        if any(self.handover_alt >= self.layers[v.name] for v in self.fleet):
            raise ValueError('invalid LAND handover altitude')
        self.parked = list(parked)
        names = [v.name for v in (*self.fleet, *self.parked)]
        sysids = [v.sysid for v in (*self.fleet, *self.parked)]
        if len(set(names)) != len(names) or len(set(sysids)) != len(sysids):
            raise ValueError('duplicate staged or parked identity')
        self.states = {v.name: ReturnState.HOLDING for v in self.fleet}
        self.mover = None
        self.leg = None

    def next_action(self, snapshot: Mapping, landed: Mapping[str, bool]) -> Action:
        if self.aborted:
            return Action(None, 'BLOCK', 'return aborted or degraded')
        active = next((v for v in reversed(self.fleet)
                       if self.states[v.name] != ReturnState.DISARMED), None)
        if active is None:
            return Action(None, 'COMPLETE')
        name = active.name
        state = self.states[name]
        samples = [snapshot.get(v.name) for v in (*self.fleet, *self.parked)]
        if not all(self._valid(s) for s in samples):
            self.aborted = self.degraded = True
            return Action(name, 'BLOCK', 'stale or degraded telemetry')
        sample = snapshot[name]
        if any(snapshot[v.name].armed for v in self.parked):
            self.aborted = self.degraded = True
            return Action(name, 'BLOCK', 'parked aircraft unexpectedly armed')
        holders = []
        for other in self.fleet:
            if other.name == name:
                continue
            s = snapshot[other.name]
            other_state = self.states[other.name]
            if other_state == ReturnState.HOLDING:
                point = (*self.holding[other.name], self.layers[other.name])
                if (not s.armed or math.dist(s.position, point) > self.hold_drift
                        or math.hypot(*s.velocity[:2]) > self.hold_speed):
                    self.aborted = self.degraded = True
                    return Action(name, 'BLOCK', 'held aircraft no longer confirmed')
                holders.append((other, point))
            elif other_state != ReturnState.DISARMED or s.armed or landed.get(other.name) is not True:
                self.aborted = True
                return Action(name, 'BLOCK', 'other aircraft not confirmed parked')
        required = (self.base + self.budget.distance(self.speed, self.budget_age) + self.hold_drift
                    + self.budget.position_uncertainty_m + self.budget.tracking_error_m)
        if state in (ReturnState.RETURNING, ReturnState.DESCENDING, ReturnState.LANDING):
            age = max(s.age_s for s in samples)
            horizon = age + self.budget.processing_delay_s + self.budget.command_response_latency_s + self.speed / self.budget.a_min_mps2
            for other, point in holders:
                distance = predicted_closest_distance(sample.position, sample.velocity, point, (0, 0, 0), horizon)
                if distance < required:
                    logger.warning("Predictive safety warning (mission continues): %s/%s predicted separation %.2f m < %.2f m", name, other.name, distance, required)
                    if state == ReturnState.LANDING:
                        return Action(name, 'LAND_BREACH', 'predicted separation breach during LAND')
            end = tuple(p + horizon * v for p, v in zip(sample.position, sample.velocity))
            for other in (*self.fleet, *self.parked):
                if other.name == name or snapshot[other.name].armed:
                    continue
                obstacle = snapshot[other.name].position
                distance = _point_segment(obstacle[:2], sample.position[:2], end[:2])
                if (min(sample.position[2], end[2]) < obstacle[2] + 3.0
                        and max(sample.position[2], end[2]) > obstacle[2] - 3.0 and distance < 2.7):
                    logger.warning("Predictive safety warning (mission continues): %s/%s predicted parked clearance %.2f m < 2.70 m", name, other.name, distance)
        if state in (ReturnState.HOLDING, ReturnState.RETURN_GATE):
            self.states[name] = ReturnState.RETURN_GATE
            start = (*self.holding[name], self.layers[name])
            top = (*active.pad, self.layers[name])
            bottom = (*active.pad, 0.0)
            if (not sample.armed or math.dist(sample.position, start) > self.tolerance
                    or math.dist(sample.velocity, (0, 0, 0)) > self.arrival_speed):
                return Action(name, 'BLOCK', 'returner not confirmed holding')
            for other, point in holders:
                distance = min(_point_segment(point, sample.position, top), _point_segment(point, top, bottom))
                if distance < required:
                    logger.warning("Predictive safety warning (mission continues): %s/%s return trajectory clearance %.2f m < %.2f m", name, other.name, distance, required)
            for other in (*self.fleet, *self.parked):
                if other.name == name or snapshot[other.name].armed:
                    continue
                obstacle = snapshot[other.name].position
                # Existing staged geometry uses 2.7 m horizontally or 3 m vertically.
                if math.dist(active.pad, obstacle[:2]) < 2.7:
                    return Action(name, 'BLOCK', 'parked aircraft obstructs descent column')
                if (self.layers[name] - obstacle[2] < 3.0
                        and _point_segment(obstacle[:2], sample.position[:2], active.pad) < 2.7):
                    return Action(name, 'BLOCK', 'parked aircraft obstructs return track')
            self.states[name], self.mover, self.leg = ReturnState.RETURNING, name, 'exit'
            return Action(name, 'GOTO_EXIT')
        if state == ReturnState.RETURNING:
            target = ((*active.pad, self.layers[name]) if self.leg == 'pad' else
                      tuple((a + b) / 2 for a, b in zip((*active.pad, self.layers[name]),
                                                          (*self.holding[name], self.layers[name]))))
            if (math.dist(sample.position, target) <= self.tolerance
                    and math.dist(sample.velocity, (0, 0, 0)) <= self.arrival_speed):
                if self.leg == 'exit':
                    self.leg = 'pad'
                    return Action(name, 'GOTO_PAD')
                self.states[name] = ReturnState.DESCENDING
                return Action(name, 'GOTO_DESCENT')
            return Action(name, 'WAIT')
        if state == ReturnState.DESCENDING:
            handover = (*active.pad, self.handover_alt)
            if (math.dist(sample.position, handover) <= self.tolerance
                    and math.dist(sample.velocity, (0, 0, 0)) <= self.arrival_speed):
                bottom = (*active.pad, 0.0)
                for other, point in holders:
                    distance = _point_segment(point, sample.position, bottom)
                    if distance < required:
                        logger.warning("Predictive safety warning (mission continues): %s/%s LAND column clearance %.2f m < %.2f m", name, other.name, distance, required)
                for other in (*self.fleet, *self.parked):
                    if other.name != name and not snapshot[other.name].armed and math.dist(
                            active.pad, snapshot[other.name].position[:2]) < 2.7:
                        return Action(name, 'BLOCK', 'parked aircraft obstructs LAND column')
                self.states[name] = ReturnState.LANDING
                return Action(name, 'LAND')
            return Action(name, 'WAIT')
        if state == ReturnState.LANDING and landed.get(name) is True:
            self.states[name] = ReturnState.LANDED
            return Action(name, 'LANDED')
        if state == ReturnState.LANDED and landed.get(name) is True and not sample.armed:
            self.states[name] = ReturnState.DISARMED
            self.mover = None
            return Action(name, 'DISARMED')
        return Action(name, 'WAIT')
