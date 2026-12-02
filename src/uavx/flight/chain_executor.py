"""L-chain flight execution and offline safety decisions."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from uavx.strategy.l_chain import ordered_rotation_decision, recovery_deadline


@dataclass(frozen=True)
class RotationChoice:
    index: int | None
    reason: str
    worst_margin_s: float
    individual_margins_s: tuple[float, ...]


def select_rotation(airtimes_s: Sequence[float], recovery_s: Sequence[float], *,
                    cycle_s: float, endurance_s: float, reserve_fraction: float,
                    critical_fraction: float, inflation: float = 1.35,
                    next_index: int = 0, in_transit: bool = False) -> RotationChoice:
    """Apply individual deadline overrides before the preferred ordered queue.

    During a handover a second release is not authorized by this decision; a
    non-positive individual margin is surfaced for the safety supervisor.
    """
    decision = ordered_rotation_decision(airtimes_s, recovery_s, cycle_s, endurance_s,
                                         reserve_fraction, critical_fraction,
                                         inflation=inflation, next_index=next_index,
                                         in_transit=in_transit)
    margins = tuple(recovery_deadline(endurance_s, estimate, reserve_fraction,
                                      critical_fraction, inflation) - age
                    for age, estimate in zip(airtimes_s, recovery_s))
    due = [(margin, i) for i, margin in enumerate(margins) if margin <= 0]
    if due:
        _, index = min(due)
        return RotationChoice(index, 'individual_deadline', decision.remaining_s, margins)
    if in_transit:
        return RotationChoice(None, 'handover_in_progress', decision.remaining_s, margins)
    if decision.action in ('rotate', 'recover'):
        return RotationChoice(next_index, 'ordered', decision.remaining_s, margins)
    return RotationChoice(None, decision.action, decision.remaining_s, margins)


def measured_separation_holds(positions: Sequence[tuple[float, float, float]],
                              minimum_m: float) -> tuple[set[int], float]:
    """Identify every aircraft in a measured 3-D separation violation."""
    if not math.isfinite(minimum_m) or minimum_m < 20:
        raise ValueError('invalid minimum separation')
    if any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in positions):
        raise ValueError('invalid measured position')
    hold: set[int] = set()
    closest = math.inf
    for i, a in enumerate(positions):
        for j in range(i + 1, len(positions)):
            distance = math.dist(a, positions[j])
            closest = min(closest, distance)
            if distance < minimum_m:
                hold.update((i, j))
    return hold, closest


def root_can_reach_extent(root: tuple[float, float, float],
                          extent: tuple[float, float, float, float],
                          altitude_m: float, range_m: float) -> bool:
    """Whether any point at altitude in a rectangular extent is in root range."""
    xmin, xmax, ymin, ymax = extent
    if (not all(math.isfinite(x) for x in (*root, *extent, altitude_m, range_m))
            or xmin > xmax or ymin > ymax or range_m <= 0):
        raise ValueError('invalid root, extent, altitude or range')
    x = min(max(root[0], xmin), xmax)
    y = min(max(root[1], ymin), ymax)
    return math.dist(root, (x, y, altitude_m)) <= range_m


def return_queue_slack(margins: Sequence[float], returns: Sequence[float]) -> float:
    """Minimum remaining deadline margin after serial earliest-deadline returns."""
    if len(margins) != len(returns):
        raise ValueError('margins and returns must have equal length')
    elapsed = 0.0
    slack = math.inf
    for margin, duration in sorted(zip(margins, returns), key=lambda item: item[0]):
        elapsed += duration
        slack = min(slack, margin - elapsed)
    return slack


TICK_BUDGET_S = 0.05  # Wall-time budget at cooperative boundaries; safety checks always run.


class ChainExecutor:
    """Execute an L-chain using the orchestrator's flight gates. UNVALIDATED IN SITL."""

    def __init__(self, orch, geometry, cfg):
        import pathlib
        from uavx.mission_campaign import CampaignConfig, CampaignVehicle

        self.orch, self.geometry, self.cfg = orch, geometry, cfg
        identities = sorted((v for v in orch.fleet_identities if v.name in orch._active_vehicle_ids()),
                            key=lambda v: (v.sysid, v.name))
        self.identities = {v.name: v for v in identities}
        self.order = list(self.identities)
        self.active = []
        self.launched = set()
        self._leg_reservations = {}
        self._climb_releases = {}
        self.launching = set()
        self._launch_worker = None
        self._launch_tasks = set()
        self._last_launch_capped = {}
        self._launch_targets = {}
        self._formation_complete = False
        self.starts = {}
        self.next_index = 0
        self.sweep_y = geometry.bounds[2]
        self.direction = 1
        self.opening_sweep_done = False
        self._opening_sweep_deferred = False
        self.in_transit = None
        self.rotation_task = None
        self.verification_task = None
        self.failure = None
        self.finishing = False
        self.cycle_s = cfg.rotation_cycle_estimate_s
        self.campaign_cfg = CampaignConfig()
        self.campaign = {v.name: CampaignVehicle(v.name, v.sysid) for v in identities}
        self._last_tick = None
        self._rejoin_slots = None
        self._contraction_blocked = False
        self._lane_target = None
        self._launch_lane_targets = {}
        self._initial_launch = False
        self._deadline_deferred = set()
        self._deferred_on_pad = set()
        self._events_path = pathlib.Path(orch.config.logging.output_dir) / 'l_chain_events.jsonl'
        self._events_path.parent.mkdir(parents=True, exist_ok=True)

    def _event(self, event, **values):
        import json
        with self._events_path.open('a', encoding='utf-8') as out:
            out.write(json.dumps({'event': event, 'sim_s': self.orch.mission_clock.sim_elapsed_s,
                                  **values}, allow_nan=False) + '\n')

    def _position(self, name):
        state = self.orch.drones[name].state
        return (state.local_x_m, state.local_y_m, state.relative_altitude_m)

    def _report(self, now):
        self.orch._comms_now_s = now
        self.orch.route_dtn_packets_and_process_acks(now)
        if getattr(self.orch, '_reporting_task', None) is None:
            self.orch._reporting_tick()

    def _allowed(self, point):
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.mavsdk_interface import UAVTelemetryState
        from uavx.safety.safety_monitor import SafetyMonitor
        if len(point) != 3 or not all(math.isfinite(v) for v in point) or point[2] >= 40:
            return False
        lat, lon = local_xy_to_gps(*point[:2])
        state = UAVTelemetryState('chain_target', in_air=True, local_x_m=point[0], local_y_m=point[1],
                                  relative_altitude_m=point[2], latitude_deg=lat, longitude_deg=lon)
        return SafetyMonitor(self.orch.config.safety).check_geofence(state) is None

    def _slots(self, count):
        # The geometry's own validation must use the actual flight fence, including the corridor.
        from dataclasses import replace
        return replace(self.geometry, pose_allowed=self._allowed).slots(count, self.sweep_y)

    def _active_slots(self):
        if self._rejoin_slots is not None:
            return tuple(self._rejoin_slots[n] for n in self.active)
        return self._slots(len(self.active))

    def _leg_clear(self, name, start, end):
        """Conservatively check the horizontal leg against peer motion envelopes."""
        from uavx.flight.fleet_safety import _segment_distance
        slots = dict(zip(self.active, self._active_slots())) if self.active else {}
        separation = max(22.0, self.orch.config.safety.min_separation_m)
        for peer, drone in self.orch.drones.items():
            if peer == name:
                continue
            state = drone.state
            reservation = self._leg_reservations.get(peer)
            if reservation is not None:
                position = self._position(peer)
                if (not all(math.isfinite(v) for v in position)
                        or _segment_distance(start[:2], end[:2], position[:2], reservation[1][:2]) < separation):
                    return False, peer
                continue
            if not (getattr(state, 'armed', False) or getattr(state, 'in_air', False)):
                continue
            position = self._position(peer)
            if not all(math.isfinite(v) for v in position):
                return False, peer
            slot = slots.get(peer, position)
            if _segment_distance(start[:2], end[:2], position[:2], slot[:2]) < separation:
                return False, peer
        return True, None

    def _side_lane_clear(self, start, end):
        from uavx.flight.fleet_safety import _segment_distance
        if not self.active:
            return True
        required = self.orch.config.safety.min_separation_m + 5.0
        positions = [self._position(n) for n in self.active]
        slots = list(self._active_slots())
        for points in (positions, slots):
            edges = list(zip(points, points[1:])) or [(points[0], points[0])]
            if any(_segment_distance(start[:2], end[:2], a[:2], b[:2]) < required for a, b in edges):
                return False
        return True

    async def _wait_leg_clear(self, name, target):
        import asyncio
        import time
        deadline = time.monotonic() + self.orch.fleet_safety_cfg.climb_timeout_wall_s
        previous = self._leg_reservations.get(name)
        while not self.orch._progress_stopped() and not self.finishing:
            margins = (dict(zip(self.active, self._rotation_choice(
                self.orch.mission_clock.sim_elapsed_s).individual_margins_s))
                if (self._initial_launch or self.launching) and self.active else {})
            if margins and min(margins.values()) <= 0:
                self._deadline_deferred.add(name)
                self._event('launch_deferred', vehicle=name, reason='individual_deadline',
                            margins_s=margins)
                return False
            if time.monotonic() >= deadline:
                self._event('leg_refused', vehicle=name, reason='clearance timeout', target=target)
                if self._initial_launch or name in self.launching:
                    self._deadline_deferred.add(name)
                return False
            if previous is not None and math.dist(self._position(name), previous[1]) > self.cfg.slot_tolerance_m:
                self._event('leg_wait', vehicle=name, peer='previous arrival', target=target,
                            margins_s=margins)
                await self.orch._hop_safety_tick()
                if self.orch._staged_live_guard():
                    return False
                await self._hold_separation()
                self._report(self.orch.mission_clock.sim_elapsed_s)
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            start = self._position(name)
            if not all(math.isfinite(v) for v in start):
                self._event('leg_refused', vehicle=name, reason='invalid position')
                return False
            clear, peer = self._leg_clear(name, start, target)
            if clear and (self._lane_target == target or target in self._launch_lane_targets.get(name, ())) and not self._side_lane_clear(start, target):
                clear, peer = False, 'chain polyline'
            if clear and self._allowed(target):
                # The proof and reservation are atomic between cooperative yields.
                self._leg_reservations[name] = (start, target)
                return True
            if not self._allowed(target):
                self._event('leg_refused', vehicle=name, target=target)
                return False
            self._event('leg_wait', vehicle=name, peer=peer, target=target, margins_s=margins)
            await self.orch._hop_safety_tick()
            if self.orch._staged_live_guard():
                return False
            await self._hold_separation()
            now = self.orch.mission_clock.sim_elapsed_s
            self._report(now)
            await asyncio.sleep(min(self.orch._tick_s(), .2))
        return False

    async def _hold_separation(self):
        from uavx.flight.command_delivery import Owner
        names = list(self.active)
        if self.in_transit and self.in_transit not in names:
            st = self.orch.drones[self.in_transit].state
            if st.armed or st.in_air:
                names.append(self.in_transit)
        if self._initial_launch or self.launching:
            for name in self.order:
                if name in self.launched and name not in names:
                    st = self.orch.drones[name].state
                    if st.armed or st.in_air:
                        names.append(name)
        if not names:
            return False
        holds, closest = measured_separation_holds([self._position(n) for n in names],
                                                   self.orch.config.safety.min_separation_m)
        if not holds:
            return False
        for index in sorted(holds):
            if self.orch._commandable(names[index])[0]:
                await self.orch._dispatch(names[index], 'hold', Owner.MISSION)
        self._event('separation_hold', vehicles=[names[i] for i in sorted(holds)], distance_m=closest)
        return True

    async def _launch_one(self, name, target):
        import time
        from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
        if not self._allowed(target) or self.orch._progress_stopped():
            return False
        entry = self.orch._wave_fanout_schedule().get(name)
        if entry is None:
            self._event('launch_refused', vehicle=name, reason='missing fanout route')
            return False
        # Fanout point zero identifies the takeoff pad; all later points are
        # commanded after the climb. Build the chain route from that pad rather
        # than retaining fanout vertices that can lead back across other pads.
        points = [entry.trajectory.points[0]]
        destinations = []
        if self.in_transit == name and name not in self.active:
            # The long lane parallels the western chain leg. Its entrance and
            # final connector are separately guarded against all occupied slots.
            fence = self.orch.config.safety.geofence
            west = min(self.geometry.bounds[0] + 30., self.geometry.bounds[1])
            offset = self.orch.config.safety.min_separation_m + 5.
            lane_x = max(fence.min_x_m, min(self.geometry.root[0] + 43., west - offset))
            if west - lane_x < offset:
                self._event('launch_refused', vehicle=name, reason='no side lane')
                return False
            destinations.extend([(lane_x, points[-1].position[1], self.cfg.altitude_m),
                                 (lane_x, target[1], self.cfg.altitude_m)])
            self._lane_target = destinations[-1]
        else:
            west = min(self.geometry.bounds[0] + 30., self.geometry.bounds[1])
            offset = self.orch.config.safety.min_separation_m + 5.
            fence = self.orch.config.safety.geofence
            lane_x = max(fence.min_x_m, min(self.geometry.root[0] + 43., west - offset))
            if west - lane_x < offset:
                self._event('launch_refused', vehicle=name, reason='no side lane')
                return False
            destinations.append((lane_x, points[-1].position[1], self.cfg.altitude_m))
            if abs(target[0] - west) < 1e-6:
                destinations.append((lane_x, target[1], self.cfg.altitude_m))
            elif abs(target[1] - self.sweep_y) < 1e-6:
                direction = -1. if self.sweep_y < self.geometry.root[1] else 1.
                candidates = (self.sweep_y + direction * offset,
                              self.sweep_y - direction * offset)
                lane_y = next((y for y in candidates
                               if fence.min_y_m <= y <= fence.max_y_m
                               and self._allowed((lane_x, y, self.cfg.altitude_m))
                               and self._allowed((target[0], y, self.cfg.altitude_m))), None)
                if lane_y is None:
                    self._event('launch_refused', vehicle=name, reason='no side lane')
                    return False
                destinations.extend([(lane_x, lane_y, self.cfg.altitude_m),
                                     (target[0], lane_y, self.cfg.altitude_m)])
            self._launch_lane_targets[name] = tuple(destinations)
        destinations.append(target)
        for destination in destinations:
            if points[-1].position == destination:
                continue
            if not self._allowed(destination):
                self._event('launch_refused', vehicle=name, reason='route outside fence')
                return False
            end = points[-1]
            points.append(TimedPoint(end.time_s + max(1.0, math.dist(end.position, destination) /
                                                      min(5.0, self.cfg.max_speed_mps)), destination))
        trajectory = Trajectory(name, entry.role, entry.trajectory.kind, tuple(points))
        single = ScheduledLaunch(entry.order, entry.role, trajectory, 0.0)
        # Check the climb column before releasing takeoff; each subsequent leg
        # is checked again immediately before the fanout executor releases it.
        climb = (*points[0].position[:2], self.orch.altitude_plan.altitude(name))
        if not await self._wait_leg_clear(name, climb):
            return False
        self.starts[name] = self.orch.mission_clock.sim_elapsed_s
        self._event('launch_started', vehicle=name)
        self.launched.add(name)  # a failed launch may still be airborne
        self.orch._fanout_launch_started = True
        try:
            def climbed():
                release = self._climb_releases.get(name)
                if release is not None:
                    release.set()

            def clearance_timeout():
                self._deadline_deferred.add(name)
                self._event('launch_deferred', vehicle=name, reason='fanout clearance timeout')

            ok = await self.orch._fly_fanout_vehicle(name, single, time.monotonic(),
                                                    leg_guard=self._wait_leg_clear, climb_complete=climbed,
                                                    clearance_timeout=clearance_timeout)
            if ok:
                ok = await self.orch._fanout_wait_at(name, target, self.orch.fleet_safety_cfg.climb_timeout_wall_s,
                                                     tolerance_m=self.cfg.slot_tolerance_m)
        finally:
            self._leg_reservations.pop(name, None)
            self._launch_lane_targets.pop(name, None)
        if ok:
            if name not in self.active:
                self.active.append(name)
                self.active.sort(key=self.order.index)
        self._event('launch', vehicle=name, success=bool(ok))
        return bool(ok)

    async def _move_chain(self, dt=1.0, advance=True, targets=None, root_first=False, deadline=None):
        import asyncio
        import time
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        names = list(self.active)
        if not names:
            return False
        positions = [self._position(n) for n in names]
        if await self._hold_separation():
            return False
        if self.in_transit in names:
            return False
        slots = targets if targets is not None else self._active_slots()
        settled = all(math.dist(p, t) <= self.cfg.slot_tolerance_m for p, t in zip(positions, slots))
        sweep_settled = all(math.dist(p, t) <= self.cfg.sweep_advance_tolerance_m
                            for p, t in zip(positions, slots))
        if advance and sweep_settled and self.in_transit is None:
            ymin, ymax = self.geometry.bounds[2:]
            proposed = self.sweep_y + self.direction * min(1.0, max(0.0, dt)) * self.cfg.sweep_speed_mps
            if proposed >= ymax:
                proposed, self.direction = ymax, -1
                if not self.opening_sweep_done:
                    self.opening_sweep_done = True
                    self._event('opening_sweep_complete', sweep_y=proposed)
            elif proposed <= ymin:
                proposed, self.direction = ymin, 1
            self.sweep_y = proposed
            slots = self._slots(len(names))
        # Root-first dispatch supports re-spacing after a member leaves.
        moves = list(zip(names, positions, slots))
        # Opening a slot for an earlier rejoin shifts later holders outwards.
        # Move the tail first, so a holder does not fly into its successor.
        if self._rejoin_slots is not None and self.in_transit not in names:
            moves.reverse()
        for name, pos, target in moves:
            # Yield between vehicles. Never issue another movement after the
            # tick budget expires or a concurrent safety task requests stop.
            await asyncio.sleep(0)
            if deadline is not None and time.monotonic() >= deadline:
                self.failure = 'CHAIN_TICK_BUDGET_EXCEEDED'
                return False
            if self.orch._progress_stopped():
                return False
            if await self._hold_separation():
                return False
            positions = [self._position(n) for n in names]
            pos = self._position(name)
            if not self.orch._commandable(name)[0]:
                self.failure = 'CHAIN_VEHICLE_UNCOMMANDABLE'
                return False
            distance = math.dist(pos, target)
            step = min(5.0, self.cfg.max_speed_mps) * min(1.0, max(0.0, dt))
            next_pose = target if distance <= step or distance == 0 else tuple(
                p + (t - p) * step / distance for p, t in zip(pos, target))
            if not self._allowed(target) or not self._allowed(next_pose):
                self.failure = 'CHAIN_TARGET_REFUSED'
                self._event('target_refused', vehicle=name, target=target)
                return False
            if distance > self.cfg.slot_tolerance_m:
                # Check the entire commanded step against measured peer positions.
                # The extra two metres reserve room for tracking error and sampling.
                delta = tuple(b - a for a, b in zip(pos, next_pose))
                length2 = sum(v * v for v in delta)
                clearance = self.orch.config.safety.min_separation_m + 2.0
                blocked = False
                for peer, peer_pos in zip(names, positions):
                    if peer == name:
                        continue
                    fraction = (max(0.0, min(1.0, sum((p - a) * d for p, a, d in
                                zip(peer_pos, pos, delta)) / length2)) if length2 else 0.0)
                    closest = tuple(a + fraction * d for a, d in zip(pos, delta))
                    if math.dist(closest, peer_pos) < clearance:
                        blocked = True
                        break
                if blocked:
                    continue
                if root_first:
                    index = names.index(name)
                    before = self.geometry.root if index == 0 else positions[index - 1]
                    after = positions[index + 1] if index + 1 < len(names) else None
                    root_limit = min(self.geometry.root_range, self.geometry.link_budget)
                    if (math.dist(before, next_pose) > (root_limit if index == 0 else self.geometry.link_budget) + 1e-8
                            or (after is not None and math.dist(next_pose, after) > self.geometry.link_budget + 1e-8)):
                        self._contraction_blocked = True
                        self._event('contraction_stopped', reason='link would exceed budget', vehicle=name)
                        return False
                if deadline is not None and time.monotonic() >= deadline:
                    self.failure = 'CHAIN_TICK_BUDGET_EXCEEDED'
                    return False
                lat, lon = local_xy_to_gps(*next_pose[:2])
                if not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, next_pose[2]):
                    self.failure = 'CHAIN_COMMAND_FAILED'
                    return False
                if self.in_transit is not None or root_first:
                    break
        return settled

    async def _confirm(self, names):
        profile = getattr(self.orch, 'flight_profile', None)
        wait = getattr(profile, 'recovery_confirm_wall_s', 0.0) if profile else 0.0
        await self.orch._confirm_fleet_recovery(wait, ids=names)
        return all(self.orch._recovery_ground_status(n) == 'ON_PAD'
                   and self.orch.drones[n].state.in_air is False
                   and self.orch.drones[n].state.armed is False for n in names)

    async def _rotate_one(self, name):
        started = self.orch.mission_clock.sim_elapsed_s
        self.in_transit = name
        try:
            # Clear an interrupted launch before recovering the deadline vehicle;
            # its hold can otherwise obstruct that vehicle's return corridor.
            for interrupted in list(self.active):
                if interrupted == name or interrupted not in self._deadline_deferred:
                    continue
                getattr(self.orch, 'climb_status', {})[interrupted] = 'RETURNING'
                await self.orch._recover_fanout_search([interrupted])
                if not await self._confirm([interrupted]):
                    self.failure = 'RECOVERY_UNCONFIRMED'
                    return
                self.active.remove(interrupted)
                getattr(self.orch, 'climb_status', {})[interrupted] = 'LANDED'
                self._deadline_deferred.discard(interrupted)
                if interrupted in self._deferred_on_pad:
                    self.launched.discard(interrupted)
                    self._deferred_on_pad.discard(interrupted)
            # Recovery may use an altitude above the launch layer. Claim the
            # transition before yielding to concurrent takeoff safety ticks.
            getattr(self.orch, 'climb_status', {})[name] = 'RETURNING'
            await self.orch._recover_fanout_search([name])
            if not await self._confirm([name]):
                self.failure = 'RECOVERY_UNCONFIRMED'
                return
            self.active.remove(name)
            getattr(self, 'battery_rotation_requests', set()).discard(name)
            getattr(self.orch, 'climb_status', {})[name] = 'LANDED'
            self._deadline_deferred.discard(name)
            if name in self._deferred_on_pad:
                self.launched.discard(name)
                self._deferred_on_pad.discard(name)
            vehicle = self.campaign[name]
            now = self.orch.mission_clock.sim_elapsed_s
            vehicle.sorties += 1
            vehicle.flown_since_charge_s += max(0.0, now - self.starts[name])
            vehicle.ready_at_sim_s = now + self.campaign_cfg.turnaround_s + self.campaign_cfg.recharge_full_s
            self._event('landed', vehicle=name, ready_at_sim_s=vehicle.ready_at_sim_s)
            # Give overdue holders priority over another long launch.
            if self.active and min(self._rotation_choice(now).individual_margins_s) <= 0:
                return
            if self.finishing or self.orch._progress_stopped() or self.failure:
                return
            index = self.order.index(name)
            self.cycle_s = max(self.cycle_s, self.orch.mission_clock.sim_elapsed_s - started)
            self.next_index = (index + 1) % len(self.order)
        finally:
            self._lane_target = None
            self.in_transit = None

    def _ready_parked(self, now):
        """Prefer unused aircraft, then those with confirmed completed recharge."""
        from uavx.mission_campaign import refresh_charge
        from uavx.flight.ardupilot_async_backend import LINK_FRESH_WALL_S
        for name in self.order:
            if name not in self.active and name not in self.launched and name not in self.launching:
                return name
        for name in self.order:
            if name in self.active or name in self.launching:
                continue
            vehicle = self.campaign[name]
            refresh_charge(self.campaign_cfg, vehicle, now)
            state = self.orch.drones[name].state
            battery = getattr(state, 'battery_percentage', None)
            age = getattr(self.orch.drones[name], 'rx_age_s', lambda _: None)('battery')
            pad = self.identities[name].pad
            tolerance = getattr(getattr(self.orch, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
            if (vehicle.sorties and vehicle.flown_since_charge_s == 0 and not state.armed
                    and not state.in_air and self.orch._recovery_ground_status(name) == 'ON_PAD'
                    and math.hypot(state.local_x_m - pad[0], state.local_y_m - pad[1]) <= tolerance
                    and age is not None and math.isfinite(age) and 0 <= age <= LINK_FRESH_WALL_S
                    and battery is not None and battery >= 99.0):
                return name
        return None

    def _launch_capped(self, name, now, slack):
        if now - self._last_launch_capped.get(name, -math.inf) >= 30:
            self._last_launch_capped[name] = now
            self._event('launch_capped', vehicle=name, slack_s=slack)

    async def _fill_parked(self, name, target):
        from uavx.flight.command_delivery import Owner
        try:
            ok = await self._launch_one(name, target)
            if not ok:
                if name not in self._deadline_deferred:
                    self.failure = 'CHAIN_RELAUNCH_FAILED'
                else:
                    state = self.orch.drones[name].state
                    if state.armed or state.in_air or state.relative_altitude_m > .5:
                        await self.orch._dispatch(name, 'hold', Owner.MISSION)
                        if name not in self.active:
                            self.active.append(name)
                            self.active.sort(key=self.order.index)
                    else:
                        self.launched.discard(name)
                        self.starts.pop(name, None)
                        self._deadline_deferred.discard(name)
        finally:
            self.launching.discard(name)
            self._launch_targets.pop(name, None)
            self._climb_releases.pop(name, None)
            ordered = sorted(self.active + list(self.launching), key=self.order.index)
            self._rejoin_slots = dict(zip(ordered, self._slots(len(ordered)))) if self.launching else None

    async def _run_launch_worker(self):
        import asyncio
        while not self.finishing and not self.orch._progress_stopped() and not self.failure:
            now = self.orch.mission_clock.sim_elapsed_s
            name = self._ready_parked(now)
            if name is None or len(self.active) + len(self.launching) >= len(self.order):
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            ordered = sorted(self.active + list(self.launching) + [name], key=self.order.index)
            slots = dict(zip(ordered, self._slots(len(ordered))))
            slack = self._return_slack(now, (name, now, slots[name]))
            if slack < self.cfg.rotation_lead_s:
                self._launch_capped(name, now, slack)
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            self.launching.add(name)
            self._rejoin_slots = slots
            self._launch_targets[name] = slots[name]
            release = self._climb_releases[name] = asyncio.Event()
            self._event('launch_queued', vehicle=name)
            task = asyncio.create_task(self._fill_parked(name, slots[name]))
            self._launch_tasks.add(task)
            def finished(completed):
                self._launch_tasks.discard(completed)
                if not completed.cancelled() and completed.exception() is not None:
                    self.failure = 'CHAIN_RELAUNCH_FAILED'
                    self._event('launch_error', error=repr(completed.exception()))
            task.add_done_callback(finished)
            waiter = asyncio.create_task(release.wait())
            try:
                await asyncio.wait((task, waiter), return_when=asyncio.FIRST_COMPLETED)
            finally:
                waiter.cancel()
                await asyncio.gather(waiter, return_exceptions=True)

    def _verification_gate(self, name, target_xy, altitude):
        """Prove the straight leg against live chain neighbors and traffic."""
        if name not in self.active or self.in_transit is not None:
            return False
        start = self._position(name)
        end = (*target_xy, altitude)
        if not all(math.isfinite(v) for v in (*start, *end)) or not self._allowed(end):
            return False
        if not all(self.orch._positions_fresh(list(self.orch.drones)).values()):
            return False
        index = self.active.index(name)
        neighbors = [(self.geometry.root if index == 0 else self._position(self.active[index - 1]),
                      min(self.geometry.root_range, self.geometry.link_budget) if index == 0
                      else self.geometry.link_budget)]
        if index + 1 < len(self.active):
            neighbors.append((self._position(self.active[index + 1]), self.geometry.link_budget))
        if any(not all(math.isfinite(v) for v in peer) or
               max(math.dist(start, peer), math.dist(end, peer)) > limit
               for peer, limit in neighbors):
            return False
        delta = tuple(b - a for a, b in zip(start, end))
        length2 = sum(v * v for v in delta)
        separation = max(22.0, self.orch.config.safety.min_separation_m)
        for peer, drone in self.orch.drones.items():
            if peer == name or not (drone.state.armed or drone.state.in_air):
                continue
            point = self._position(peer)
            if not all(math.isfinite(v) for v in point):
                return False
            t = (max(0.0, min(1.0, sum((p - a) * d for p, a, d in
                                              zip(point, start, delta)) / length2)) if length2 else 0.0)
            if math.dist(point, tuple(a + t * d for a, d in zip(start, delta))) < separation:
                return False
        return True

    async def _verify_one(self, name):
        import asyncio
        from uavx.flight.command_delivery import Owner
        self.orch._chain_verification_gate = self._verification_gate
        try:
            timeout = 2 * self.orch.perception_config.verification_timeout_s + 10.0
            await asyncio.wait_for(self.orch._verification_at_waypoint(name, self.cfg.altitude_m, [name]), timeout)
        except asyncio.TimeoutError:
            await self.orch._dispatch(name, 'hold', Owner.MISSION)
            self.failure = 'CHAIN_VERIFICATION_TIMEOUT'
        finally:
            self.orch._chain_verification_gate = None

    def _rotation_choice(self, now):
        ages = [max(0.0, now - self.starts[n]) for n in self.active]
        speed = min(5.0, self.cfg.max_speed_mps)
        recovery = [math.dist(self._position(n), (*self.identities[n].pad, 0.0)) / speed + 60.0
                    for n in self.active]
        preferred = next((i for i, n in enumerate(self.active)
                          if self.order.index(n) >= self.next_index), 0)
        battery = self.orch.config.safety.battery
        sweep = self.orch.search_sweep
        choice = select_rotation(ages, recovery, cycle_s=self.cycle_s,
                                 endurance_s=battery.uav_max_flight_time_s,
                                 reserve_fraction=max(.25, sweep.endurance_reserve_fraction),
                                 critical_fraction=max(.20, battery.critical_rth_percent / 100),
                                 inflation=self.cfg.recovery_inflation, next_index=preferred)
        requests = getattr(self, 'battery_rotation_requests', set())
        forced = [i for i, name in enumerate(self.active) if name in requests]
        if forced:
            margins = list(choice.individual_margins_s)
            for i in forced:
                margins[i] = min(0.0, margins[i])
            index = min(forced, key=lambda i: margins[i])
            return RotationChoice(index, 'individual_deadline', choice.worst_margin_s, tuple(margins))
        return choice

    def _return_slack(self, now, extra=None):
        """Budget the serial return queue, including launches still in transit."""
        speed = min(5.0, self.cfg.max_speed_mps)
        battery = self.orch.config.safety.battery
        reserve = max(.25, self.orch.search_sweep.endurance_reserve_fraction)
        critical = max(.20, battery.critical_rth_percent / 100)
        # Evaluate the queue when the proposed launch reaches its slot.
        transit = (math.dist(self._position(extra[0]), extra[2]) / speed
                   if extra is not None else 0.0)
        due_time = now + transit
        entries = [(n, self.starts[n], self._position(n)) for n in self.active]
        entries.extend((n, self.starts[n], slot) for n, slot in self._launch_targets.items()
                       if n in self.starts and n not in self.active)
        if extra is not None and extra[0] not in {entry[0] for entry in entries}:
            entries.append(extra)
        margins, returns = [], []
        for name, start, position in entries:
            estimate = math.dist(position, (*self.identities[name].pad, 0.0)) / speed + 60.0
            margins.append(recovery_deadline(battery.uav_max_flight_time_s, estimate,
                                            reserve, critical, self.cfg.recovery_inflation)
                           - max(0.0, due_time - start))
            returns.append(estimate * self.cfg.recovery_inflation)
        return return_queue_slack(margins, returns)

    def _check_formation_complete(self):
        if (not self._formation_complete and self.order and len(self.active) == len(self.order)
                and all(math.dist(self._position(n), slot) <= self.cfg.slot_tolerance_m
                        for n, slot in zip(self.active, self._active_slots()))):
            self._formation_complete = True
            self._event('formation_complete')

    async def _tick(self, now):
        import asyncio
        import time
        deadline = time.monotonic() + TICK_BUDGET_S
        await asyncio.sleep(0)
        await self.orch._hop_safety_tick()
        self._report(now)
        if self.orch._progress_stopped():
            return self.orch._stop_request or 'STOPPED'
        problem = self.orch._staged_live_guard()
        if problem:
            # Apply measured-separation holds before stopping on a live-guard violation.
            await self._move_chain(0.0, advance=False)
            self._event('live_guard', reason=str(problem))
            return 'CHAIN_LIVE_GUARD'
        if time.monotonic() >= deadline:
            return 'CHAIN_TICK_BUDGET_EXCEEDED'
        if self.verification_task is not None:
            if self.verification_task.done():
                await self.verification_task
                self.verification_task = None
                if self.failure:
                    return self.failure
            else:
                return None
        dt = 1.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now
        if self._deadline_deferred:
            # Interrupted aircraft hold their measured positions until the
            # deadline rotation can recover them; do not assign chain slots.
            await self._hold_separation()
        else:
            await self._move_chain(dt, deadline=deadline)
        self._check_formation_complete()
        if self.failure:
            return self.failure
        if time.monotonic() >= deadline:
            return 'CHAIN_TICK_BUDGET_EXCEEDED'
        if self._launch_worker is None or self._launch_worker.done():
            if self._launch_worker is not None:
                await self._launch_worker
            self._launch_worker = asyncio.create_task(self._run_launch_worker())
        if self.rotation_task is not None and self.rotation_task.done():
            await self.rotation_task
            self.rotation_task = None
        if self.rotation_task is None:
            choice = self._rotation_choice(now) if self.active else None
            if (choice is not None and choice.reason != 'individual_deadline'
                    and self._return_slack(now) <= self.cfg.rotation_lead_s):
                index = min(range(len(self.active)), key=lambda i: choice.individual_margins_s[i])
                choice = RotationChoice(index, 'staggered_return', choice.worst_margin_s,
                                        choice.individual_margins_s)
            if (choice is not None and choice.index is not None and choice.reason == 'ordered'
                    and self.cfg.opening_sweep_defer_rotation and not self.opening_sweep_done):
                if not self._opening_sweep_deferred:
                    self._event('opening_sweep_defer_ordered', vehicle=self.active[choice.index])
                    self._opening_sweep_deferred = True
                choice = None
            if choice is not None and choice.index is not None:
                import asyncio
                self.in_transit = self.active[choice.index]
                self.rotation_task = asyncio.create_task(self._rotate_one(self.in_transit))
                self._event('rotation', vehicle=self.in_transit, reason=choice.reason)
            elif (getattr(self.orch, 'verification', None) is not None
                  and any(t.status == 'QUEUED' and t.refused_until_s <= now
                          for t in self.orch.verification.queue.tasks.values())
                  and all(math.dist(self._position(n), slot) <= self.cfg.slot_tolerance_m
                          for n, slot in zip(self.active, self._active_slots()))):
                altitude = min(self.cfg.altitude_m, self.orch.perception_config.verify_max_alt_m,
                               self.orch.perception_config.verify_divert_alt_m or self.cfg.altitude_m)
                candidates = {c.candidate_id: c for c in self.orch.verification.tracker.items}
                eligible = [(n, candidates[t.candidate_id]) for t in self.orch.verification.queue.tasks.values()
                            if t.status == 'QUEUED' and t.refused_until_s <= now and t.candidate_id in candidates
                            for n in self.active
                            if self._verification_gate(n, candidates[t.candidate_id].enu, altitude)]
                if eligible:
                    from uavx.flight.command_delivery import Owner
                    for name in self.active:
                        if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                            return 'CHAIN_COMMAND_FAILED'
                    name, _ = min(eligible, key=lambda pair: math.dist(self._position(pair[0])[:2], pair[1].enu))
                    self.verification_task = asyncio.create_task(self._verify_one(name))
        return None

    async def _contract(self):
        """Contract in guarded, root-first steps to the closest separated layout."""
        import asyncio
        import time
        from dataclasses import replace
        if not self.active or self.orch._progress_stopped():
            return
        budget = self.geometry.link_budget
        self._contraction_blocked = False
        # A zero-length chain would violate pairwise separation and the root's
        # altitude difference; stop at the smallest safe geometry instead.
        minimum = max(self.geometry.separation + 2 * self.cfg.slot_tolerance_m + 4,
                      abs(self.geometry.altitude - self.geometry.root[2]) + 1)
        deadline = time.monotonic() + self.orch.fleet_safety_cfg.climb_timeout_wall_s
        while budget > minimum and time.monotonic() < deadline and not self.orch._progress_stopped():
            candidate = max(minimum, budget - min(5., self.cfg.max_speed_mps))
            try:
                geometry = replace(self.geometry, link_budget=candidate, pose_allowed=self._allowed)
                targets = geometry.slots(len(self.active), self.sweep_y)
            except ValueError:
                self._event('contraction_limit', link_budget_m=budget)
                return
            last = -math.inf
            while time.monotonic() < deadline and not self.orch._progress_stopped():
                self.orch.mission_clock.update()
                now = self.orch.mission_clock.sim_elapsed_s
                if now - last >= 1.0:
                    last = now
                    await self.orch._hop_safety_tick()
                    self._report(now)
                    if self.orch._staged_live_guard():
                        self._event('contraction_stopped', reason='live guard')
                        return
                    if await self._move_chain(1., advance=False, targets=targets, root_first=True):
                        break
                    if self.failure or self._contraction_blocked:
                        return
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            else:
                return
            budget = candidate
            self._event('contraction', link_budget_m=budget)

    async def _recover_all(self):
        names = [n for n in reversed(self.order) if n in self.launched]
        try:
            await self._contract()
        except Exception as exc:
            self._event('contraction_error', error=repr(exc))
            self.failure = 'CHAIN_EXECUTION_FAILED'
        confirmed = True
        if names:
            try:
                # Fan-in needs the complete airborne fleet as holders. It still
                # serializes l-chain releases and verifies each landing.
                await self.orch._recover_fanout_search(names)
                confirmed = await self._confirm(names)
            except Exception as exc:
                self._event('recovery_error', vehicles=names, error=repr(exc))
                confirmed = False
        if names:
            try:
                # A later fresh confirmation supersedes an earlier timeout.
                # Never infer recovery from the landing command itself.
                confirmed = await self._confirm(list(reversed(names)))
            except Exception as exc:
                self._event('confirmation_error', error=repr(exc))
                confirmed = False
        if confirmed:
            self.active = [name for name in self.active if name not in names]
        return confirmed

    async def run(self) -> str:
        import asyncio
        reason = 'COMPLETED'
        self.orch._mission_phase = 'SEARCH'
        self.battery_rotation_requests = set()
        self.orch._active_chain_executor = self
        try:
            slots = self._slots(len(self.order))
            self._initial_launch = True
            launch_tasks = []

            async def monitor_launch_separation():
                while True:
                    await self._hold_separation()
                    await asyncio.sleep(min(self.orch._tick_s(), .2))

            monitor = asyncio.create_task(monitor_launch_separation())
            try:
                for name, target in zip(self.order, slots):
                    if self.orch._progress_stopped():
                        reason = self.orch._stop_request or 'STOPPED'
                        break
                    now = self.orch.mission_clock.sim_elapsed_s
                    slack = self._return_slack(now, (name, now, target))
                    if slack < self.cfg.rotation_lead_s:
                        self._launch_capped(name, now, slack)
                        break
                    self._climb_releases[name] = asyncio.Event()
                    self._launch_targets[name] = target
                    task = asyncio.create_task(self._launch_one(name, target))
                    launch_tasks.append((name, task))
                    release = asyncio.create_task(self._climb_releases[name].wait())
                    try:
                        await asyncio.wait((task, release), return_when=asyncio.FIRST_COMPLETED)
                    finally:
                        release.cancel()
                        await asyncio.gather(release, return_exceptions=True)
                    if task.done() and not task.result() and name not in self._deadline_deferred:
                        reason = self.orch._stop_request or 'CHAIN_LAUNCH_FAILED'
                        break
                results = await asyncio.gather(*(task for _, task in launch_tasks))
                for (name, _), launched in zip(launch_tasks, results):
                    if not launched and name not in self._deadline_deferred:
                        reason = self.orch._stop_request or 'CHAIN_LAUNCH_FAILED'
                self._check_formation_complete()
            finally:
                monitor.cancel()
                await asyncio.gather(monitor, return_exceptions=True)
                for _, task in launch_tasks:
                    if not task.done():
                        task.cancel()
                await asyncio.gather(*(task for _, task in launch_tasks), return_exceptions=True)
                for name, _ in launch_tasks:
                    self._climb_releases.pop(name, None)
                    self._launch_targets.pop(name, None)
            self._initial_launch = False
            # Recover interrupted airborne legs to their own pads. A vehicle
            # deferred before arming remains eligible for a later launch.
            from uavx.flight.command_delivery import Owner
            for name in self.order:
                if name not in self._deadline_deferred:
                    continue
                state = self.orch.drones[name].state
                if state.armed or state.in_air or state.relative_altitude_m > .5:
                    if not state.in_air and state.relative_altitude_m <= .5:
                        self._deferred_on_pad.add(name)
                    if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                        reason = 'CHAIN_COMMAND_FAILED'
                    if name not in self.active:
                        self.active.append(name)
                else:
                    self.launched.discard(name)
                    self.starts.pop(name, None)
                    self._deadline_deferred.discard(name)
            self.active.sort(key=self.order.index)
            search_start = None
            if not self.active and not self.opening_sweep_done:
                self.opening_sweep_done = True
                self._event('opening_sweep_complete', sweep_y=self.sweep_y)
            if not self.active and reason == 'COMPLETED':
                reason = 'CHAIN_NO_VEHICLES'
            coverage = getattr(self.orch, 'frame_coverage', None)
            coverage_total = (coverage.stats()['cells_total'] if coverage is not None
                              and hasattr(coverage, 'last') else None)
            last_tick = -math.inf
            while reason == 'COMPLETED':
                self.orch.mission_clock.update()
                now = self.orch.mission_clock.sim_elapsed_s
                if coverage_total and len(coverage.last) >= coverage_total:
                    break
                if (search_start is None and len(self.launched) == len(self.order)
                        and (self.rotation_task is None or self.rotation_task.done())):
                    search_start = now
                if (self.orch.search_sweep.max_search_sim_s <= 0
                        or (search_start is not None
                            and now - search_start >= self.orch.search_sweep.max_search_sim_s)):
                    if coverage is not None and coverage.stats()['fraction_observed'] < 1.0:
                        reason = 'COVERAGE_INCOMPLETE'
                    break
                if now - last_tick >= 1.0:
                    last_tick = now
                    reason = await self._tick(now) or 'COMPLETED'
                await asyncio.sleep(min(self.orch._tick_s(), .2))
        except Exception as exc:
            reason = 'CHAIN_EXECUTION_FAILED'
            self._event('execution_error', error=repr(exc))
        finally:
            self.finishing = True
            if self._launch_worker is not None:
                self._launch_worker.cancel()
                await asyncio.gather(self._launch_worker, return_exceptions=True)
            for task in self._launch_tasks:
                task.cancel()
            await asyncio.gather(*self._launch_tasks, return_exceptions=True)
            if self.verification_task is not None:
                self.verification_task.cancel()
                try:
                    await self.verification_task
                except asyncio.CancelledError:
                    pass
            if self.rotation_task is not None:
                # Recovery must finish before another recovery is started.
                try:
                    await self.rotation_task
                except Exception as exc:
                    reason = 'CHAIN_EXECUTION_FAILED'
                    self._event('rotation_error', error=repr(exc))
            if self.failure:
                reason = self.failure
            self.orch._mission_phase = 'RECOVERY'
            self.orch._active_chain_executor = None
            if not await self._recover_all():
                reason = 'RECOVERY_UNCONFIRMED'
            elif self.failure and reason == 'COMPLETED':
                reason = self.failure
            self._event('termination', reason=reason)
        return reason
