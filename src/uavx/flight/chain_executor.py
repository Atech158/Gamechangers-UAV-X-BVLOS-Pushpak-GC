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


# The recorded final-recovery landing cadence includes apron clearance and
# follower compaction (about 33 seconds per landing in the measured run).
ASEE_LANDING_SLOT_S = 33.0
ASEE_QUEUE_SLOT_S = ASEE_LANDING_SLOT_S
ASEE_TRIGGER_LEAD_S = 10.0
ASEE_RELAUNCH_HORIZON_S = 55.0
ASEE_MIN_FLEET = 8
# FP01 (ckpt-asee-compliant-07272e4): a safety stop sets _progress_stopped() for the rest of
# the mission, so a global no-landing-progress window gated on "not stopped" never fires during
# the one recovery that matters. Bounded retry: refresh telemetry and give the apron this many
# extra ASEE_RECOVERY_STALL_WINDOW_S windows before failing closed with RECOVERY_INFEASIBLE.
ASEE_RECOVERY_STALL_WINDOW_S = 120.0
ASEE_RECOVERY_STALL_RETRY_LIMIT = 2


def predict_ordered_recovery(entries, now, *, endurance, reserve, critical, inflation,
                             slot_s=ASEE_QUEUE_SLOT_S):
    """Predict landing admission and metric deadline in executor order, in simulation seconds.

    Transit can proceed while earlier aircraft land; the apron
    itself is serial. Entries contain vehicle, start_s, transit_s and
    compaction_s. The metric's pad estimate is exactly 60 seconds.
    """
    finish = now
    result = []
    for entry in entries:
        ready = now + inflation * entry['transit_s'] + entry.get('compaction_s', 0.)
        admission = max(finish, ready)
        finish = admission + slot_s
        deadline = entry['start_s'] + recovery_deadline(endurance, 60., reserve, critical, inflation)
        result.append(dict(vehicle=entry['vehicle'], predicted_completion=finish, predicted_admission=admission,
                           deadline=deadline, slack=deadline-finish))
    return result, max((e['predicted_completion'] - now for e in result), default=0.)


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


def return_queue_slack(margins: Sequence[float], returns: Sequence[float], capacity: int = 1) -> float:
    """Minimum remaining deadline margin after serial earliest-deadline returns."""
    if len(margins) != len(returns):
        raise ValueError('margins and returns must have equal length')
    if capacity < 1:
        raise ValueError("capacity must be positive")
    lanes = [0.0] * capacity
    slack = math.inf
    for margin, duration in sorted(zip(margins, returns), key=lambda item: item[0]):
        index = min(range(capacity), key=lanes.__getitem__)
        lanes[index] += duration
        slack = min(slack, margin - lanes[index])
    return slack


def recovery_wave_schedule(entries, conflicts, capacity):
    """Schedule earliest-deadline entries in mutually compatible pad waves.

    Entries contain margin_s, return_duration_s and pad; input is not mutated.
    """
    if capacity < 1:
        raise ValueError('capacity must be positive')
    remaining = sorted((dict(e) for e in entries), key=lambda e: e['margin_s'])
    result, start, wave = [], 0.0, 0
    while remaining:
        group, deferred = [], []
        for entry in remaining:
            if len(group) < capacity and all(not conflicts(entry['pad'], other['pad']) for other in group):
                group.append(entry)
            else:
                deferred.append(entry)
        duration = max(e['return_duration_s'] for e in group)
        for lane, entry in enumerate(group):
            entry.update(wave_index=wave, lane_index=lane, wait_before_start_s=start,
                         finish_s=start + duration, entry_slack_s=entry['margin_s'] - start)
            result.append(entry)
        start += duration
        wave += 1
        remaining = deferred
    return result


def recovery_resource_schedule(entries, conflicts, capacity, landing_duration, return_capacity=None):
    """EDF list schedule with concurrent transit and independently released descents."""
    if capacity < 1 or landing_duration <= 0:
        raise ValueError('invalid landing resource')
    result = []
    for entry in sorted((dict(e) for e in entries), key=lambda e: e['margin_s']):
        admission = 0.0
        if return_capacity is not None and len(result) >= return_capacity:
            admission = sorted(e['finish_s'] for e in result)[-return_capacity]
        release = admission + entry['transit_s']
        start = release
        while True:
            overlapping = [e for e in result if e['landing_start_s'] < start + landing_duration
                           and e['finish_s'] > start]
            # Capacity may be exceeded in only part of this interval. Inspect
            # all interval boundaries, rather than counting the union.
            boundaries = [start] + [e['landing_start_s'] for e in overlapping
                                     if e['landing_start_s'] > start]
            blocked = [e for e in overlapping if conflicts(entry['pad'], e['pad'])]
            for t in boundaries:
                concurrent = [e for e in overlapping if e['landing_start_s'] <= t < e['finish_s']]
                if len(concurrent) >= capacity:
                    blocked.extend(concurrent)
            if not blocked:
                break
            start = min(e['finish_s'] for e in blocked if e['finish_s'] > start)
        wait = start - entry['transit_s']
        entry.update(release_s=release, landing_start_s=start, hover_wait_s=wait,
                     descent_capacity=capacity, finish_s=start + landing_duration,
                     entry_slack_s=entry['margin_s'] - wait)
        result.append(entry)
    return result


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
        mapping = getattr(cfg, 'asee_slot_of_vehicle', {}) if getattr(cfg, 'asee_mode', False) else {}
        self._asee_mapping_valid = True
        if mapping:
            # keys are vehicle names or fleet indices (position in the sysid-sorted fleet)
            mapping = {(self.order[k] if isinstance(k, int) and not isinstance(k, bool) and 0 <= k < len(self.order)
                        and k not in [str(n) for n in self.order] else str(k)): v for k, v in mapping.items()}
            self._asee_mapping_valid = (set(mapping) == set(self.order) and sorted(mapping.values()) == list(range(len(self.order))))
            if self._asee_mapping_valid:
                self.order.sort(key=mapping.__getitem__)
        sequence = getattr(cfg, 'asee_launch_order', []) if getattr(cfg, 'asee_mode', False) else []
        if sequence and sorted(sequence) != list(range(len(self.order))):
            raise ValueError('ASEE launch order must cover the active fleet')
        self._asee_launch_order = [self.order[i] for i in sequence] if sequence else list(self.order)
        self.active = []
        self.launched = set()
        from uavx.flight.pad_reservations import PadReservationTable
        self.pad_reservations = PadReservationTable(max(20.0, orch.config.safety.min_separation_m) + 5.0)
        self._pad_waited = set()
        self._leg_reservations = {}
        self._climb_releases = {}
        self.launching = set()
        self._launch_worker = None
        self._launch_tasks = set()
        self._last_launch_capped = {}
        self._launch_targets = {}
        self._formation_complete = False
        self._asee_sortie = 1
        self._asee_sortie_started = None
        self._asee_first_formation_duration = None
        self._asee_deployment_capped = False
        self._asee_partial_order = None
        self._asee_capped_slotting = False
        self._asee_assembly_verified = False
        self._asee_slot_assignments = {}
        self._asee_frontier_routes = {}
        self._asee_sortie2_paths = {}
        self._asee_slot_fallback = False
        self._asee_clearance_wait = {}
        self.phase = 'STEADY'
        self._admission_refused_since = None
        self.starts = {}
        self.next_index = 0
        self.sweep_y = -475.0 if getattr(cfg, "asee_mode", False) else geometry.bounds[2]
        self.asee_state = "ASSEMBLING"
        self._asee_origin = None
        self._asee_sweep_tick = None
        self._asee_sweep_log = -math.inf
        self._asee_rotations = 0
        self._asee_side = -1
        self._asee_queue = []
        self._asee_charged = []
        self._asee_route_index = {}
        self._asee_landing = None
        self._asee_relaunch = None
        self._asee_deadline_stop = False
        self._asee_stall_since = {}
        self._asee_stall_reason = {}
        self._asee_final = False
        self._asee_recovery_stall_retries = 0
        self._asee_last_launch = -math.inf
        self._asee_last_takeoff = -math.inf
        self._asee_takeoff_lock = None
        self._asee_vertices = {}
        self._asee_vertex_visits = {}
        self._asee_vertex_holds = set()
        self._asee_blocked_events = {}
        self._asee_move_trace = {}
        self._asee_carrot = {}
        self._asee_land_gate_events = {}
        self._asee_landing_deadlines = {}
        self._asee_wait_for = {}
        self._asee_cycle_yields = {}
        self._asee_initial_pending = set()
        self._asee_initial_tasks = {}
        self._asee_initial_admitted = set()
        self._asee_launch_holds = {}
        self._asee_in_slot = set()
        self._asee_aborting = {}
        from uavx.flight.apron_supervisor import ApronSupervisor
        self._apron = ApronSupervisor({n: v.pad for n, v in self.identities.items()})
        self._apron_wait_events = {}
        self.direction = 1
        self.opening_sweep_done = False
        self._opening_sweep_deferred = False
        self.in_transit = None
        self.returning = set()
        self._return_state = {}
        self._fix_of = {}
        self._routing_tasks = {}
        self._return_routes = {}
        self._landing_task = None
        self._approach_fixes_cache = None
        self._launch_admitted_at = {}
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
        self._return_yields = {}
        self._return_displaced_launches = {}
        self._route_estimates = {}
        self._planned_return_estimates = {}
        self._return_blockers = {}
        self._return_wait_started = {}
        self._return_escalated = set()
        self._deadline_deferred = set()
        self._deferred_on_pad = set()
        self._events_path = pathlib.Path(orch.config.logging.output_dir) / 'l_chain_events.jsonl'
        self._events_path.parent.mkdir(parents=True, exist_ok=True)

    def _event(self, event, **values):
        import json
        with self._events_path.open('a', encoding='utf-8') as out:
            out.write(json.dumps({'event': event, 'sim_s': self.orch.mission_clock.sim_elapsed_s,
                                  **values}, allow_nan=False) + '\n')

    async def _acquire_pad(self, name, kind):
        import asyncio
        table = self.pad_reservations
        pad = tuple(self.identities[name].pad)
        started = self.orch.mission_clock.sim_elapsed_s
        logged = False
        acquired = False
        self._pad_waited.discard(name)
        try:
            while self._asee_final or not self.orch._progress_stopped():
                if kind == 'takeoff' and self.finishing:
                    return False
                now = self.orch.mission_clock.sim_elapsed_s
                state = self.orch.drones[name].state
                battery = getattr(state, 'battery_percentage', None)
                battery = battery if battery is not None and math.isfinite(battery) else math.inf
                margin = math.inf
                if kind == 'landing' and name in self.active and name in self.starts:
                    margin = self._rotation_choice(now).individual_margins_s[self.active.index(name)]
                granted = table.request(name, pad, kind, now, battery, margin)
                if granted:
                    req = table.granted[name]
                    self._event('reservation_granted', vehicle=name, pad=pad, kind=kind,
                                wait_s=max(0., now - req.requested_at),
                                parallel_landings=sum(r.kind == 'landing' for r in table.granted.values()))
                    acquired = True
                    return True
                self._pad_waited.add(name)
                if not logged:
                    self._event('reservation_wait', vehicle=name, pad=pad, kind=kind, wait_s=max(0., now-started),
                                parallel_landings=sum(r.kind == 'landing' for r in table.granted.values()))
                    logged = True
                await self.orch._hop_safety_tick()
                await self._hold_separation()
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            return False
        finally:
            if not acquired:
                self._release_pad(name)

    def _release_pad(self, name):
        req = self.pad_reservations.release(name)
        if req is not None:
            now = self.orch.mission_clock.sim_elapsed_s
            self._event('reservation_released', vehicle=name, pad=req.pad, kind=req.kind,
                        wait_s=max(0., (req.granted_at if req.granted_at is not None else now) - req.requested_at),
                        parallel_landings=sum(r.kind == 'landing' for r in self.pad_reservations.granted.values()))

    def _expire_distant_landing_holds(self, now):
        """Expire only old landing holds with a known position clear of the pad."""
        from uavx.flight.ardupilot_async_backend import LINK_FRESH_WALL_S
        for name, req in list(self.pad_reservations.granted.items()):
            if req.kind != 'landing' or req.granted_at is None or now - req.granted_at < 120.0:
                continue
            drone = self.orch.drones[name]
            if not self.orch._telemetry_capable(drone):
                continue
            age = drone.rx_age_s('position')
            if age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S:
                continue
            state = drone.state
            position = (state.local_x_m, state.local_y_m)
            if all(math.isfinite(v) for v in position) and math.dist(position, req.pad) > 30.0:
                self._release_pad(name)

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

    def _asee_initial_slot_index(self, name):
        """Choose a unique initial slot for the selected deployment mode."""
        rank = self._asee_launch_order.index(name)
        if self._asee_sortie >= 2:
            self._asee_slot_assignments[name] = rank
            return rank
        if self._asee_capped_slotting:
            if name not in self._asee_slot_assignments:
                used = set(self._asee_slot_assignments.values())
                available = [i for i in range(min(len(self.order), (ASEE_MIN_FLEET if getattr(self.cfg, "asee_fleet_size", 8) == 8 else self.cfg.asee_fleet_size))) if i not in used]
                if not available:
                    return rank
                self._asee_slot_assignments[name] = (available[-1] if self._asee_sortie >= 2 or self._asee_slot_fallback else rank)
            return self._asee_slot_assignments[name]
        return max(0, min(len(self.order), (ASEE_MIN_FLEET if getattr(self.cfg, "asee_fleet_size", 8) == 8 else self.cfg.asee_fleet_size)) - 1 - rank)

    def _asee_launch_route_clear(self, name):
        """Check stationary aircraft and occupied slots; moving traffic uses leg reservations."""
        from uavx.flight.asee_lchain import l_slots, launch_route_slot_clearances
        index = self._asee_initial_slot_index(name)
        slots = l_slots(self.sweep_y)
        points = []
        occupied_slots = set()
        stationary = self._asee_in_slot | set(self._asee_cycle_yields)
        for peer in stationary:
            if peer == name or peer not in self.orch.drones:
                continue
            pos = self._position(peer)[:2]
            if not all(math.isfinite(v) for v in pos):
                return False
            points.append(pos)
            if peer in self._asee_slot_assignments:
                occupied_slots.add(self._asee_slot_assignments[peer])
                points.append(slots[self._asee_slot_assignments[peer]])
        if self._asee_sortie >= 2:
            from uavx.flight.asee_lchain import holding_route, holding_slot, _point_segment_distance, _segment_distance
            route = holding_route(index, 1)
            if not all(self._allowed((*p, self.cfg.altitude_m)) for p in route):
                return False
            for peer, peer_index in list(self._asee_slot_assignments.items()):
                if peer == name or peer not in self.orch.drones:
                    continue
                state = self.orch.drones[peer].state
                if peer not in self.launching and not state.in_air and not state.armed:
                    continue
                pos = self._position(peer)[:2]
                if not all(math.isfinite(v) for v in pos):
                    return False
                obstacles = (pos, holding_slot(peer_index, 1)) if peer in stationary else (holding_slot(peer_index, 1),)
                if any(_point_segment_distance(p, a, b) < 22. for p in obstacles
                       for a, b in zip(route, route[1:])):
                    return False
                # The shared inbound lane may be used in trail. Preserve clearance
                # from the leader's final leg, and admit only once it has progressed
                # at least 40 m beyond the lane entrance (or reached that leg).
                final_leg = holding_route(peer_index, 1)[-2:]
                if _segment_distance(*route[-2:], *final_leg) < 22.:
                    return False
                if peer not in stationary:
                    if pos[1] - route[1][1] < 40.:
                        return False
                    # A leader must actually be on the northbound lane or its
                    # final leg; proximity to an unrelated path is not progress.
                    if not (-594. <= pos[0] <= -525. and
                            pos[1] <= holding_slot(peer_index, 1)[1] + 3.):
                        return False
            return True
        distances = launch_route_slot_clearances(index, self.identities[name].pad[1], self.sweep_y, points)
        return all(math.isfinite(d) and d >= 22. for d in distances)

    def _asee_admit_clear_route(self, name):
        now = self.orch.mission_clock.sim_elapsed_s
        if self._asee_launch_route_clear(name):
            self._asee_clearance_wait.pop(name, None)
            return True
        started, last_log = self._asee_clearance_wait.get(name, (now, -math.inf))
        if now - last_log >= 10.:
            self._event('launch_route_clearance_refused', vehicle=name,
                        slot=self._asee_initial_slot_index(name), sweep_y=self.sweep_y,
                        wait_s=max(0., now - started))
            last_log = now
        self._asee_clearance_wait[name] = (started, last_log)
        if self._asee_sortie < 2 and now - started > 60. and not self._asee_slot_fallback:
            self._asee_slot_fallback = True
            self._asee_slot_assignments.pop(name, None)
            if self._asee_launch_route_clear(name):
                self._asee_clearance_wait.pop(name, None)
                return True
        return False

    def _asee_sweep_interlocked(self):
        if not self._asee_capped_slotting:
            return False
        names = self._asee_partial_order
        ready = (not self._asee_initial_pending and not self.launching
                 and (self._asee_assembly_verified or (names is not None
                 and len(self.active) == len(names)
                 and all(getattr(self.orch.drones[n].state, 'in_air', False)
                         and math.dist(self._position(n), slot) <= self.cfg.slot_tolerance_m
                         for n, slot in zip(self.active, self._active_slots())))))
        if not ready:
            self._event('capped_sweep_interlock', state=self.asee_state, sweep_y=self.sweep_y)
        return not ready

    def _active_slots(self):
        if getattr(self.cfg, "asee_mode", False):
            from uavx.flight.asee_lchain import l_slots
            slots = l_slots(self.sweep_y)
            if self._initial_launch and self._asee_partial_order is None:
                return tuple((*slots[self._asee_initial_slot_index(n)], self.cfg.altitude_m)
                             for n in self.active)
            return tuple((*slots[(self._asee_partial_order or self.order).index(n)], self.cfg.altitude_m) for n in self.active)
        if self._rejoin_slots is not None:
            return tuple(self._rejoin_slots[n] for n in self.active)
        return self._slots(len(self.active))

    def _leg_clear(self, name, start, end, *, escape_return=None, commanded_only=False):
        """Conservatively check the horizontal leg against peer motion envelopes."""
        from uavx.flight.fleet_safety import _segment_distance
        if getattr(self.cfg, "asee_mode", False):
            return self._asee_leg_clear(name, start, end)
        slots = dict(zip(self.active, self._active_slots())) if self.active else {}
        separation = max(22.0, self.orch.config.safety.min_separation_m)
        for peer, drone in self.orch.drones.items():
            if peer == name:
                continue
            state = drone.state
            table = getattr(self, 'pad_reservations', None)
            pad_op = ((table.granted.get(peer) or table.waiting.get(peer)) if table else None)
            returning = (peer == self.in_transit or peer in self.returning or
                         getattr(self.orch, 'climb_status', {}).get(peer) == 'RETURNING' or
                         (pad_op is not None and pad_op.kind == 'landing'))
            if returning and peer == escape_return:
                # The return is held while this blocker exits its corridor.
                # Check its measured position below; the full corridor would
                # reject every escape that starts inside it.
                position = self._position(peer)
                if (not all(math.isfinite(v) for v in position) or
                        _segment_distance(start[:2], end[:2], position[:2], position[:2]) < separation):
                    return False, peer
                continue
            airborne = getattr(state, 'armed', False) or getattr(state, 'in_air', False)
            if airborne:
                for a, b in getattr(self, '_return_routes', {}).get(peer, ()):
                    if _segment_distance(start[:2], end[:2], a[:2], b[:2]) < separation:
                        return False, peer
            if returning and airborne:
                position = self._position(peer)
                pad = self.identities[peer].pad
                reservation = self._leg_reservations.get(peer)
                if (not all(math.isfinite(v) for v in position) or
                        _segment_distance(start[:2], end[:2], position[:2], pad[:2]) < separation or
                        (reservation is not None and
                         (_segment_distance(start[:2], end[:2], position[:2], reservation[1][:2]) < separation or
                          _segment_distance(start[:2], end[:2], reservation[0][:2], reservation[1][:2]) < separation))):
                    return False, peer
                continue
            if pad_op is not None and pad_op.kind == 'takeoff' and peer in table.granted:
                if _segment_distance(start[:2], end[:2], pad_op.pad, pad_op.pad) < separation:
                    return False, peer
            reservation = self._leg_reservations.get(peer)
            if reservation is not None:
                position = self._position(peer)
                origin = position if airborne else reservation[0]
                if (not all(math.isfinite(v) for v in origin)
                        or _segment_distance(start[:2], end[:2], origin[:2], reservation[1][:2]) < separation
                        or _segment_distance(start[:2], end[:2], reservation[0][:2], reservation[1][:2]) < separation):
                    return False, peer
                continue
            if not (getattr(state, 'armed', False) or getattr(state, 'in_air', False)):
                continue
            position = self._position(peer)
            if not all(math.isfinite(v) for v in position):
                return False, peer
            slot = position if commanded_only and peer in self.active else slots.get(peer, position)
            if _segment_distance(start[:2], end[:2], position[:2], slot[:2]) < separation:
                return False, peer
        return True, None

    def _asee_leg_clear(self, name, start, end, *, retreat=False):
        """Conservative swept corridor, including peer commands and braking."""
        from uavx.flight.fleet_safety import _segment_distance
        separation = max(22., self.orch.config.safety.min_separation_m)
        now = self.orch.mission_clock.sim_elapsed_s
        vertices = self._asee_vertices
        visits = self._asee_vertex_visits
        # A cycle loser remains stationary until the winner has cleared it.
        yielding_to = self._asee_cycle_yields.get(name)
        if yielding_to:
            winner, origin = yielding_to
            if (math.dist(self._position(name), self._position(winner)) < 32.
                    or math.dist(self._position(winner)[:2], origin[:2]) < 32.):
                return False, winner
            self._asee_cycle_yields.pop(name, None)
        # Record measured exits; never infer an exit from a command.
        for (peer, vertex), visit in list(visits.items()):
            distance = math.dist(self._position(peer)[:2], vertex)
            if not visit[0] and distance < 22.:
                visits[(peer, vertex)] = (True, None)
                self._event('vertex_enter', vehicle=peer, vertex=vertex)
            elif visit[0] and visit[1] is None and distance >= 22.:
                visits[(peer, vertex)] = (True, now)
        # A vertical climb intersects route vertex regions from any route.
        pad = self.identities[name].pad
        climbing = (math.dist(start[:2], pad[:2]) < 1.5 and
                    math.dist(end[:2], pad[:2]) < 1.5 and end[2] > start[2])
        relevant_vertices = (set().union(*vertices.values()) if climbing and vertices
                             else vertices.get(name, ()))
        # Launchers join the shared apron in launch order. Only measured
        # airborne predecessors obstruct the merge, so this cannot create a cycle.
        if (name in self.launching and self.asee_state != 'ROTATING'
                and math.dist(start[:2], (-585., pad[1])) <= 4.
                and math.dist(end[:2], (-575., 31.)) < math.dist(start[:2], (-575., 31.))):
            for peer in self._asee_launch_order[:self._asee_launch_order.index(name)]:
                state = self.orch.drones[peer].state
                if ((getattr(state, 'armed', False) or getattr(state, 'in_air', False))
                        and _segment_distance((-585., pad[1]), (-575., 31.),
                                              self._position(peer)[:2], self._position(peer)[:2]) < 32.):
                    return False, peer
        for vertex in relevant_vertices:
            # A vehicle already inside a vertex may leave directly away from it.
            if (retreat and math.dist(start[:2], vertex) < 22.
                    and sum((start[i] - vertex[i]) * (end[i] - start[i]) for i in range(2)) >= 0.):
                continue
            # Route vertices lie at cruise altitude; a climb below the sphere
            # cannot enter its 22 m region.
            horizontal = _segment_distance(start[:2], end[:2], vertex, vertex)
            if climbing and horizontal < 22.:
                boundary = self.cfg.altitude_m - math.sqrt(22.**2 - horizontal**2)
                if end[2] < boundary:
                    continue
            if horizontal >= 22.:
                continue
            # A peer can occupy this vehicle's vertex even when the point is
            # not one of the peer's own route vertices.
            for peer, drone in self.orch.drones.items():
                if peer == name or not (getattr(drone.state, 'armed', False) or getattr(drone.state, 'in_air', False)):
                    continue
                pos = self._position(peer)
                reservation = self._leg_reservations.get(peer)
                occupied = (math.dist(pos[:2], vertex) < 22. or
                            (reservation is not None and _segment_distance(pos[:2], reservation[1][:2], vertex, vertex) < 22.))
                if occupied and (peer, vertex) not in visits:
                    visits[(peer, vertex)] = (math.dist(pos[:2], vertex) < 22., None)
                elif not occupied and visits.get((peer, vertex)) == (False, None):
                    visits.pop((peer, vertex), None)
            for (peer, point), (_, exited) in list(visits.items()):
                if peer == name or point != vertex:
                    continue
                pstate = self.orch.drones[peer].state if peer in self.orch.drones else None
                if pstate is not None and not (getattr(pstate, 'armed', False) or getattr(pstate, 'in_air', False)):
                    # A landed, disarmed aircraft no longer occupies a route-vertex region (its pad may sit
                    # inside one); its pending relaunch is still covered by the pad/takeoff checks.
                    visits.pop((peer, point), None)
                    continue
                if (exited is None or now - exited < 15. or
                        math.dist(self._position(peer)[:2], vertex) < 32.):
                    key = (name, vertex)
                    if key not in self._asee_vertex_holds:
                        self._event('vertex_hold', vehicle=name, vertex=vertex, peer=peer)
                        self._asee_vertex_holds.add(key)
                    return False, peer
        for peer, drone in self.orch.drones.items():
            if peer == name:
                continue
            state = drone.state
            table = getattr(self, 'pad_reservations', None)
            op = table.granted.get(peer) if table else None
            if not (getattr(state, 'armed', False) or getattr(state, 'in_air', False)
                    or (op is not None and op.kind == 'takeoff')):
                continue
            pos = self._position(peer)
            velocity = getattr(state, 'velocity_ned', None)
            if (not all(math.isfinite(v) for v in pos) or velocity is None or len(velocity) < 2
                    or not all(math.isfinite(v) for v in velocity[:2])):
                return False, peer
            yielding = (peer in self._asee_cycle_yields and self._asee_cycle_yields[peer][0] == name)
            if yielding:
                # The hold must have taken effect before dropping the envelope.
                if (math.hypot(*velocity[:2]) > self.orch.fleet_safety_cfg.hold_speed_max_mps
                        or (peer in self._leg_reservations and math.dist(pos, self._leg_reservations[peer][1]) > 1.)):
                    return False, peer
                delta = tuple(end[i] - start[i] for i in range(3))
                length2 = sum(v*v for v in delta)
                t = max(0., min(1., sum((pos[i]-start[i])*delta[i] for i in range(3)) / length2)) if length2 else 0.
                if math.dist(pos, tuple(start[i] + t*delta[i] for i in range(3))) < separation:
                    return False, peer
                continue
            # Check measured motion and the peer's currently commanded segment.
            brake = tuple(pos[i] + 2. * velocity[i] for i in range(2))
            segments = [(pos[:2], brake)]
            reservation = self._leg_reservations.get(peer)
            head_priority = (self.asee_state == 'ROTATING' and self._asee_queue
                             and name == self._asee_queue[0] and peer in self._asee_queue[1:])
            # A receding peer's future route cannot obstruct the segment behind it.
            # Its measured braking envelope remains an obstacle in every case.
            moving_away = (math.dist(pos[:2], start[:2]) >= separation and
                           sum((pos[i] - start[i]) * velocity[i] for i in range(2)) > 0 and
                           _segment_distance(start[:2], end[:2], pos[:2], brake) >= separation)
            stale = (reservation and _segment_distance(reservation[0][:2], reservation[1][:2], pos[:2], pos[:2]) >= separation
                     and sum((pos[i] - reservation[1][i]) * velocity[i] for i in range(2)) > 0)
            queue_priority = (self.asee_state == 'ROTATING' and name in self._asee_queue and peer in self._asee_queue
                              and self._asee_queue.index(name) < self._asee_queue.index(peer))
            if reservation and (head_priority or queue_priority or moving_away or stale):
                self._event('reservation_reconciled', vehicle=peer, requester=name)
            elif reservation:
                segments.append((pos[:2], reservation[1][:2]))
            def conflicts(a, b):
                horizontal = _segment_distance(start[:2], end[:2], a, b)
                if not climbing or len(velocity) < 3 or not math.isfinite(velocity[2]):
                    return horizontal < separation
                # Bound the full vertical range of the measured braking motion
                # and reservation. This lower bound cannot overstate clearance.
                z_values = [pos[2], pos[2] - 2. * velocity[2]]
                if reservation:
                    z_values.append(reservation[1][2])
                vertical = max(0., min(start[2], end[2]) - max(z_values),
                               min(z_values) - max(start[2], end[2]))
                return math.hypot(horizontal, vertical) < separation
            if any(conflicts(a, b) for a, b in segments):
                return False, peer
        for vertex in vertices.get(name, ()):
            if _segment_distance(start[:2], end[:2], vertex, vertex) < 22.:
                key = (name, vertex)
                if key not in visits:
                    visits[key] = (False, None)
                self._asee_vertex_holds.discard(key)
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
        previous = self._return_displaced_launches.get(name) or self._leg_reservations.get(name)
        while not self.orch._progress_stopped() and not self.finishing:
            if (getattr(self.cfg, 'asee_mode', False) and self.asee_state == 'ROTATING'
                    and name not in self.launched):
                self._deadline_deferred.add(name)
                self._event('launch_deferred', vehicle=name, reason='rotation')
                return False
            if (not self.cfg.concurrent_returns and name in self.launching and self.in_transit is not None
                    and name not in self.returning and name != self.in_transit):
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                deadline = time.monotonic() + self.orch.fleet_safety_cfg.climb_timeout_wall_s
                continue
            margins = (dict(zip(self.active, self._rotation_choice(
                self.orch.mission_clock.sim_elapsed_s).individual_margins_s))
                if (self._initial_launch or self.launching) and self.active else {})
            if (margins and min(margins.values()) <= 0 and not
                    (getattr(self.cfg, 'asee_mode', False) and name in self.launched)):
                self._deadline_deferred.add(name)
                self._event('launch_deferred', vehicle=name, reason='individual_deadline',
                            margins_s=margins)
                return False
            if time.monotonic() >= deadline:
                self._event('leg_refused', vehicle=name, reason='clearance timeout', target=target)
                if self._initial_launch or name in self.launching:
                    self._deadline_deferred.add(name)
                return False
            if (name in self._return_displaced_launches and self.in_transit is None
                    and previous is not None):
                from uavx.coordinates import local_xy_to_gps
                from uavx.flight.command_delivery import Owner
                start = self._position(name)
                destination = previous[1]
                if (self._allowed(destination) and self.orch._commandable(name)[0]
                        and not self.orch._staged_live_guard()
                        and self._leg_clear(name, start, destination)[0]):
                    self._leg_reservations[name] = (start, destination)
                    lat, lon = local_xy_to_gps(*destination[:2])
                    if await self.orch._dispatch(name, 'goto_location', Owner.CLIMB,
                                                 lat, lon, destination[2]):
                        self._return_displaced_launches.pop(name, None)
                        self._event('launch_rejoin_after_return', vehicle=name, target=destination)
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            if (not getattr(self.cfg, "asee_mode", False) and previous is not None
                    and math.dist(self._position(name), previous[1]) > self.cfg.slot_tolerance_m):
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
            if (clear and not getattr(self.cfg, "asee_mode", False) and (self._lane_target == target or target in self._launch_lane_targets.get(name, ())) and not self._side_lane_clear(start, target)):
                clear, peer = False, 'chain polyline'
            if clear and self._allowed(target):
                # The proof and reservation are atomic between cooperative yields.
                self._leg_reservations[name] = (start, target)
                if getattr(self.cfg, 'asee_mode', False):
                    self._asee_wait_for.pop(name, None)
                return True
            if not self._allowed(target):
                self._event('leg_refused', vehicle=name, target=target)
                return False
            self._event('leg_wait', vehicle=name, peer=peer, target=target, margins_s=margins)
            if getattr(self.cfg, "asee_mode", False):
                await self._asee_note_wait(name, peer)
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
        for returning in self.returning | ({self.in_transit} if self.in_transit else set()):
            if returning not in names:
                st = self.orch.drones[returning].state
                if st.armed or st.in_air:
                    names.append(returning)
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

    def _return_pending(self):
        """Serialize replacement takeoffs with ordered and imminent returns."""
        if self.in_transit is not None or self.returning or (self.rotation_task is not None and not self.rotation_task.done()):
            return True
        if any(status == 'RETURNING' for status in getattr(self.orch, 'climb_status', {}).values()):
            return True
        if self.active:
            now = self.orch.mission_clock.sim_elapsed_s
            choice = self._rotation_choice(now)
            deferred = (choice.reason == 'ordered' and self.cfg.opening_sweep_defer_rotation
                        and not self.opening_sweep_done)
            if self.phase == 'INITIAL_DEPLOYMENT':
                choice = self._deployment_choice(now, choice)
                return choice.index is not None
            return ((choice.index is not None and not deferred) or
                    self._execution_slack(now) <= self.cfg.rotation_lead_s)
        return False

    def _launch_return_blocked(self, name, target):
        """Prove takeoff resources before admitting a concurrent replacement."""
        if not self.cfg.concurrent_returns:
            return self._return_pending()
        returning = set(self._return_state) | set(self.returning)
        returning.update(n for n, req in list(self.pad_reservations.granted.items()) +
                         list(self.pad_reservations.waiting.items()) if req.kind == 'landing')
        if self.in_transit is not None:
            returning.add(self.in_transit)
        returning.update(n for n, status in getattr(self.orch, 'climb_status', {}).items()
                         if status == 'RETURNING')
        if not returning:
            return self._return_pending()
        pad = self.identities[name].pad
        if any(n != name and self.pad_reservations.conflicts(pad, self.identities[n].pad)
               for n in returning):
            return True
        now = self.orch.mission_clock.sim_elapsed_s
        if self._execution_slack(now, (name, now, target)) < self.cfg.rotation_lead_s:
            return True
        climb = (*pad[:2], self.orch.altitude_plan.altitude(name))
        west = min(self.geometry.bounds[0] + 30., self.geometry.bounds[1])
        fence = self.orch.config.safety.geofence
        lane_x = max(fence.min_x_m, min(self.geometry.root[0] + 43., west -
                                       (self.orch.config.safety.min_separation_m + 5.)))
        first = (lane_x, pad[1], self.cfg.altitude_m)
        return (not self._allowed(climb) or not self._allowed(first)
                or not self._leg_clear(name, self._position(name), climb)[0]
                or not self._leg_clear(name, climb, first)[0])

    async def _wait_return_admission(self, name, target=None):
        import asyncio
        logged = False
        while (self._return_pending() if target is None else self._launch_return_blocked(name, target)) and not self.finishing and not self.orch._progress_stopped() and not self.failure:
            if self.phase == 'INITIAL_DEPLOYMENT':
                now = self.orch.mission_clock.sim_elapsed_s
                self._deployment_admission_refused(now, self._execution_slack(now, airborne_only=True), None)
            if not logged:
                self._event('launch_waiting_return', vehicle=name, returning=self.in_transit)
                logged = True
            await asyncio.sleep(min(self.orch._tick_s(), .2))

    async def _yield_return_blocker(self, mover, reason, now):
        """Remember every refused corridor and retry all holders after a minute."""
        prefix = mover + '/'
        if reason.startswith(prefix) and ': release corridor clearance' in reason:
            blockers = self._return_blockers.setdefault(mover, {})
            blockers[reason[len(prefix):].split(':', 1)[0]] = reason
            started = self._return_wait_started.setdefault(mover, now)
            reasons = list(blockers.values()) if now - started > 60 else [reason]
            for blocked_reason in reasons:
                await self._yield_return_blocker_one(mover, blocked_reason, now)

    async def _yield_return_blocker_one(self, mover, reason, now):
        """Move a blocking chain member away using guarded leg dispatch."""
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        from uavx.flight.staged_geometry import _point_segment
        started = self._return_wait_started.setdefault(mover, now)
        pct = getattr(self.orch.drones[mover].state, 'battery_percentage', None)
        threshold = getattr(self.orch, 'battery_rth_threshold_pct', 20.0)
        rate = getattr(self.orch, 'battery_burn_rate_pct_per_s', 0.0)
        if (now - started > 90 and isinstance(pct, (int, float)) and math.isfinite(pct)
                and rate > 0 and pct <= threshold + rate * 180 and mover not in self._return_escalated):
            self._return_escalated.add(mover)
            self._event('return_priority_escalated', vehicle=mover)
            for other in set(self.active) | self.launching:
                if other != mover and other not in self.returning and self.orch._commandable(other)[0]:
                    await self.orch._dispatch(other, 'hold', Owner.MISSION)
                    if self._return_yields.pop(other, None) is not None:
                        self._leg_reservations.pop(other, None)
        prefix = mover + '/'
        if not reason.startswith(prefix) or ': release corridor clearance' not in reason:
            return
        peer = reason[len(prefix):].split(':', 1)[0]
        if (peer == mover or peer not in self.orch.drones
                or (peer not in self.active and peer not in self.launching)
                or peer in self.returning or peer == self.in_transit
                or getattr(self.orch, 'climb_status', {}).get(peer) == 'RETURNING'):
            return
        release = self._climb_releases.get(peer)
        if ((release is not None and not release.is_set()) or
                (peer in self._launch_targets and release is None)):
            return  # Never displace an aircraft before its climb is confirmed.
        if peer in self._return_yields:
            return
        # Recovery may still be braking from a previous waypoint.  Hold it
        # first and wait for measured stationary telemetry before the escape.
        if not self.orch._commandable(mover)[0]:
            return
        if not await self.orch._dispatch(mover, 'hold', Owner.MISSION):
            return
        velocity = getattr(self.orch.drones[mover].state, 'velocity_ned', None)
        if (velocity is None or not all(math.isfinite(v) for v in velocity)
                or math.hypot(*velocity) > self.orch.fleet_safety_cfg.hold_speed_max_mps):
            return
        start, a = self._position(peer), self._position(mover)
        pad = self.identities[mover].pad
        dx, dy = pad[0] - a[0], pad[1] - a[1]
        length = math.hypot(dx, dy)
        if not all(math.isfinite(v) for v in (*start, *a, *pad)) or length < 1e-6:
            return
        # Try both lateral exits first, then oblique exits where a nearby
        # holder or the fence blocks the direct perpendicular movement.
        directions = [(0., 1.), (0., -1.)] + [
            (math.cos(angle), math.sin(angle))
            for angle in (math.pi / 4, -math.pi / 4, 3 * math.pi / 4,
                          -3 * math.pi / 4, 0., math.pi)]
        # Also try the actual outward direction from the closest point on
        # the blocked corridor, including the ends of the segment.
        projection = max(0., min(1., ((start[0]-a[0])*dx + (start[1]-a[1])*dy) / length**2))
        ox, oy = start[0] - (a[0] + projection*dx), start[1] - (a[1] + projection*dy)
        norm = math.hypot(ox, oy)
        if norm > 1e-6:
            directions.append(((ox*dx + oy*dy) / (norm*length),
                               (-ox*dy + oy*dx) / (norm*length)))
        for distance, (along, lateral) in ((d, direction) for d in (40., 60., 80.)
                                            for direction in directions):
            target = (start[0] + distance * (along * dx - lateral * dy) / length,
                      start[1] + distance * (along * dy + lateral * dx) / length, start[2])
            if (_point_segment(target[:2], a[:2], pad[:2]) < 30 or not self._allowed(target)
                    or not self._leg_clear(peer, start, target, escape_return=mover)[0]):
                continue
            if not self.orch._commandable(peer)[0] or self.orch._staged_live_guard():
                return
            if not await self.orch._dispatch(peer, 'hold', Owner.MISSION):
                return
            velocity = getattr(self.orch.drones[peer].state, 'velocity_ned', None)
            if (velocity is None or not all(math.isfinite(v) for v in velocity)
                    or math.hypot(*velocity) > self.orch.fleet_safety_cfg.hold_speed_max_mps):
                return
            start = self._position(peer)
            if self.orch._staged_live_guard() or not self._leg_clear(peer, start, target, escape_return=mover)[0]:
                return
            previous = self._leg_reservations.get(peer)
            self._leg_reservations[peer] = (start, target)
            lat, lon = local_xy_to_gps(*target[:2])
            if await self.orch._dispatch(peer, 'goto_location', Owner.CLIMB, lat, lon, target[2]):
                self._return_yields[peer] = target
                if peer in self.launching and previous is not None:
                    self._return_displaced_launches[peer] = previous
                self._event('launch_yield_return', vehicle=peer, returning=mover, target=target)
            else:
                self._leg_reservations.pop(peer, None)
            return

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
        if getattr(self.cfg, "asee_mode", False):
            from uavx.flight.asee_lchain import launch_route, holding_route
            i = self.order.index(name)
            route_index = (self._asee_initial_slot_index(name) if self._initial_launch
                           else i)
            if self._asee_sortie >= 2 and self._initial_launch and self.asee_state != "ROTATING":
                route = holding_route(route_index, 1)
                self._asee_sortie2_paths[name] = route
                self._event('sortie2_holding_launch', vehicle=name, k=route_index,
                            holding_slot=route[-1])
            else:
                route = (holding_route(i, self._asee_side) if self.asee_state == "ROTATING"
                         else launch_route(route_index, self.identities[name].pad[1], target[:2]))
            self._asee_vertices[name] = tuple(set(self._asee_vertices.get(name, ())) | set(route[:-1]))
            destinations.extend((*point, self.cfg.altitude_m) for point in route)
        elif self.in_transit == name and name not in self.active:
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
        if not destinations or destinations[-1] != target:
            destinations.append(target)
        if getattr(self.cfg, "asee_mode", False):
            # Fanout waits at each vertex; bounded legs force frequent rechecks.
            segmented = []
            previous = points[-1].position
            for destination in destinations:
                count = max(1, math.ceil(math.dist(previous, destination) / 40.))
                segmented.extend(tuple(previous[i] + (destination[i] - previous[i]) * k / count
                                       for i in range(3)) for k in range(1, count + 1))
                previous = destination
            legacy_destinations = segmented
            destinations = [(*point[:2], self.cfg.altitude_m) for point in segmented]
        else:
            legacy_destinations = destinations
        previous_legacy = points[-1].position
        for destination, legacy_destination in zip(destinations, legacy_destinations):
            if previous_legacy == legacy_destination:
                continue
            if not self._allowed(destination):
                self._event('launch_refused', vehicle=name, reason='route outside fence')
                return False
            end = points[-1]
            points.append(TimedPoint(end.time_s + max(1.0, math.dist(previous_legacy, legacy_destination) /
                                                      min(5.0, self.cfg.max_speed_mps)), destination))
            previous_legacy = legacy_destination
        trajectory = Trajectory(name, entry.role, entry.trajectory.kind, tuple(points))
        single = ScheduledLaunch(entry.order, entry.role, trajectory, 0.0)
        # An admitted predecessor keeps its takeoff place even while blocked.
        if getattr(self.cfg, 'asee_mode', False) and self._initial_launch:
            import asyncio
            while not self._asee_takeoff_turn(name):
                if self._asee_deadline_stop:
                    self._deadline_deferred.add(name)
                    return False
                if self.orch._progress_stopped() or self.failure or self.orch._staged_live_guard():
                    return False
                await asyncio.sleep(min(self.orch._tick_s(), .2))
        # Check the climb column before releasing takeoff; each subsequent leg
        # is checked again immediately before the fanout executor releases it.
        climb = (*points[0].position[:2], self.orch.altitude_plan.altitude(name))
        takeoff_altitude = None
        if getattr(self.cfg, 'asee_mode', False):
            boundaries = []
            for vertex in set().union(*self._asee_vertices.values()):
                horizontal = math.dist(climb[:2], vertex)
                if horizontal < 22.:
                    boundaries.append(self.cfg.altitude_m - math.sqrt(22.**2 - horizontal**2))
            if boundaries:
                candidate = min(24., min(boundaries) - 1.)
                if candidate >= 10.:
                    takeoff_altitude = candidate
        # Reserve the entire vertical column before starting a staged climb.
        # Reserving only its lower part lets a later launcher claim the pad
        # while its continuation is blocked by the preceding outbound aircraft.
        initial_climb = climb
        while True:
            if not await self._wait_leg_clear(name, initial_climb):
                return False
            if name in self.launching and self._launch_return_blocked(name, target):
                self._leg_reservations.pop(name, None)
                await self._wait_return_admission(name, target)
                continue
            if not await self._acquire_pad(name, 'takeoff'):
                self._leg_reservations.pop(name, None)
                return False
            clear = (name not in self._pad_waited or
                     self._leg_clear(name, self._position(name), initial_climb)[0])
            if clear and (name not in self.launching or not self._launch_return_blocked(name, target)):
                break
            self._release_pad(name)
            self._leg_reservations.pop(name, None)
        if getattr(self.cfg, 'asee_mode', False):
            import asyncio
            if self._asee_takeoff_lock is None:
                self._asee_takeoff_lock = asyncio.Lock()
            async with self._asee_takeoff_lock:
                now = self.orch.mission_clock.sim_elapsed_s
                while now - self._asee_last_takeoff < max(15., self.cfg.launch_spacing_s):
                    await self.orch._hop_safety_tick()
                    if self.orch._progress_stopped() or self.orch._staged_live_guard():
                        self._release_pad(name)
                        self._leg_reservations.pop(name, None)
                        return False
                    await asyncio.sleep(min(self.orch._tick_s(), .2))
                    self.orch.mission_clock.update()
                    now = self.orch.mission_clock.sim_elapsed_s
                if (self.asee_state == 'ROTATING' and name not in self._asee_charged
                        and ('LAUNCH', name) not in self._apron.active):
                    self._release_pad(name)
                    self._leg_reservations.pop(name, None)
                    self._deadline_deferred.add(name)
                    self._event('launch_deferred', vehicle=name, reason='rotation')
                    return False
                if self._asee_recovery_conflict(name) and ('LAUNCH', name) not in self._apron.active:
                    self._event('launch_deferred_for_recovery', vehicle=name)
                    self._asee_deferred_relaunch = name
                    self._release_pad(name)
                    self._leg_reservations.pop(name, None)
                    return False
                if self._asee_deadline_stop and not (self.orch.drones[name].state.armed or self.orch.drones[name].state.in_air):
                    self._deadline_deferred.add(name)
                    self._apron.cancel_unstarted('LAUNCH', name)
                    self._release_pad(name)
                    self._leg_reservations.pop(name, None)
                    return False
                self._asee_last_takeoff = now
                self.starts[name] = now
        else:
            self.starts[name] = self.orch.mission_clock.sim_elapsed_s
        self._event('launch_started', vehicle=name)
        self.launched.add(name)  # a failed launch may still be airborne
        self.orch._fanout_launch_started = True
        try:
            def climbed():
                if asee and name in self._launch_admitted_at:
                    self._asee_launch_holds[name] = max(0., self.orch.mission_clock.sim_elapsed_s - self._launch_admitted_at[name])
                self._event('deployment_state', vehicle=name, state='airborne')
                self._release_pad(name)
                release = self._climb_releases.get(name)
                if release is not None:
                    release.set()

            def clearance_timeout():
                self._deadline_deferred.add(name)
                self._event('launch_deferred', vehicle=name, reason='fanout clearance timeout')

            asee = getattr(self.cfg, 'asee_mode', False)
            takeoff = single
            if asee:
                takeoff = ScheduledLaunch(entry.order, entry.role,
                                          Trajectory(name, entry.role, entry.trajectory.kind, tuple(points[:2])), 0.0)
            ok = await self.orch._fly_fanout_vehicle(name, takeoff, time.monotonic(),
                                                    leg_guard=self._wait_leg_clear, climb_complete=climbed,
                                                    clearance_timeout=clearance_timeout,
                                                    **({'takeoff_altitude': takeoff_altitude} if takeoff_altitude is not None else {}))
            if ok and asee:
                import asyncio
                last = -math.inf
                for destination_index, destination in enumerate(destinations):
                    if self._asee_sortie >= 2 and name in self._asee_sortie2_paths:
                        self._asee_sortie2_paths[name] = (self._position(name)[:2],
                            *(point[:2] for point in destinations[destination_index:]))
                    while math.dist(self._position(name), destination) > 3.:
                        self._apron_observe()
                        if self._asee_deadline_stop and ('LAUNCH', name) not in self._apron.active:
                            from uavx.flight.command_delivery import Owner
                            self._deadline_deferred.add(name)
                            if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                                self.failure = 'CHAIN_COMMAND_FAILED'
                            ok = False
                            break
                        if self.orch._progress_stopped() or self.finishing or self.orch._staged_live_guard():
                            ok = False
                            break
                        self.orch.mission_clock.update()
                        now = self.orch.mission_clock.sim_elapsed_s
                        if now - last >= 1.:
                            last = now
                            await self.orch._hop_safety_tick()
                            await self._asee_move(name, destination, tolerance=3.)
                            if self.failure:
                                ok = False
                                break
                        await asyncio.sleep(min(self.orch._tick_s(), .2))
                    if not ok:
                        break
            elif ok:
                ok = await self.orch._fanout_wait_at(name, target, self.orch.fleet_safety_cfg.climb_timeout_wall_s,
                                                     tolerance_m=self.cfg.slot_tolerance_m)
        finally:
            self._release_pad(name)
            self._leg_reservations.pop(name, None)
            self._launch_lane_targets.pop(name, None)
            self._return_displaced_launches.pop(name, None)
        if ok:
            if name not in self.active:
                self.active.append(name)
                self.active.sort(key=self.order.index)
            if (getattr(self.cfg, 'asee_mode', False) and self.asee_state == 'ROTATING'
                    and name not in self._asee_queue and name not in self._asee_charged):
                self._asee_queue.append(name)
                self._asee_queue[1:] = sorted(self._asee_queue[1:], key=self.order.index)
        if ok and name not in self._asee_aborting and math.dist(self._position(name), target) <= self.cfg.slot_tolerance_m:
            self._asee_in_slot.add(name)
            if self._asee_sortie >= 2:
                self._asee_sortie2_paths.pop(name, None)
            self._event('deployment_state', vehicle=name, state='in_slot')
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
        if root_first and (self.launching or any(
                n not in names and (getattr(d.state, 'armed', False) or getattr(d.state, 'in_air', False))
                for n, d in self.orch.drones.items())):
            self._contraction_blocked = True
            self._event('contraction_stopped', reason='airborne vehicle outside chain')
            return False
        positions = [self._position(n) for n in names]
        if await self._hold_separation():
            return False
        if self.in_transit in names or self.returning.intersection(names):
            return False
        slots = targets if targets is not None else self._active_slots()
        settled = all(math.dist(p, t) <= self.cfg.slot_tolerance_m for p, t in zip(positions, slots))
        sweep_settled = all(math.dist(p, t) <= self.cfg.sweep_advance_tolerance_m
                            for p, t in zip(positions, slots))
        if (advance and (self._formation_complete or not getattr(self.cfg, "asee_mode", False))
                and sweep_settled and self.in_transit is None
                and not self._asee_sweep_interlocked()):
            ymin, ymax = ((-475., 475.) if getattr(self.cfg, "asee_mode", False)
                          else self.geometry.bounds[2:])
            proposed = self.sweep_y + self.direction * min(1.0, max(0.0, dt)) * self.cfg.sweep_speed_mps
            if proposed >= ymax:
                proposed, self.direction = ymax, -1
                if not self.opening_sweep_done:
                    self.opening_sweep_done = True
                    self._event('opening_sweep_complete', sweep_y=proposed)
            elif proposed <= ymin:
                proposed, self.direction = ymin, 1
            self.sweep_y = proposed
            slots = self._active_slots() if getattr(self.cfg, "asee_mode", False) else self._slots(len(names))
        # Root-first dispatch supports re-spacing after a member leaves.
        moves = list(zip(names, positions, slots))
        # Opening a slot for an earlier rejoin shifts later holders outwards.
        # Move the tail first, so a holder does not fly into its successor.
        if self._rejoin_slots is not None and self.in_transit not in names and not self.returning.intersection(names):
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
                # Reserve each dispatched step against all airborne traffic.
                clear, peer = self._leg_clear(name, pos, next_pose, commanded_only=True)
                if not clear:
                    self._event('leg_wait', vehicle=name, peer=peer, target=next_pose)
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
                self._leg_reservations[name] = (pos, next_pose)
                lat, lon = local_xy_to_gps(*next_pose[:2])
                if not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, next_pose[2]):
                    self._leg_reservations.pop(name, None)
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

    def _return_obstacles(self, name):
        """Snapshot live holder envelopes and launch reservations for routing."""
        slots = dict(zip(self.active, self._active_slots())) if self.active else {}
        obstacles = []
        for peer, drone in self.orch.drones.items():
            if peer == name:
                continue
            state = drone.state
            if getattr(state, 'armed', False) or getattr(state, 'in_air', False):
                point = self._position(peer)
                if not all(math.isfinite(v) for v in point):
                    return None
                obstacles.append((point[:2], slots.get(peer, point)[:2]))
            for a, b in self._return_routes.get(peer, ()):
                obstacles.append((a[:2], b[:2]))
            if self.cfg.concurrent_returns and self._return_state.get(peer) == 'LANDING':
                obstacles.append((self._position(peer)[:2], self.identities[peer].pad[:2]))
            reservation = self._leg_reservations.get(peer)
            if reservation is not None:
                obstacles.append((reservation[0][:2], reservation[1][:2]))
            op = self.pad_reservations.granted.get(peer)
            if op is not None and op.kind == 'takeoff':
                obstacles.append((op.pad[:2], op.pad[:2]))
        return obstacles

    def _return_edge_clear(self, name, start, end, obstacles=None):
        from uavx.flight.fleet_safety import _segment_distance
        if obstacles is None:
            obstacles = self._return_obstacles(name)
        if obstacles is None or not all(math.isfinite(v) for v in (*start, *end)):
            return False
        cfg = self.orch.fleet_safety_cfg
        margin = sum(max(0., v) for v in (getattr(cfg, 'tracking_error_m', None),
                     getattr(cfg, 'hold_drift_m', None)) if isinstance(v, (int, float)) and math.isfinite(v))
        if any(_segment_distance(start[:2], end[:2], a, b) < 30. + margin for a, b in obstacles):
            return False
        # Check the whole segment, including the permitted corridor and fence.
        steps = max(1, math.ceil(math.dist(start, end) / 5.))
        return all(self._allowed(tuple(a + (b-a)*i/steps for a, b in zip(start, end)))
                   for i in range(steps + 1))

    def _return_clearance(self):
        cfg = self.orch.fleet_safety_cfg
        return 30.0 + sum(max(0.0, v) for v in
                          (getattr(cfg, 'hold_drift_m', 0), getattr(cfg, 'tracking_error_m', 0))
                          if isinstance(v, (int, float)) and math.isfinite(v))

    def _approach_fixes(self):
        from uavx.flight.staged_geometry import _point_segment
        if self._approach_fixes_cache is None:
            pads = [v.pad for v in self.identities.values()]
            fixes = []
            if pads:
                x = sum(p[0] for p in pads) / len(pads)
                y = sum(p[1] for p in pads) / len(pads)
                clearance = self._return_clearance()
                for degrees in range(-90, 91, 10):
                    angle = math.radians(degrees)
                    point = (x + 80 * math.cos(angle), y + 80 * math.sin(angle), self.cfg.altitude_m)
                    if (self._allowed(point) and all(math.dist(point[:2], f[:2]) >= clearance
                        and all(_point_segment(point[:2], f[:2], p[:2]) >= clearance
                                and _point_segment(f[:2], point[:2], p[:2]) >= clearance for p in pads)
                        for f in fixes)):
                        fixes.append(point)
            self._approach_fixes_cache = tuple(fixes)
            self._event('approach_fixes', fixes=fixes)
        return self._approach_fixes_cache

    def _safe_return_hold(self, name):
        from uavx.flight.staged_geometry import _point_segment
        point = self._position(name)
        if not all(math.isfinite(v) for v in point):
            return False
        return all(_point_segment(point[:2], fix[:2], v.pad[:2]) >= self._return_clearance()
                   for fix in self._approach_fixes() if fix != self._fix_of[name]
                   for v in self.identities.values())

    async def _route_to_fix(self, name):
        import asyncio
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        getattr(self.orch, 'climb_status', {})[name] = 'RETURNING'
        attempt = 0
        while True:
            plan = self._plan_return_route(name, target=self._fix_of[name])
            if plan is not None:
                path, length = plan
                if length <= self._return_distance(name, self._position(name)):
                    self._planned_return_estimates[name] = (length, self._position(name))
                    self._event('return_route_planned', vehicle=name, waypoints=path,
                                length_m=length, approach_fix=path[-1])
                    complete = True
                    self._return_routes[name] = list(zip([self._position(name)] + path[:-1], path))
                    for target in path:
                        start = self._position(name)
                        if (not self._return_edge_clear(name, start, target) or
                                not self._leg_clear(name, start, target)[0] or
                                not self.orch._commandable(name)[0] or self.orch._staged_live_guard() or
                                await self._hold_separation()):
                            complete = False
                            break
                        if not self._return_edge_clear(name, start, target) or not self._leg_clear(name, start, target)[0]:
                            complete = False
                            break
                        self._leg_reservations[name] = (start, target)
                        lat, lon = local_xy_to_gps(*target[:2])
                        self._event('return_route_segment', vehicle=name, **{'from': start, 'to': target})
                        if (not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, target[2]) or
                                not await self.orch._fanout_wait_at(
                                    name, target, self.orch.fleet_safety_cfg.climb_timeout_wall_s,
                                    tolerance_m=self.cfg.slot_tolerance_m,
                                    peers_ok=lambda: self._return_edge_clear(name, self._position(name), target))):
                            complete = False
                            break
                        self._return_routes[name].pop(0)
                    self._return_routes.pop(name, None)
                    self._leg_reservations.pop(name, None)
                    if complete:
                        self._return_state[name] = 'HOLDING'
                        return
            self._return_routes.pop(name, None)
            self._leg_reservations.pop(name, None)
            if self.orch._commandable(name)[0]:
                await self.orch._dispatch(name, 'hold', Owner.MISSION)
            attempt += 1
            self._event('return_route_replan', vehicle=name, attempt=attempt)
            if attempt >= 3 and self._safe_return_hold(name):
                self._return_state[name] = 'HOLDING'
                return
            await self.orch._hop_safety_tick()
            await asyncio.sleep(min(self.orch._tick_s(), .2))

    async def _land_one(self, name):
        self._return_state[name] = 'LANDING'
        self.in_transit = name
        try:
            await self._rotate_one(name, routed=True)
        finally:
            # A failed confirmation retains the reservation and state for recovery.
            if name not in self.active:
                self._fix_of.pop(name, None)
                self._return_state.pop(name, None)
                self.returning = set(self._return_state)
            self.in_transit = None

    async def _service_concurrent_returns(self, now):
        import asyncio
        for name, task in list(self._routing_tasks.items()):
            if task.done():
                await task
                del self._routing_tasks[name]
        if self._landing_task is not None and self._landing_task.done():
            await self._landing_task
            self._landing_task = None
        if self._landing_task is None and not self.failure:
            holding = [n for n, state in self._return_state.items() if state == 'HOLDING']
            if holding:
                entries = {e['vehicle']: e['margin_s'] for e in
                           self._return_slack(now, detail=True, airborne_only=True)['entries']}
                from uavx.flight.fleet_safety import _segment_distance
                name = min(holding, key=lambda n: entries.get(n, math.inf))
                start, pad = self._position(name)[:2], self.identities[name].pad[:2]
                if all(_segment_distance(start, pad, a[:2], b[:2]) >= self._return_clearance()
                       for other, route in self._return_routes.items() if other != name
                       for a, b in route):
                    self._return_state[name] = 'LANDING'
                    self._landing_task = asyncio.create_task(self._land_one(name))

    def _plan_return_route(self, name, start=None, reserved_fixes=(), target=None):
        """Shortest visibility graph route to a clear own-pad approach fix."""
        import heapq
        import time
        deadline = time.monotonic() + .2
        start = tuple(start or self._position(name))
        z = self.cfg.altitude_m
        pad = self.identities[name].pad
        pads = [v.pad for v in self.identities.values()]
        xmin, xmax = min(p[0] for p in pads), max(p[0] for p in pads)
        ymin, ymax = min(p[1] for p in pads), max(p[1] for p in pads)
        obstacles = self._return_obstacles(name)
        if obstacles is None:
            return None
        holders = [self._position(n) for n in self.active if n != name]
        slots = list(self._active_slots()) if self.active else []
        ys = {start[1], pad[1], ymin, ymax, (ymin+ymax)/2}
        ys.update(p[1] for p in slots + holders)
        ordered = sorted(slots + holders, key=lambda p: p[1])
        ys.update((a[1]+b[1])/2 for a, b in zip(ordered, ordered[1:]))
        leg_x = max((p[0] for p in slots), default=-470.)
        points = [start]
        points.extend((x, y, z) for x in (leg_x-60., leg_x-90.) for y in ys)
        # Obstacle perimeter vertices permit paths around relay and column ends.
        margin = sum(max(0., v) for v in (getattr(self.orch.fleet_safety_cfg, 'tracking_error_m', None),
                     getattr(self.orch.fleet_safety_cfg, 'hold_drift_m', None)) if isinstance(v, (int, float)) and math.isfinite(v))
        radius = (30. + margin + 3.) / math.cos(math.pi/8)
        for a, b in obstacles:
            for x, y in (a, b):
                points.extend((x+radius*math.cos(i*math.pi/4), y+radius*math.sin(i*math.pi/4), z) for i in range(8))
        fixes = [(xmax+d, y, z) for d in (40., 50., 60.) for y in (pad[1], ymin-40., ymax+40.)]
        fixes += [(x, y, z) for x in (xmin, xmax, pad[0]) for y in (ymin-40., ymin-55., ymax+40., ymax+55.)]
        if target is not None:
            fixes = [tuple(target)]
        else:
            fixes = [p for p in fixes if all(math.dist(p[:2], f[:2]) >= 30. for f in reserved_fixes)
                     and self._return_edge_clear(name, p, (pad[0], pad[1], z), obstacles)]
        if not fixes:
            return None
        points += fixes
        points = list(dict.fromkeys(p for p in points if self._allowed(p)))
        if start not in points:
            return None
        goals = set(fixes).intersection(points)
        distances, previous, queue = {0: 0.}, {}, [(0., 0)]
        edge_cache = {}
        while queue:
            if time.monotonic() >= deadline:
                return None
            distance, i = heapq.heappop(queue)
            if distance != distances[i]:
                continue
            if points[i] in goals:
                path = []
                while i:
                    path.append(points[i])
                    i = previous[i]
                path.reverse()
                if not path:
                    path = [start]
                return path, distance + math.dist(path[-1], (pad[0], pad[1], 0.))
            for j, point in enumerate(points):
                if time.monotonic() >= deadline:
                    return None
                if i == j:
                    continue
                candidate = distance + math.dist(points[i], point)
                if candidate >= distances.get(j, math.inf):
                    continue
                edge = tuple(sorted((i, j)))
                if edge not in edge_cache:
                    edge_cache[edge] = self._return_edge_clear(name, points[i], point, obstacles)
                if edge_cache[edge]:
                    distances[j], previous[j] = candidate, i
                    heapq.heappush(queue, (candidate, j))
        return None

    def _return_distance(self, name, position):
        straight = math.dist(position, (*self.identities[name].pad, 0.))
        now = self.orch.mission_clock.sim_elapsed_s
        cached = self._route_estimates.get(name)
        if cached is None or now - cached[0] >= 1 or now < cached[0]:
            # A cheap lane detour allowance keeps the tick bounded.  The actual
            # graph length, once known, is retained if it is larger.
            from uavx.flight.fleet_safety import _segment_distance
            obstacles = self._return_obstacles(name)
            pad = self.identities[name].pad
            blocked = obstacles is None or any(
                _segment_distance(position[:2], pad[:2], a, b) < 35. for a, b in obstacles)
            allowance = 180. if blocked else 30.
            length = straight + allowance
            self._route_estimates[name] = (now, length, tuple(position))
        _, length, origin = self._route_estimates[name]
        planned = self._planned_return_estimates.get(name)
        planned_bound = planned[0] + math.dist(position, planned[1]) if planned else 0.
        return max(straight, length + math.dist(position, origin), planned_bound)

    async def _route_return_batch(self, batch):
        import asyncio
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        fixes = []
        for name in batch:
            for attempt in range(3):
                plan = self._plan_return_route(name, reserved_fixes=fixes)
                if plan is None:
                    break
                path, length = plan
                # The cached budget is an upper bound on any route we execute;
                # a longer graph result must use the existing fallback instead.
                if length > self._return_distance(name, self._position(name)):
                    plan = None
                    break
                self._planned_return_estimates[name] = (length, self._position(name))
                self._event('return_route_planned', vehicle=name, waypoints=path, length_m=length, approach_fix=path[-1])
                complete = True
                for target in path:
                    start = self._position(name)
                    if (not self._return_edge_clear(name, start, target) or
                            not self._leg_clear(name, start, target)[0] or
                            not self.orch._commandable(name)[0] or self.orch._staged_live_guard() or
                            await self._hold_separation()):
                        complete = False
                        break
                    self._leg_reservations[name] = (start, target)
                    lat, lon = local_xy_to_gps(*target[:2])
                    self._event('return_route_segment', vehicle=name, **{'from': start, 'to': target})
                    if not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, target[2]):
                        complete = False
                        break
                    if not await self.orch._fanout_wait_at(name, target, self.orch.fleet_safety_cfg.climb_timeout_wall_s,
                                                          tolerance_m=self.cfg.slot_tolerance_m,
                                                          peers_ok=lambda: self._return_edge_clear(name, self._position(name), target)):
                        complete = False
                        break
                self._leg_reservations.pop(name, None)
                if complete:
                    fixes.append(path[-1])
                    break
                if self.orch._commandable(name)[0]:
                    await self.orch._dispatch(name, 'hold', Owner.MISSION)
                self._event('return_route_replan', vehicle=name, attempt=attempt+1)
                await self.orch._hop_safety_tick()
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            else:
                plan = None
            if plan is None:
                self._event('return_route_fallback', vehicle=name)
                return False
        return True

    async def _rotate_one(self, name, batch=None, *, routed=False):
        batch = list(batch or [name])
        started = self.orch.mission_clock.sim_elapsed_s
        self.in_transit = name
        if not routed:
            self.returning = set(batch)
        try:
            # Recovery may use an altitude above the launch layer. Claim the
            # transition before yielding to concurrent takeoff safety ticks.
            for member in batch:
                getattr(self.orch, 'climb_status', {})[member] = 'RETURNING'
            if not routed:
                await self._route_return_batch(batch)
            await self.orch._recover_fanout_search(batch)
            if not await self._confirm(batch):
                self.failure = 'RECOVERY_UNCONFIRMED'
                return
            now = self.orch.mission_clock.sim_elapsed_s
            for member in batch:
                self.active.remove(member)
                getattr(self, 'battery_rotation_requests', set()).discard(member)
                getattr(self.orch, 'climb_status', {})[member] = 'LANDED'
                self._route_estimates.pop(member, None)
                self._planned_return_estimates.pop(member, None)
                self._deadline_deferred.discard(member)
                if member in self._deferred_on_pad:
                    self.launched.discard(member)
                    self._deferred_on_pad.discard(member)
                vehicle = self.campaign[member]
                vehicle.sorties += 1
                vehicle.flown_since_charge_s += max(0.0, now - self.starts.pop(member))
                vehicle.ready_at_sim_s = now + self.campaign_cfg.turnaround_s + self.campaign_cfg.recharge_full_s
                self._apply_measured_full_charge(member, now)
                if self._asee_sortie >= 2:
                    self._asee_sortie2_paths.pop(member, None)
                self._event('landed', vehicle=member, ready_at_sim_s=vehicle.ready_at_sim_s)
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
            for peer in self._return_yields:
                self._leg_reservations.pop(peer, None)
            self._return_yields.clear()
            for member in batch:
                self._return_blockers.pop(member, None)
                self._return_wait_started.pop(member, None)
                self._return_escalated.discard(member)
            if not routed:
                self.returning.clear()
                self.in_transit = None

    def _apply_measured_full_charge(self, name, now):
        """Accept a fresh full battery only after confirmed own-pad recovery."""
        from uavx.flight.ardupilot_async_backend import LINK_FRESH_WALL_S
        drone = self.orch.drones[name]
        state = drone.state
        battery = getattr(state, 'battery_percentage', None)
        age = getattr(drone, 'rx_age_s', lambda _: None)('battery')
        pad = self.identities[name].pad
        tolerance = getattr(getattr(self.orch, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
        if (not state.armed and not state.in_air
                and self.orch._recovery_ground_status(name) == 'ON_PAD'
                and math.hypot(state.local_x_m - pad[0], state.local_y_m - pad[1]) <= tolerance
                and age is not None and math.isfinite(age) and 0 <= age <= LINK_FRESH_WALL_S
                and isinstance(battery, (int, float)) and math.isfinite(battery) and battery >= 99.):
            vehicle = self.campaign[name]
            vehicle.ready_at_sim_s = now
            vehicle.flown_since_charge_s = 0
            return True
        return False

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

    def _launch_capped(self, name, now, slack, extra=None):
        self._deployment_admission_refused(now, slack, extra)
        if now - self._last_launch_capped.get(name, -math.inf) >= 30:
            self._last_launch_capped[name] = now
            self._event('launch_waiting_reservation', vehicle=name, slack_s=slack)
            self._event('return_slack_detail', trigger='launch_capped', vehicle=name, **self._return_slack(now, extra, detail=True))

    async def _fill_parked(self, name, target):
        from uavx.flight.command_delivery import Owner
        try:
            import asyncio
            ok = False
            for attempt in range(4):
                ok = await self._launch_one(name, target)
                if ok or name in self._deadline_deferred:
                    break
                state = self.orch.drones[name].state
                pad = self.identities[name].pad
                tolerance = getattr(getattr(self.orch, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
                grounded = (not state.armed and not state.in_air and state.relative_altitude_m <= .5
                            and math.hypot(state.local_x_m - pad[0], state.local_y_m - pad[1]) <= tolerance)
                if not grounded or attempt == 3:
                    break
                self.launched.discard(name)
                self.starts.pop(name, None)
                self._event('relaunch_retry', vehicle=name, attempt=attempt + 1)
                await asyncio.sleep(min(self.orch._tick_s(), .2) * (attempt + 1))
            if not ok:
                if name not in self._deadline_deferred:
                    state = self.orch.drones[name].state
                    if state.armed or state.in_air or state.relative_altitude_m > .5:
                        await self.orch._dispatch(name, 'hold', Owner.MISSION)
                        if name not in self.active:
                            self.active.append(name)
                            self.active.sort(key=self.order.index)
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
            self._launch_admitted_at.pop(name, None)
            self._climb_releases.pop(name, None)
            ordered = sorted(self.active + list(self.launching), key=self.order.index)
            self._rejoin_slots = dict(zip(ordered, self._slots(len(ordered)))) if self.launching else None

    def _apron_observe(self):
        for n in self.order:
            state = self.orch.drones[n].state
            for op, resource in self._apron.observe(
                    n, self._position(n), landed=not state.in_air and state.relative_altitude_m <= .5,
                    disarmed=not state.armed):
                self._event('apron_release', op=op, vehicle=n, resource=resource)

    def _asee_approach_route(self, name):
        """Return the measured position and remaining L-route waypoints to the mouth."""
        from uavx.flight.asee_lchain import mouth_point
        pos = self._position(name)
        if name in self._apron.recovery_priority and self._asee_on_pad_column(name):
            return (pos, (*self.identities[name].pad[:2], pos[2]))
        mouth = mouth_point(self.identities[name].pad[1])
        vertices = [(-615., 0.), (-470., 0.), (-470., self.sweep_y),
                    (470., self.sweep_y), (470., 475.)]
        best = None
        for i, (a, b) in enumerate(zip(vertices, vertices[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            if not length2:
                continue
            t = max(0., min(1., ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / length2))
            projection = (a[0] + t * dx, a[1] + t * dy)
            candidate = (math.dist(pos[:2], projection), i)
            if best is None or candidate < best:
                best = candidate
        # Aircraft away from the L (e.g. holding lanes) use their direct leg.
        corners = []
        if best is not None and best[0] <= 25.:
            corners = [vertices[j] for j in range(best[1], 0, -1)]
            while corners and math.dist(pos[:2], corners[0]) <= 2.5:
                corners.pop(0)
        route = [pos]
        for xy in [*corners, mouth]:
            start = route[-1]
            if start[0] > -509.5 and xy[0] < -510.:
                fraction = (-510. - start[0]) / (xy[0] - start[0])
                route.append((-510., start[1] + fraction * (xy[1] - start[1]), self.cfg.altitude_m))
            route.append((*xy, 10. if xy[0] < -510. else self.cfg.altitude_m))
        return tuple(route)

    def _apron_update_approaches(self):
        # Same peer set as the 26 m land gate: landed, disarmed aircraft on their pads are not
        # traffic (rf4_9de34d3: UAV10's final-recovery landing waited 120 s on UAV2, which had
        # landed at 844 s, and the run failed closed with RECOVERY_INFEASIBLE).
        def _flying(n):
            st = self.orch.drones[n].state
            return getattr(st, 'in_air', False) or getattr(st, 'armed', False)
        positions = {n: self._position(n) for n in self.orch.drones if _flying(n)}
        corridors = {}
        for op, n in self._apron.pending:
            if op == 'LANDING':
                corridors[n] = self._asee_approach_route(n)
        self._apron.update_approaches(corridors, positions,
                                      {n: seg for n, seg in self._leg_reservations.items() if n in positions})

    def _apron_request(self, op, name, now, deadline=math.inf):
        self._apron_observe()
        key = (op, name)
        already = key in self._apron.active
        req = self._apron.request(op, name, now, deadline, self.order.index(name))
        if op == 'LANDING' and getattr(self.cfg, 'asee_mode', False):
            self._apron_update_approaches()
        admitted, blocker = self._apron.admit(op, name)
        if admitted and not already:
            self._event('apron_admit', op=op, vehicle=name, resources=list(self._apron.resources(req)))
            if op == 'LANDING' and getattr(self.cfg, 'asee_mode', False):
                self._asee_landing_deadlines[name] = (now, now + (120. if self._asee_final else min(120., max(0., self._asee_battery(name, now) - 300.))))
        elif not admitted and now - self._apron_wait_events.get(key, -math.inf) >= 5.:
            self._apron_wait_events[key] = now
            self._event('apron_wait', op=op, vehicle=name, blocker=blocker)
        for expired, waited in (() if self._asee_final else self._apron.expired(now)):
            blocker = next((r.vehicle for r in self._apron.active.values()), blocker)
            self._event('RECOVERY_INFEASIBLE', vehicle=expired.vehicle, waited_s=waited, blocker=blocker)
            self.failure = 'RECOVERY_INFEASIBLE'
        return admitted and not self.failure

    def _asee_takeoff_turn(self, name):
        earlier = self._asee_launch_order[:self._asee_launch_order.index(name)]
        return not any(n in self._asee_initial_pending and n not in self.launched for n in earlier)

    def _asee_recovery_conflict(self, name):
        if self.asee_state != 'ROTATING':
            return False
        # Defer only to an admitted or queued LANDING transaction near this pad. The old test deferred
        # to every queued airborne aircraft, and all 14 spread pads are within 26 m of each other, so a
        # recharged aircraft could never relaunch during ROTATING (rf4 trial after cad5794: UAV5 landed at
        # 643 s, then launch_deferred_for_recovery until 901 s). The apron supervisor still admits LAUNCH
        # atomically (pads 25 m, climb column, merge leg, lane exit), so no gate is weakened.
        pad = self.identities[name].pad
        return any(op == 'LANDING' and n != name and math.dist(pad[:2], self.identities[n].pad[:2]) < 26.
                   for op, n in self._apron.active)

    def _launch_window_available(self, name):
        pending = [n for n, release in self._climb_releases.items() if not release.is_set()]
        if getattr(self.cfg, 'asee_mode', False):
            if self.orch.mission_clock.sim_elapsed_s - self._asee_last_launch < max(15., self.cfg.launch_spacing_s):
                return False
            if len(pending) >= max(2, self.cfg.max_concurrent_launches):
                return False
            pad = self.identities[name].pad
            pad3 = (*pad[:2], pad[2] if len(pad) > 2 else 0.)
            clear = all(n == name or math.dist(pad3, self._position(n)) >= 25.
                        for n in pending)
            if not clear or (self.asee_state == 'ROTATING' and name not in self._asee_charged):
                return False
            return self._apron_request('LAUNCH', name, self.orch.mission_clock.sim_elapsed_s)
        if len(pending) >= self.cfg.max_concurrent_launches:
            return False
        if self.cfg.max_concurrent_launches == 1:
            return True
        pad = self.identities[name].pad
        table = self.pad_reservations
        if any(n != name and table.conflicts(pad, req.pad)
               for n, req in list(table.granted.items()) + list(table.waiting.items())):
            return False
        return not any(n != name and table.conflicts(pad, self.identities[n].pad) for n in pending)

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
            if self._launch_return_blocked(name, slots[name]):
                await self._wait_return_admission(name, slots[name])
                continue
            if not self._launch_window_available(name):
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            ordered = sorted(self.active + list(self.launching) + [name], key=self.order.index)
            slots = dict(zip(ordered, self._slots(len(ordered))))
            slack = self._execution_slack(now, (name, now, slots[name]))
            if slack < self.cfg.rotation_lead_s:
                self._apron.cancel_unstarted('LAUNCH', name)
                self._launch_capped(name, now, slack, (name, now, slots[name]))
                await asyncio.sleep(min(self.orch._tick_s(), .2))
                continue
            self._admission_refused_since = None
            self.launching.add(name)
            self._rejoin_slots = slots
            self._launch_targets[name] = slots[name]
            self._launch_admitted_at[name] = now
            release = self._climb_releases[name] = asyncio.Event()
            self._event('launch_queued', vehicle=name)
            self._event('deployment_state', vehicle=name, state='admitted')
            task = asyncio.create_task(self._fill_parked(name, slots[name]))
            self._launch_tasks.add(task)
            def finished(completed):
                self._launch_tasks.discard(completed)
                if not completed.cancelled() and completed.exception() is not None:
                    self.failure = 'CHAIN_RELAUNCH_FAILED'
                    self._event('launch_error', error=repr(completed.exception()))
            task.add_done_callback(finished)
            if self.cfg.max_concurrent_launches == 1:
                waiter = asyncio.create_task(release.wait())
                try:
                    await asyncio.wait((task, waiter), return_when=asyncio.FIRST_COMPLETED)
                finally:
                    waiter.cancel()
                    await asyncio.gather(waiter, return_exceptions=True)
            else:
                await asyncio.sleep(0)

    def _verification_gate(self, name, target_xy, altitude):
        """Prove the straight leg against live chain neighbors and traffic."""
        if name not in self.active or self.in_transit is not None or self.returning:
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
        recovery = [self._return_distance(n, self._position(n)) / speed + 60.0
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
        if (self.cfg.concurrent_returns or self.cfg.return_feasibility_model == 'resource_parallel'):
            ordered_choice = choice
            schedule = self._return_slack(now, detail=True, airborne_only=True)
            entries = {e['vehicle']: e for e in schedule['entries']}
            # Keep diagnostics JSON-serializable even when an active entry is
            # temporarily on the ground and therefore outside this schedule.
            margins = tuple(entries[n]['margin_s'] if n in entries else 1e300
                            for n in self.active)
            eligible = [(e['entry_slack_s'], self.active.index(n))
                        for n, e in entries.items() if n in self.active
                        and (not self.cfg.concurrent_returns or n not in self._return_state)]
            due = [(m, i) for i, m in enumerate(margins) if m <= 0
                   and (not self.cfg.concurrent_returns or self.active[i] not in self._return_state)]
            if due:
                choice = RotationChoice(min(due)[1], 'individual_deadline',
                                        schedule['slack_s'], margins)
            elif eligible and min(eligible)[0] <= self.cfg.rotation_lead_s:
                choice = RotationChoice(min(eligible)[1], 'staggered_return',
                                        schedule['slack_s'], margins)
            elif (ordered_choice.reason == 'ordered' and ordered_choice.index is not None
                  and self.active[ordered_choice.index] in entries
                  and (not self.cfg.concurrent_returns or self.active[ordered_choice.index] not in self._return_state)):
                # Preserve the existing earlier return trigger while execution
                # remains serial. It provides a needed deadlock allowance.
                choice = RotationChoice(ordered_choice.index, 'ordered',
                                        schedule['slack_s'], margins)
            else:
                choice = RotationChoice(None, 'wait', schedule['slack_s'], margins)
        requests = getattr(self, 'battery_rotation_requests', set())
        forced = [i for i, name in enumerate(self.active)
                  if name in requests and (not self.cfg.concurrent_returns or name not in self._return_state) and
                  ((not self.cfg.concurrent_returns and self.cfg.return_feasibility_model != 'resource_parallel') or name in entries)]
        if forced:
            margins = list(choice.individual_margins_s)
            for i in forced:
                margins[i] = min(0.0, margins[i])
            index = min(forced, key=lambda i: margins[i])
            return RotationChoice(index, 'individual_deadline', choice.worst_margin_s, tuple(margins))
        return choice

    def _return_slack(self, now, extra=None, detail=False, *, airborne_only=False):
        """Score all aircraft at one due_time.

        Active aircraft use their current measured position; launches use their
        target slot and the admission time until their new takeoff starts.
        Parked and recharging aircraft are excluded unless explicitly proposed.
        """
        speed = min(5.0, self.cfg.max_speed_mps)
        battery = self.orch.config.safety.battery
        reserve = max(.25, self.orch.search_sweep.endurance_reserve_fraction)
        critical = max(.20, battery.critical_rth_percent / 100)
        transit = math.dist(self._position(extra[0]), extra[2]) / speed if extra else 0.0
        if extra and (self.cfg.concurrent_returns or self.cfg.return_feasibility_model == 'resource_parallel'):
            # Include a conservative 1 m/s climb in the admission horizon.
            transit += max(0.0, extra[2][2] - self._position(extra[0])[2])
        due_time = now + transit
        def airborne(name):
            state = self.orch.drones[name].state
            return bool(getattr(state, 'in_air', False) or
                        (getattr(state, 'armed', False) and
                         getattr(state, 'relative_altitude_m', 0.) > .5))

        raw = [(n, self.starts[n], self._position(n)) for n in self.active
               if not airborne_only or airborne(n)]
        raw.extend((n, (self.starts[n] if n in self.starts and
                        self.starts[n] >= self._launch_admitted_at.get(n, now)
                        else self._launch_admitted_at.get(n, now)),
                    self._position(n) if airborne_only else slot)
                   for n, slot in self._launch_targets.items()
                   if n not in self.active and (not airborne_only or airborne(n)))
        if extra is not None and extra[0] not in {e[0] for e in raw}:
            raw.append(extra)
        entries = []
        for name, start, position in raw:
            pad = self.identities[name].pad
            distance = self._return_distance(name, position)
            estimate = distance / speed + 60.0
            age = max(0.0, due_time - start)
            deadline = recovery_deadline(battery.uav_max_flight_time_s, estimate, reserve,
                                         critical, self.cfg.recovery_inflation)
            entries.append(dict(vehicle=name, start_s=start, age_at_due=age, position=position,
                                pad=pad, distance_m=distance, estimate_s=estimate,
                                deadline_s=deadline, margin_s=deadline-age,
                                transit_s=distance / speed * self.cfg.recovery_inflation,
                                return_duration_s=estimate*self.cfg.recovery_inflation))
        model = 'resource_parallel' if self.cfg.concurrent_returns else self.cfg.return_feasibility_model
        if model == 'serial_legacy':
            slack = return_queue_slack([e['margin_s'] for e in entries],
                                       [e['return_duration_s'] for e in entries], capacity=1)
            scheduled, finish = [], 0.0
            for e in sorted(entries, key=lambda e: e['margin_s']):
                start = finish
                finish += e['return_duration_s']
                e.update(wave_index=len(scheduled), lane_index=0, wait_before_start_s=start,
                         finish_s=finish, entry_slack_s=e['margin_s']-finish)
                scheduled.append(e)
            capacity = 1
        elif model == 'resource_parallel':
            capacity = min(getattr(self.orch.fleet_safety_cfg, 'max_concurrent_descents', 1),
                           self.pad_reservations.max_parallel(e['pad'] for e in entries)) if entries else 0
            if self.cfg.concurrent_returns and entries:
                capacity = 1
            scheduled = recovery_resource_schedule(entries, self.pad_reservations.conflicts, capacity,
                                                   self.cfg.recovery_inflation * 60.0,
                                                   return_capacity=(max(1, len(self._approach_fixes()))
                                                                    if self.cfg.concurrent_returns else None)) if entries else []
            slack = min((e['entry_slack_s'] for e in scheduled), default=math.inf)
            if self.cfg.concurrent_returns and entries and not self._approach_fixes():
                slack = -1e300
        else:
            capacity = self.cfg.max_parallel_returns
            scheduled = recovery_wave_schedule(entries, self.pad_reservations.conflicts, capacity)
            slack = min((e['entry_slack_s'] for e in scheduled), default=math.inf)
        if not detail:
            return slack
        groups = ([[e['vehicle'] for e in scheduled if e['wave_index'] == i]
                   for i in range(max((e['wave_index'] for e in scheduled), default=-1) + 1)]
                  if model != 'resource_parallel' else [])
        return dict(model=model, now=now, due_time=due_time, transit_s=transit, speed=speed,
                    endurance=battery.uav_max_flight_time_s, reserve=reserve, critical=critical,
                    inflation=self.cfg.recovery_inflation, capacity=capacity, landing_groups=groups,
                    rotation_lead_s=self.cfg.rotation_lead_s, entries=scheduled, slack_s=slack)

    def _execution_slack(self, now, extra=None, *, airborne_only=False):
        """Bound admission by the currently serial return implementation.

        The resource model is diagnostic until guarded parallel transit and
        serialized landing admission are both implemented.
        """
        if self.cfg.return_feasibility_model != 'resource_parallel' or self.cfg.concurrent_returns:
            return self._return_slack(now, extra, airborne_only=airborne_only)
        detail = self._return_slack(now, extra, detail=True, airborne_only=airborne_only)
        serial = recovery_wave_schedule(detail['entries'], self.pad_reservations.conflicts, 1)
        return min(detail['slack_s'], min((e['entry_slack_s'] for e in serial), default=math.inf))

    def _set_phase(self, phase):
        if self.phase != phase:
            self.phase = phase
            self._event('phase', phase=phase)

    def _real_schedule(self, now, extra=None):
        detail = self._return_slack(now, extra, detail=True, airborne_only=extra is None)
        if not self.cfg.concurrent_returns:
            detail['entries'] = recovery_wave_schedule(detail['entries'], self.pad_reservations.conflicts, 1)
            detail['slack_s'] = min((e['entry_slack_s'] for e in detail['entries']), default=math.inf)
            detail['model'] = 'serial'
        else:
            detail['model'] = 'resource'
        return detail

    def _protected_reserve(self):
        return max(20.0, self.orch.config.safety.battery.critical_rth_percent,
                   100.0 * self.orch.search_sweep.endurance_reserve_fraction, 25.0)

    def _deployment_choice(self, now, choice):
        schedule = self._real_schedule(now)
        entries = {e['vehicle']: e for e in schedule['entries']}
        requests = getattr(self, 'battery_rotation_requests', set())
        candidates = []
        for i, name in enumerate(self.active):
            if name not in entries or (self.cfg.concurrent_returns and name in self._return_state):
                continue
            e = entries[name]
            battery = getattr(self.orch.drones[name].state, 'battery_percentage', None)
            wait = e.get('wait_before_start_s', e.get('hover_wait_s', 0.0))
            if e['margin_s'] <= 0:
                trigger, priority = 'individual_deadline', 0
            elif name in requests:
                trigger, priority = 'battery_request', 1
            elif battery is not None and math.isfinite(battery) and battery <= self._protected_reserve():
                trigger, priority = 'battery_reserve', 2
            elif (e['entry_slack_s'] <= self.cfg.rotation_lead_s and
                  e['margin_s'] <= wait + e['return_duration_s'] + self.cfg.rotation_lead_s):
                trigger, priority = 'recovery_queue_mandatory', 3
            else:
                continue
            candidates.append((priority, e['margin_s'], i, trigger))
        if candidates:
            _, _, index, trigger = min(candidates)
            return RotationChoice(index, trigger, choice.worst_margin_s, choice.individual_margins_s)
        return RotationChoice(None, 'wait', choice.worst_margin_s, choice.individual_margins_s)

    def _early_return(self, name, trigger, now):
        if name in getattr(self, 'battery_rotation_requests', set()):
            trigger = 'battery_request'
        schedule = self._real_schedule(now)
        e = next((e for e in schedule['entries'] if e['vehicle'] == name), None)
        if e is None:
            return
        duration = e['return_duration_s']
        self._event('early_return', vehicle=name, phase=self.phase, trigger=trigger,
                    classification=('mandatory' if trigger in ('individual_deadline', 'battery_request',
                                    'battery_reserve', 'recovery_queue_mandatory') else 'discretionary'),
                    battery_pct=getattr(self.orch.drones[name].state, 'battery_percentage', None),
                    sortie_elapsed_s=now-self.starts[name], est_recovery_s=duration,
                    est_recovery_energy_pct=duration/schedule['endurance']*100,
                    protected_reserve_pct=self._protected_reserve(),
                    recovery_queue_delay_s=e.get('wait_before_start_s', e.get('hover_wait_s', 0.0)),
                    recovery_slack_s=e['entry_slack_s'], margin_s=e['margin_s'], model=schedule['model'])

    def _deployment_admission_refused(self, now, slack, extra):
        if self.phase != 'INITIAL_DEPLOYMENT':
            return
        if self._admission_refused_since is None:
            self._admission_refused_since = now
        airborne = self._real_schedule(now)
        if now - self._admission_refused_since <= 120 and airborne['slack_s'] > self.cfg.rotation_lead_s:
            return
        proposed = self._real_schedule(now, extra) if extra else airborne
        entries = proposed['entries']
        sustainable = sum(e['entry_slack_s'] >= self.cfg.rotation_lead_s for e in entries)
        limiting = 'descent_slots' if self.cfg.concurrent_returns else 'serial_return_execution'
        self._event('FORMATION_INFEASIBLE', limiting_constraint=limiting,
                    airborne_n=len(airborne['entries']), target_n=len(self.order),
                    max_sustainable_n=sustainable, slack_s=slack,
                    details={'model': proposed['model'], 'entries': entries,
                             'refused_for_s': now-self._admission_refused_since})
        self._set_phase('STEADY')

    def _check_formation_complete(self):
        if (not self._formation_complete and not self.returning and self.in_transit is None
                and self.order and len(self.active) == len(self._asee_partial_order or self.order)
                and (not getattr(self.cfg, 'asee_mode', False) or
                     all(getattr(self.orch.drones[n].state, 'in_air', False) for n in (self._asee_partial_order or self.order)))
                and all(math.dist(self._position(n), slot) <= self.cfg.slot_tolerance_m
                        for n, slot in zip(self.active, self._active_slots()))):
            if self._asee_sweep_interlocked():
                return
            self._formation_complete = True
            if (getattr(self.cfg, 'asee_mode', False) and self._asee_sortie == 1
                    and self._asee_sortie_started is not None
                    and self._asee_first_formation_duration is None):
                self._asee_first_formation_duration = max(0., self.orch.mission_clock.sim_elapsed_s - self._asee_sortie_started)
            if self._asee_capped_slotting:
                self._asee_assembly_verified = True
            self._event('formation_complete')
            if getattr(self.cfg, 'asee_mode', False):
                self._asee_origin = math.ceil(self.orch.mission_clock.sim_elapsed_s)
                self._event('assembled')
                self._asee_sweep_tick = self.orch.mission_clock.sim_elapsed_s
                if self.asee_state != 'ROTATING' and not self._asee_sweep_interlocked():
                    self._asee_set_state('OPENING_SWEEP')
            self._set_phase('STEADY')

    def _asee_set_state(self, state):
        self.asee_state = state
        self._event('asee_state', state=state)

    def _asee_battery(self, name, now):
        state = self.orch.drones[name].state
        percent = getattr(state, 'battery_percentage', None)
        endurance = self.orch.config.safety.battery.uav_max_flight_time_s
        measured = endurance * percent / 100. if isinstance(percent, (int, float)) and math.isfinite(percent) else math.inf
        elapsed = endurance - max(0., now - self.starts.get(name, now))
        return min(measured, elapsed)

    def _asee_reserve_ok(self, now):
        for name in self.launched:
            state = self.orch.drones[name].state
            if getattr(state, 'in_air', False) or getattr(state, 'armed', False):
                needed = self._return_distance(name, self._position(name)) / min(5., self.cfg.max_speed_mps) + 40.
                if self._asee_battery(name, now) - 300. < needed:
                    return False
        return True

    def _asee_connected_set(self, excluded):
        # Match the range-based GCS graph in _record_l_chain_evidence.
        g = self.orch.config.gcs
        root = (g.local_x_m, g.local_y_m, g.local_z_m)
        positions = {n: self._position(n) for n, d in self.orch.drones.items()
                     if n != excluded and (getattr(d.state, 'in_air', False) or getattr(d.state, 'armed', False))}
        if any(not all(math.isfinite(v) for v in p) for p in positions.values()):
            return set()
        reached = {n for n, p in positions.items() if math.dist(p, root) <= g.comm_range_m}
        pending = list(reached)
        limit = min(self.cfg.link_target_m, self.orch.config.comms.max_range_m)
        while pending:
            p = positions[pending.pop()]
            for n, q in positions.items():
                # 1e-6 m numerical tolerance only: slots are exactly 95.0 m = link_target_m apart and
                # e.g. 326.65-231.65 = 95.00000000000003 failed the comms gate (rf4 trial after cad5794).
                if n not in reached and math.dist(p, q) <= limit + 1e-6:
                    reached.add(n)
                    pending.append(n)
        return reached

    def _asee_connected_without(self, excluded):
        airborne = {n for n, d in self.orch.drones.items() if n != excluded and
                    (getattr(d.state, 'in_air', False) or getattr(d.state, 'armed', False))}
        return self._asee_connected_set(excluded) == airborne

    def _asee_sweep_slots(self, y):
        """Airborne chain slots, compacted around the aircraft being recovered."""
        from uavx.flight.asee_lchain import l_slots
        head = (self._asee_queue[0] if self.asee_state == 'ROTATING'
                and self._asee_queue else None)
        chain = [n for n in (self._asee_partial_order or self.order) if n not in self._asee_charged] + list(self._asee_charged)
        chain = [n for n in chain if n != head and n in self.active
                 and getattr(self.orch.drones[n].state, 'in_air', False)]
        slots = l_slots(y)
        return {n: (*slots[i], self.cfg.altitude_m) for i, n in enumerate(chain)}

    def _asee_advance_sweep(self, now):
        """Advance only from tracked slots and a connected predicted fleet."""
        if not self._formation_complete or self._asee_final or self._asee_deadline_stop or self._asee_sweep_interlocked():
            return
        previous = self._asee_sweep_tick
        self._asee_sweep_tick = now
        dt = max(0., now - previous) if previous is not None else 0.
        current = self._asee_sweep_slots(self.sweep_y)
        candidate = (max(self._asee_sortie2_frontier, self.sweep_y - 3.1 * dt)
                     if self._asee_sortie >= 2 else min(475., self.sweep_y + 3.1 * dt))
        future = self._asee_sweep_slots(candidate)
        reason = None
        # Tracking = cross-track error to the current L polyline (<10 m) for chain aircraft that are
        # on the L. Along-track error is expected while the snake compacts during a rotation, and
        # recharged aircraft holding beside the apron are not yet on the L; both held the sweep in
        # rf4_5ccfc0c (sweep_y stuck at -441.5 from 674 s). The predicted-fleet comms gate below is
        # unchanged and still blocks any advance that would break connectivity.
        from uavx.flight.fleet_safety import _segment_distance
        verts = [(-615., 0.), (-470., 0.), (-470., self.sweep_y), (470., self.sweep_y), (470., 475.)]
        def cross(pos):
            return min(_segment_distance(pos[:2], pos[:2], a, b) for a, b in zip(verts, verts[1:]))
        tracked = {n: p for n, p in current.items() if n not in self._asee_charged}
        if not current or any(not all(math.isfinite(v) for v in self._position(n)) or
                              cross(self._position(n)) >= 10. for n in tracked):
            reason = 'tracking'
        elif self._asee_sortie >= 2 and any(
                math.dist(self._position(n), target) > 3. for n, target in tracked.items()):
            reason = 'tracking'
        elif any(not self._allowed(p) for p in future.values()):
            reason = 'target'
        else:
            positions = {n: future.get(n, self._position(n)) for n, d in self.orch.drones.items()
                         if getattr(d.state, 'in_air', False) or getattr(d.state, 'armed', False)}
            g = self.orch.config.gcs
            root = (g.local_x_m, g.local_y_m, g.local_z_m)
            limit = min(self.cfg.link_target_m, self.orch.config.comms.max_range_m)
            reached = {n for n, p in positions.items() if all(math.isfinite(v) for v in p)
                       and math.dist(p, root) <= g.comm_range_m}
            pending = list(reached)
            while pending:
                p = positions[pending.pop()]
                for n, q in positions.items():
                    if n not in reached and all(math.isfinite(v) for v in q) and math.dist(p, q) <= limit + 1e-6:
                        reached.add(n)
                        pending.append(n)
            if len(reached) != len(positions) or not self._asee_connected_without(None):
                reason = 'comms'
        if reason is None:
            self.sweep_y = candidate
        if now - self._asee_sweep_log >= 10.:
            self._asee_sweep_log = now
            self._event('sweep_progress', sweep_y=self.sweep_y, held_reason=reason)

    def _asee_deployment_proxy(self, names, now, candidate=None):
        """Estimate the deadline sweep window with the admitted fleet in compact slots."""
        from uavx.flight.asee_feasibility import route, path_len
        from uavx.flight.asee_lchain import l_slots, mouth_point, launch_route
        if not names:
            return 0., 0.
        names = sorted(names, key=(self._asee_initial_slot_index if self._asee_capped_slotting
                                   else self.order.index))
        slots = l_slots(self.sweep_y)
        speed = min(5., self.cfg.max_speed_mps)
        entries, formation = [], -math.inf
        holds = self._asee_launch_holds
        expected_hold = max(40., sum(holds.values()) / len(holds)) if holds else 40.
        for i, name in enumerate(names):
            admitted = now if name == candidate else self._launch_admitted_at[name]
            original = (self._asee_initial_slot_index(name) if self._asee_capped_slotting
                        else self.order.index(name))
            hold = holds.get(name, expected_hold)
            launch_path = (launch_route(original, self.identities[name].pad[1], slots[original])
                           if self._asee_capped_slotting else route(original, self.identities[name].pad[:2]))
            formation = max(formation, admitted + hold + self.cfg.recovery_inflation *
                            (path_len(launch_path) + 95. * max(0, original - i)) / speed)
            mouth = mouth_point(self.identities[name].pad[1])
            distance = max(0., self._asee_arc(slots[i]) - self._asee_arc(mouth))
            distance += math.dist(mouth, self.identities[name].pad[:2])
            start = max(self.starts.get(name, admitted), admitted)
            entries.append(dict(vehicle=name, start_s=start, transit_s=distance / speed))
        battery = self.orch.config.safety.battery
        predictions, _ = predict_ordered_recovery(entries, now, endurance=battery.uav_max_flight_time_s,
            reserve=max(.25, self.orch.search_sweep.endurance_reserve_fraction),
            critical=max(.20, battery.critical_rth_percent / 100), inflation=self.cfg.recovery_inflation)
        trigger = now + min(e['slack'] for e in predictions) - ASEE_TRIGGER_LEAD_S
        window = trigger - formation
        return window, len(names) * window

    def _asee_coverage_admit(self, name, now):
        if self._asee_deployment_capped:
            return False
        admitted = list(self._asee_initial_admitted)
        window, proxy = self._asee_deployment_proxy(admitted, now)
        next_window, next_proxy = self._asee_deployment_proxy(admitted + [name], now, name)
        # Fleet floor from the joint model (fleet_size_result.json: optimum ~7 under the
        # strict gate). The hard deadline admission check still applies to every launch.
        if next_proxy <= proxy and len(admitted) >= (ASEE_MIN_FLEET if getattr(self.cfg, "asee_fleet_size", 8) == 8 else self.cfg.asee_fleet_size):
            self._asee_deployment_capped = True
            self._event('deployment_capped', n=len(admitted), W=window, proxy=proxy)
            return False
        return True

    def _asee_assign_partial_slots(self):
        # Launch workers have finished, so physical arc order is stable.
        self._asee_partial_order = sorted(self.active, key=lambda n: (self._asee_arc(self._position(n)), self.order.index(n)))
        self.active.sort(key=self._asee_partial_order.index)

    async def _asee_compact_partial(self):
        from uavx.flight.asee_lchain import l_slots
        if not self._asee_partial_order:
            return
        head = self._asee_partial_order[0]
        pos = self._position(head)
        target = l_slots(self.sweep_y)[0]
        current, desired = self._asee_arc(pos), self._asee_arc(target)
        if current > desired + .05:
            vertices = [(-470., 0.), (-470., self.sweep_y), (470., self.sweep_y)]
            corners = [(self._asee_arc(v), v) for v in vertices
                       if desired < self._asee_arc(v) < current - .05]
            xy = max(corners)[1] if corners else target
            await self._asee_move(head, (*xy, self.cfg.altitude_m), tolerance=.05)
        await self._asee_advance_followers(head, retain_head=True)

    def _asee_deadline_prediction(self, now, extra=None):
        from uavx.flight.asee_lchain import l_slots, mouth_point
        speed = min(5., self.cfg.max_speed_mps)
        slots = l_slots(self.sweep_y)
        entries = []
        for i, name in enumerate(self.order):
            state = self.orch.drones[name].state
            airborne = (getattr(state, 'armed', False) or getattr(state, 'in_air', False)
                        or getattr(state, 'relative_altitude_m', 0.) > .5)
            task = getattr(self, '_asee_initial_tasks', {}).get(name)
            in_launch = (('LAUNCH', name) in self._apron.active
                         or (task is not None and not task.done())
                         or (self._asee_relaunch is not None
                             and name == getattr(self, '_asee_relaunch_name', None)))
            if not airborne and not in_launch and name != extra:
                continue
            # A launch candidate or a grounded admitted launch must reach its
            # target slot; airborne craft recover from their measured position.
            pos = self._position(name) if airborne and name != extra else slots[i]
            arc = self._asee_arc(pos)
            if self._initial_launch and name not in self._asee_in_slot:
                target = slots[self._asee_initial_slot_index(name)]
                arc = max(arc, self._asee_arc(target)) if airborne and name != extra else self._asee_arc(target)
            mouth = mouth_point(self.identities[name].pad[1])
            mouth_arc = self._asee_arc(mouth)
            distance = max(0., arc - mouth_arc) + math.dist(mouth, self.identities[name].pad[:2])
            admitted = self._launch_admitted_at.get(name, -math.inf)
            start = max(self.starts.get(name, admitted), admitted) if name != extra else now
            if not math.isfinite(start):
                start = now
            # Landing cadence includes compaction; transit overlaps apron service.
            entries.append((arc, i, dict(vehicle=name, start_s=start, transit_s=distance/speed)))
        entries.sort(key=lambda entry: (entry[0], entry[1]))
        entries = [entry for _, _, entry in entries]
        battery = self.orch.config.safety.battery
        return predict_ordered_recovery(entries, now, endurance=battery.uav_max_flight_time_s,
            reserve=max(.25, self.orch.search_sweep.endurance_reserve_fraction),
            critical=max(.20, battery.critical_rth_percent / 100),
            inflation=self.cfg.recovery_inflation)

    def _asee_deadline_gate(self, now, horizon=0.):
        # Horizon covers the inflated rotation/relaunch operation before recovery.
        # Transit is inflated and apron slots are uninflated in the predictor.
        # The separate lead is one landing slot for decision latency.
        predictions, makespan = self._asee_deadline_prediction(now + horizon)
        if not predictions:
            return False
        limiting = min(predictions, key=lambda e: e['slack'])
        lead = ASEE_TRIGGER_LEAD_S
        if limiting['slack'] > lead:
            return False
        immediate = self._asee_deadline_prediction(now)[0] if horizon else predictions
        infeasible = [e['vehicle'] for e in immediate if e['slack'] < 0.]
        if infeasible:
            self._event('deadline_infeasible', vehicles=infeasible)
        self._event('deadline_recovery_start', limiting_vehicle=limiting['vehicle'],
                    predicted_completion=limiting['predicted_completion'], predicted_admission=limiting['predicted_admission'],
                    deadline=limiting['deadline'], makespan=makespan,
                    prediction_time_s=now + horizon, predictions=predictions)
        return True

    def _asee_launch_deadline_ok(self, name, now):
        predictions, _ = self._asee_deadline_prediction(now, extra=name)
        breaches = [e['vehicle'] for e in predictions if e['slack'] < 0.]
        if breaches:
            self._event('launch_refused_deadline', vehicle=name, vehicles=breaches)
            return False
        return True

    def _asee_early_rotation_safe(self, now):
        from uavx.flight.asee_feasibility import rotation
        if len(self.order) != 14:
            return False
        predictions, _ = self._asee_deadline_prediction(now + ASEE_RELAUNCH_HORIZON_S * self.cfg.recovery_inflation)
        if any(e['slack'] <= ASEE_TRIGGER_LEAD_S for e in predictions):
            return False
        if any(n not in self.starts for n in self.order):
            return False
        if not self._asee_connected_without(None) or self.orch._staged_live_guard():
            return False
        positions = [self._position(n) for n in self.order]
        if any(not all(math.isfinite(v) for v in p) for p in positions):
            return False
        if measured_separation_holds(positions, max(20., self.orch.config.safety.min_separation_m))[0]:
            return False
        if any(not self._allowed(p) or not self.orch._commandable(n)[0]
               for n, p in zip(self.order, positions)):
            return False
        # Use the more conservative of measured battery age and recorded launch age.
        endurance = self.orch.config.safety.battery.uav_max_flight_time_s
        starts = {i: now - max(now - self.starts[n], endurance - self._asee_battery(n, now))
                  for i, n in enumerate(self.order)}
        distances = [self._return_distance(n, self._position(n)) for n in self.order]
        _, margins = rotation(starts, [self.identities[n].pad[:2] for n in self.order], now, distances)
        return min(margins.values()) >= 0 and self._asee_reserve_ok(now)

    def _asee_land_ready(self, name):
        state = self.orch.drones[name].state
        pad = self.identities[name].pad
        pos = self._position(name)
        vel = getattr(state, 'velocity_ned', None)
        reason, peer = None, None
        if not all(math.isfinite(v) for v in pos) or math.dist(pos[:2], pad[:2]) > 1.5:
            reason = 'position'
        elif vel is None or not all(math.isfinite(v) for v in vel) or math.sqrt(sum(v*v for v in vel)) >= .8:
            reason = 'speed'
        elif (any(not all(math.isfinite(v) for v in self._position(n))
                  for n, d in self.orch.drones.items()
                  if getattr(d.state, 'in_air', False) or getattr(d.state, 'armed', False))
              or not (self._asee_connected_set(None) - {name}) <= self._asee_connected_set(name)):
            reason = 'comms'
        else:
            for other, drone in self.orch.drones.items():
                if other != name and (getattr(drone.state, 'in_air', False) or getattr(drone.state, 'armed', False)):
                    if math.dist(self._position(other)[:2], pad[:2]) < 26.:
                        reason, peer = 'neighbour <26 m', other
                        break
        if reason:
            now = self.orch.mission_clock.sim_elapsed_s
            key = (name, reason, peer)
            if now - self._asee_land_gate_events.get(key, -math.inf) >= 10.:
                self._asee_land_gate_events[key] = now
                self._event('land_gate_refused', vehicle=name, reason=reason, peer=peer)
            return False
        return True

    def _asee_arc(self, pos):
        vertices = [(-615., 0.), (-470., 0.), (-470., self.sweep_y),
                    (470., self.sweep_y), (470., 475.)]
        arc, candidates = 0., []
        for a, b in zip(vertices, vertices[1:]):
            length = math.dist(a, b)
            if length:
                t = max(0., min(1., sum((pos[i]-a[i])*(b[i]-a[i]) for i in range(2)) / length**2))
                point = tuple(a[i] + t*(b[i]-a[i]) for i in range(2))
                candidates.append((math.dist(pos[:2], point), arc + t*length))
                arc += length
        return min(candidates)[1]

    async def _asee_advance_followers(self, head, retain_head=False):
        """Advance along the L, preserving measured spacing and apron exclusion."""
        from uavx.flight.fleet_safety import _segment_distance
        vertices = [(-615., 0.), (-470., 0.), (-470., self.sweep_y),
                    (470., self.sweep_y), (470., 475.)]
        segments = []
        arc = 0.
        for a, b in zip(vertices, vertices[1:]):
            length = math.dist(a, b)
            if length:
                segments.append((arc, length, a, b))
                arc += length
        def project(pos):
            candidates = []
            for start, length, a, b in segments:
                t = max(0., min(1., sum((pos[i]-a[i])*(b[i]-a[i]) for i in range(2)) / length**2))
                point = tuple(a[i] + t*(b[i]-a[i]) for i in range(2))
                candidates.append((math.dist(pos[:2], point), start + t*length))
            return min(candidates)[1]
        def point_at(distance):
            for start, length, a, b in segments:
                if distance <= start + length:
                    t = max(0., (distance-start)/length)
                    return tuple(a[i] + t*(b[i]-a[i]) for i in range(2))
            return vertices[-1]
        predecessor = None
        passed_head = False
        # Slot (L) order over every airborne aircraft, not just the rotation queue: rf4_6b1a9ac's
        # queue was frozen at 591 s before slot-1 UAV11 launched, so it never advanced and the
        # head's comms gate stayed closed.
        from uavx.flight.asee_lchain import l_slots
        slot_xy = l_slots(self.sweep_y)
        k = -1
        # Recharged aircraft re-enter at the tail of the L (ASEE redeploy), after the original order.
        chain = (list(self._asee_queue) if self._asee_final else
                 [n for n in (self._asee_partial_order or self.order) if n not in self._asee_charged] + list(self._asee_charged))
        for name in chain:
            if name == head:
                passed_head = True
                if retain_head:
                    k += 1
                continue
            state = self.orch.drones[name].state
            if not (getattr(state, 'in_air', False) or getattr(state, 'armed', False)):
                continue
            k += 1
            if not passed_head:
                predecessor = name
                continue
            pred_name = predecessor or head
            pos, pred = self._position(name), self._position(pred_name)
            if not all(math.isfinite(v) for v in (*pos, *pred)):
                break
            self._asee_vertices[name] = tuple(set(self._asee_vertices.get(name, ())) | set(vertices[1:-1]))
            current, ahead = project(pos), project(pred)
            # The nearest point on the route to the pad is the mouth; followers
            # remain outside the apron even when the predecessor has left the L.
            # ASEE snake shift: the k-th remaining airborne aircraft moves up to slot k (one slot
            # spacing, inside the 95 m link target), never closer than 45 m behind its predecessor
            # (34 m compression left 150 m gaps behind blocked legs in rf4_cad5794 and broke comms).
            reservation = self._leg_reservations.get(pred_name)
            reserved_ahead = max((project(p) for p in reservation), default=ahead) if reservation else ahead
            desired = max(55., project(slot_xy[min(k, len(slot_xy)-1)]), ahead + 45.,
                          reserved_ahead + 45.)
            if current > desired + 0.05:
                # Stop at each corner, so no command cuts across the L.
                corners = [start for start, _, _, _ in segments if desired < start < current - 0.05]
                target_arc = max(corners) if corners else desired
                xy = point_at(target_arc)
                # Check the entire commanded leg against the predecessor and
                # every pending or active landing pad, not just its endpoint.
                pads = [self.identities[n].pad for op, n in (*self._apron.pending, *self._apron.active) if op == 'LANDING']
                if (pos[0] >= -560. and xy[0] >= -560.
                        and _segment_distance(pos[:2], xy, pred[:2], pred[:2]) >= 32.
                        and all(_segment_distance(pos[:2], xy, p[:2], p[:2]) >= 26. for p in pads)):
                    # Converge onto the slot: slots are exactly link_target_m (95 m) apart, so a 0.5 m
                    # stop error broke the comms gate in rf4 trial (6-3 at 95.x m).
                    await self._asee_move(name, (*xy, self.cfg.altitude_m), tolerance=0.05,
                                          snake_peers={pred_name, *chain[chain.index(name)+1:chain.index(name)+2]})
            elif not self._asee_final and math.dist(pos[:2], slot_xy[min(k, len(slot_xy)-1)]) > 0.05:
                # Follow the translated L as well as compacting along its arc.
                xy = slot_xy[min(k, len(slot_xy)-1)]
                pads = [self.identities[n].pad for op, n in (*self._apron.pending, *self._apron.active) if op == 'LANDING']
                if (math.dist(pos[:2], xy) < 10. and pos[0] >= -560. and xy[0] >= -560.
                        and _segment_distance(pos[:2], xy, pred[:2], pred[:2]) >= 32.
                        and all(_segment_distance(pos[:2], xy, p[:2], p[:2]) >= 26. for p in pads)):
                    await self._asee_move(name, (*xy, self.cfg.altitude_m), tolerance=0.05,
                                          snake_peers={pred_name})
            predecessor = name

    async def _asee_move(self, name, target, tolerance=3., speed=None, snake_peers=()):
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        pos = self._position(name)
        distance = math.dist(pos, target)
        if distance <= tolerance:
            self._asee_carrot.pop(name, None)
            return True
        # Carrot lookahead: 2 s of travel plus braking distance (2.916 m/s^2). Latch next_pose until the
        # vehicle approaches within 1 s + braking distance (so ArduCopter GUIDED does not reset its S-curve
        # trajectory every 0.1 s tick) or until target/clearance changes.
        v = min(self.cfg.max_speed_mps, speed or 5.)
        step = min(distance, v * 2. + v * v / (2 * 2.916))
        relatch_dist = min(distance, max(tolerance, v * 1.0 + v * v / (2 * 2.916)))
        latched = self._asee_carrot.get(name)
        next_pose = None
        if latched is not None:
            l_target, l_pose = latched
            if (math.dist(target, l_target) <= 0.05
                    and (math.dist(l_pose, target) <= 0.05 or math.dist(pos, l_pose) > relatch_dist)
                    and self._allowed(l_pose)
                    and self._leg_clear(name, pos, l_pose, commanded_only=True)[0]):
                next_pose = l_pose
        if next_pose is None:
            next_pose = tuple(p + (q-p)*step/distance for p, q in zip(pos, target))
        if (not self._allowed(target) or not self._allowed(next_pose)
                or not self.orch._commandable(name)[0]):
            self._asee_carrot.pop(name, None)
            self._asee_move_blocked(name, target, 'target_or_command_refused', None, None)
            self.failure = 'CHAIN_TARGET_REFUSED'
            return False
        if self.orch._staged_live_guard():
            self._asee_carrot.pop(name, None)
            return False
        if await self._hold_separation():
            self._asee_carrot.pop(name, None)
            peers = [(math.dist(pos, self._position(n)), n) for n in self.orch.drones if n != name]
            distance, peer = min(peers, default=(None, None))
            self._asee_move_blocked(name, target, 'separation_hold', peer, distance)
            return False
        clear, peer = self._leg_clear(name, pos, next_pose, commanded_only=True)
        if not clear:
            self._asee_carrot.pop(name, None)
            distance = math.dist(pos, self._position(peer)) if peer in self.orch.drones else None
            self._asee_move_blocked(name, target, 'leg_clearance', peer, distance)
            if peer not in snake_peers:
                await self._asee_note_wait(name, peer)
                await self._asee_retreat_yielding_peer(name, peer, target)
        if clear:
            self._asee_carrot[name] = (target, next_pose)
            self._asee_wait_for.pop(name, None)
            self._leg_reservations[name] = (pos, next_pose)
            # FP01 F3 diagnostic (commanded carrot vs. achieved position): throttled, additive only,
            # no behaviour/speed/gate change. Lets the next Webots run compare commanded progress
            # against telemetry without guessing at the carrot's lightsim-tuned constants.
            now = self.orch.mission_clock.sim_elapsed_s
            if now - self._asee_move_trace.get(name, -math.inf) >= 3.:
                self._asee_move_trace[name] = now
                self._event('asee_move_commanded', vehicle=name, pos=pos, target=target,
                            next_pose=next_pose, distance_to_target=distance, carrot_step=step, v=v)
            lat, lon = local_xy_to_gps(*next_pose[:2])
            if not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, next_pose[2]):
                self._asee_move_blocked(name, target, 'dispatch_failed', None, None)
                self.failure = 'CHAIN_COMMAND_FAILED'
        return False

    async def _asee_note_wait(self, name, peer):
        """Resolve reciprocal waits only after commanding the loser to hold."""
        # Aborting (returning-to-pad) aircraft take part in cycle resolution; rf4_842cf5c deadlocked
        # UAV9 (queue head) <-> UAV12 (aborting) because their waits were never recorded.
        if peer not in self.orch.drones or peer == name:
            return
        self._asee_wait_for[name] = peer
        outbound = self.launching | self._asee_initial_pending
        rotation_block = (self.asee_state == 'ROTATING' and
                          ((name in self._asee_queue and peer in outbound and peer not in self._asee_queue) or
                           (peer in self._asee_queue and name in outbound and name not in self._asee_queue)))
        if self._asee_wait_for.get(peer) != name and not rotation_block:
            return
        def priority(n):
            queue = self._asee_queue if self.asee_state == 'ROTATING' else []
            if ('LAUNCH', n) in self._apron.active:
                return (-1, 0, 0, 0)
            if n in queue:
                return (0, queue.index(n), 0, 0)
            vertices = self._asee_vertices.get(n, ())
            inside = any(math.dist(self._position(n)[:2], v) < 22. for v in vertices)
            route = self._asee_route_index.get(n, 0)
            if not isinstance(route, (int, float)):
                route = 0
            progress = math.dist(self._position(n)[:2], self.identities[n].pad[:2])
            return (1, 0 if inside else 1, -route - progress / 10000., self._asee_launch_order.index(n))
        winner, loser = sorted((name, peer), key=priority)
        if loser in self._asee_cycle_yields and self._asee_cycle_yields[loser][0] == winner:
            return
        from uavx.flight.command_delivery import Owner
        if await self.orch._dispatch(loser, 'hold', Owner.MISSION):
            self._asee_cycle_yields[loser] = (winner, self._position(winner))
            self._asee_carrot.pop(loser, None)
            self._leg_reservations.pop(loser, None)
            self._event('wait_cycle_resolved', winner=winner, loser=loser,
                        rule='rotation_queue' if self.asee_state == 'ROTATING' and winner in self._asee_queue else 'route_progress')

    async def _asee_retreat_yielding_peer(self, winner, loser, target):
        """Move a stopped cycle loser back toward its pad if it blocks the leg."""
        from uavx.flight.fleet_safety import _segment_distance
        from uavx.flight.command_delivery import Owner
        from uavx.coordinates import local_xy_to_gps
        if loser not in self._asee_cycle_yields or self._asee_cycle_yields[loser][0] != winner:
            return
        state = self.orch.drones[loser].state
        velocity = getattr(state, 'velocity_ned', None)
        if velocity is None or math.hypot(*velocity[:2]) > self.orch.fleet_safety_cfg.hold_speed_max_mps:
            return
        start = self._position(loser)
        pad = self.identities[loser].pad
        end = (pad[0], pad[1], start[2])
        separation = max(22., self.orch.config.safety.min_separation_m)
        if (_segment_distance(self._position(winner)[:2], target[:2], start[:2], start[:2]) >= separation
                or math.dist(start[:2], end[:2]) < 1. or not self._allowed(end)
                or not self.orch._commandable(loser)[0] or self.orch._staged_live_guard()):
            return
        # Prove the retreat against every live obstacle and the winner's
        # measured position, without bypassing the ordinary vertex checks.
        saved = self._asee_cycle_yields.pop(loser)
        try:
            clear, _ = self._asee_leg_clear(loser, start, end, retreat=True)
        finally:
            self._asee_cycle_yields[loser] = saved
        if not clear or await self._hold_separation():
            return
        self._leg_reservations[loser] = (start, end)
        lat, lon = local_xy_to_gps(*end[:2])
        if await self.orch._dispatch(loser, 'goto_location', Owner.CLIMB, lat, lon, end[2]):
            self._event('wait_cycle_retreat', vehicle=loser, winner=winner, target=end)
        else:
            self._leg_reservations.pop(loser, None)

    def _asee_move_blocked(self, name, target, reason, peer, distance):
        now = self.orch.mission_clock.sim_elapsed_s
        self._asee_stall_reason[name] = reason
        key = (name, reason)
        if now - self._asee_blocked_events.get(key, -math.inf) >= 5.:
            self._asee_blocked_events[key] = now
            self._event('asee_move_blocked', vehicle=name, target=target, reason=reason,
                        peer=peer, distance=distance)

    def _asee_deployment_watchdog(self, now):
        if not self._initial_launch:
            self._asee_stall_since.clear()
            return
        for name in self.order:
            state = self.orch.drones[name].state
            velocity = getattr(state, 'velocity_ned', None)
            airborne = (getattr(state, 'armed', False) or getattr(state, 'in_air', False)
                        or getattr(state, 'relative_altitude_m', 0.) > .5)
            holding = name in self._asee_in_slot or name in self._asee_cycle_yields
            if not airborne or holding or velocity is None or math.hypot(*velocity[:2]) >= .2:
                self._asee_stall_since.pop(name, None)
                continue
            since = self._asee_stall_since.setdefault(name, now)
            if now - since > 60.:
                self._event('deployment_stall', vehicle=name, duration_s=now-since,
                            reason=self._asee_stall_reason.get(name, 'launch_wait'))
                self._asee_stall_since[name] = now

    async def _asee_deadline_supervisor(self, triggered):
        import asyncio
        while not self.finishing and not self._asee_final:
            self.orch.mission_clock.update()
            now = self.orch.mission_clock.sim_elapsed_s
            self._asee_deployment_watchdog(now)
            if self._asee_deadline_gate(now):
                self._asee_deadline_stop = True
                triggered.set()
                return
            await asyncio.sleep(min(self.orch._tick_s(), .2))

    async def _asee_land(self, name):
        from uavx.flight.command_delivery import Owner
        if not await self._acquire_pad(name, 'landing'):
            return False
        try:
            if not self._asee_land_ready(name):
                return False
            # Register the supervised own-pad landing before dispatch so the
            # integrity and failsafe monitors can recognize the touchdown.
            if not hasattr(self.orch, '_fanout_pad_landings'):
                self.orch._fanout_pad_landings = {}
            if not hasattr(self.orch, '_fanout_active_pad_landings'):
                self.orch._fanout_active_pad_landings = set()
            self.orch._fanout_pad_landings[name] = self.identities[name].pad
            self.orch._fanout_active_pad_landings.add(name)
            if not await self.orch._dispatch(name, 'land', Owner.CLIMB):
                self.failure = 'CHAIN_COMMAND_FAILED'
                return False
            if not await self._confirm([name]):
                self.failure = 'RECOVERY_UNCONFIRMED'
                return False
            now = self.orch.mission_clock.sim_elapsed_s
            # A confirmed touchdown ends the previous climb; stale CLIMBED status
            # otherwise makes this grounded aircraft block later takeoffs.
            self.orch.climb_status.pop(name, None)
            if not self._asee_final and not self._apply_measured_full_charge(name, now):
                self.failure = 'CHAIN_RECHARGE_UNCONFIRMED'
                return False
            self._asee_last_landing_s = self.orch.mission_clock.sim_elapsed_s
            self._event('rotation_land', vehicle=name)
            return True
        finally:
            getattr(self.orch, '_fanout_active_pad_landings', set()).discard(name)
            self._release_pad(name)
            self._leg_reservations.pop(name, None)

    async def _asee_abort_launch(self, name, task):
        """Stop the outbound worker before recovering its aircraft at its pad."""
        import asyncio
        from uavx.flight.command_delivery import Owner
        if task is not None and not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        state = self.orch.drones[name].state
        if state.armed or state.in_air or state.relative_altitude_m > .5:
            if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                self.failure = 'CHAIN_COMMAND_FAILED'
                return False
            while not self.finishing and not self.orch._progress_stopped():
                pad = self.identities[name].pad
                if math.dist(self._position(name)[:2], pad[:2]) > 1.5:
                    await self._asee_move(name, (*pad[:2], self._position(name)[2]), tolerance=1.)
                if self._asee_land_ready(name):
                    if await self._asee_land(name):
                        return True
                    if self.failure:
                        return False
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            return False
        return True

    def _asee_on_pad_column(self, name):
        state = self.orch.drones[name].state
        pos = (getattr(state, 'local_x_m', math.nan), getattr(state, 'local_y_m', math.nan),
               getattr(state, 'relative_altitude_m', math.nan))
        pad = self.identities[name].pad
        return (all(math.isfinite(v) for v in pos) and
                math.dist(pos[:2], pad[:2]) <= 1.5 and
                math.dist(pos, (*pad[:2], 0.)) < 22.)

    def _asee_airborne(self, name):
        state = self.orch.drones[name].state
        return (getattr(state, 'in_air', False) or
                (getattr(state, 'armed', False) and
                 getattr(state, 'relative_altitude_m', 0.) > .5))

    def _asee_cancel_ground_launch(self, name):
        self._deadline_deferred.add(name)
        self._apron.cancel_unstarted('LAUNCH', name)
        self._apron.cancel_pending('LAUNCH', name)
        self._release_pad(name)
        self._leg_reservations.pop(name, None)
        self.launched.discard(name)
        self.orch.climb_status.pop(name, None)

    def _asee_queue_orphans(self, now):
        """Restore recovery ownership of aircraft left without a worker or transaction."""
        for name in self.order:
            state = self.orch.drones[name].state
            if not (getattr(state, 'armed', False) or getattr(state, 'in_air', False)
                    or getattr(state, 'relative_altitude_m', 0.) > .5):
                continue
            task = self._asee_initial_tasks.get(name)
            worker = ((task is not None and not task.done()) or
                      (name == getattr(self, '_asee_relaunch_name', None) and
                       self._asee_relaunch is not None and not self._asee_relaunch.done()))
            transaction = any(n == name for _, n in self._apron.active)
            if (name in self._asee_queue or transaction or worker or
                    (not self._asee_final and name in self.active)):
                continue
            self._event('orphan_airborne', vehicle=name)
            self._asee_queue.append(name)
            if self._asee_final and name not in self.active:
                self.active.append(name)
            self.launched.add(name)
            if self._asee_on_pad_column(name):
                self._apron.request('LANDING', name, now, now + max(0., self._asee_battery(name, now)),
                                    self.order.index(name))
                self._apron.recovery_priority.add(name)
                self._asee_queue.remove(name)
                self._asee_queue.insert(0, name)

    async def _asee_tick(self, now):
        import asyncio
        from uavx.flight.asee_lchain import (l_slots, opening_sweep_y, margin, mouth_point,
                                               mouth_hold, holding_slot, snake_follower_target)
        await asyncio.sleep(0)
        await self.orch._hop_safety_tick()
        await asyncio.sleep(0)
        self._report(now)
        self._apron_observe()
        self._asee_queue_orphans(now)
        if self.orch._progress_stopped() and not self._asee_final:
            return self.orch._stop_request or 'STOPPED'
        if self.orch._staged_live_guard():
            await self._hold_separation()
            return None if self._asee_final else 'CHAIN_LIVE_GUARD'
        if self.failure:
            return self.failure
        if self._asee_deadline_stop and not self._asee_final:
            return 'deadline_recovery_start'
        if not self._asee_final and self._asee_deadline_gate(now):
            return 'deadline_recovery_start'
        for n, (_, end) in list(self._leg_reservations.items()):
            if math.dist(self._position(n), end) <= 3.:
                self._leg_reservations.pop(n, None)
        if not self._asee_final and self.asee_state in ('ASSEMBLING', 'OPENING_SWEEP', 'ROTATING') and self.active:
            choice = self._rotation_choice(now)
            mandatory = [n for n in self.active if n in getattr(self, 'battery_rotation_requests', set())]
            if choice.individual_margins_s and min(choice.individual_margins_s) <= 0:
                mandatory.insert(0, self.active[min(range(len(choice.individual_margins_s)),
                                                    key=choice.individual_margins_s.__getitem__)])
            batteries = [self._asee_battery(n, now) for n in self.order]
            if self.asee_state == 'ASSEMBLING' and (margin(batteries) <= 0 or not self._asee_reserve_ok(now)):
                mandatory = mandatory or [self.active[0]]
            if mandatory:
                if self._asee_deployment_capped:
                    return 'deadline_recovery_start'
                if (self.asee_state != 'ROTATING' and self._asee_deadline_gate(
                        now, ASEE_RELAUNCH_HORIZON_S * self.cfg.recovery_inflation)):
                    return 'deadline_recovery_start'
                if self.asee_state != 'ROTATING':
                    self._asee_queue = [n for n in self.order if n in self.active]
                    self._asee_charged = []
                    self._asee_route_index = {}
                    self._asee_set_state('ROTATING')
                name = mandatory[0]
                # Do not preempt a landing already in progress.
                if name in self._asee_queue and self._asee_landing is None:
                    self._asee_queue.remove(name)
                    self._asee_queue.insert(0, name)
                getattr(self, 'battery_rotation_requests', set()).discard(name)
        if self._asee_sortie >= 2 and self.asee_state == 'ASSEMBLING':
            names = self._asee_launch_order[:self._asee_sortie2_count]
            if (not self._asee_initial_pending and not self.launching and len(self.active) == len(names)
                    and all(n in self.active and getattr(self.orch.drones[n].state, 'in_air', False)
                            and math.dist(self._position(n)[:2], holding_slot(i, 1)) <= 3.
                            for i, n in enumerate(names))):
                self._asee_partial_order = list(names)
                self.active.sort(key=names.index)
                self._event('sortie2_line_formed', sim_time=now)
                self._asee_set_state('TRANSFER')
            return self.failure
        if self.asee_state in ('ASSEMBLING', 'ROTATING') and not self._formation_complete:
            self._check_formation_complete()
        if self.asee_state == 'OPENING_SWEEP' and self._asee_sweep_interlocked():
            self._asee_set_state('ASSEMBLING')
        if (self.asee_state in ('OPENING_SWEEP', 'ROTATING') or
                (self._asee_sortie >= 2 and self.asee_state == 'STEADY')):
            self._asee_advance_sweep(now)
        if self.asee_state == 'ASSEMBLING':
            if self._asee_partial_order is not None:
                await self._asee_compact_partial()
                self._check_formation_complete()
            return self.failure
        if self.asee_state == 'OPENING_SWEEP':
            batteries = [self._asee_battery(n, now) for n in self.order]
            if not self._asee_deployment_capped and ((self._asee_rotations == 0 and now >= 600. and self._asee_early_rotation_safe(now)) or (self._asee_rotations and margin(batteries) <= 0)):
                if self._asee_deadline_gate(now, ASEE_RELAUNCH_HORIZON_S * self.cfg.recovery_inflation):
                    return 'deadline_recovery_start'
                self._asee_queue = list(self.order)
                self._asee_charged = []
                self._asee_route_index = {}
                self._asee_set_state('ROTATING')
                self._event('rotation_start', queue=list(self._asee_queue), side=self._asee_side)
                return None
            slots = l_slots(self.sweep_y)
            for n in self.active:
                await self._asee_move(n, (*slots[(self._asee_partial_order or self.order).index(n)], self.cfg.altitude_m), tolerance=0.5)
            return self.failure
        if self.asee_state == 'ROTATING':
            if self._asee_final:
                progress = getattr(self, '_asee_recovery_arcs', {})
                for n in self._asee_queue:
                    arc = self._asee_arc(self._position(n))
                    if n in progress and arc < progress[n] - 0.5:
                        self._asee_last_landing_s = now
                        for vehicle, (admitted, deadline) in list(self._asee_landing_deadlines.items()):
                            self._asee_landing_deadlines[vehicle] = (admitted, now + 120.)
                    if n not in progress or arc < progress[n] - 0.5:
                        progress[n] = arc
                self._asee_recovery_arcs = progress
            for n, (admitted, deadline) in list(self._asee_landing_deadlines.items()):
                if ('LANDING', n) not in self._apron.active:
                    self._asee_landing_deadlines.pop(n, None)
                elif now >= deadline and not (self._asee_final and self.orch._progress_stopped()):
                    self._event('RECOVERY_INFEASIBLE', vehicle=n, reason='landing_timeout', waited_s=now-admitted)
                    self.failure = 'RECOVERY_INFEASIBLE'
                    if self._asee_landing is not None and not self._asee_landing.done():
                        self._asee_landing.cancel()
                        await asyncio.gather(self._asee_landing, return_exceptions=True)
                        self._asee_landing = None
                    return self.failure
            for n in self._asee_queue:
                if not self._asee_final and self._asee_battery(n, now) <= 300.:
                    return 'rotation_reserve_exhausted'
            if self._asee_landing is not None:
                if not self._asee_landing.done():
                    await self._asee_advance_followers(self._asee_queue[0])
                    return self.failure
                landed = await self._asee_landing
                self._asee_landing = None
                if self.failure:
                    return self.failure
                if landed:
                    n = self._asee_queue.pop(0)
                    if n in self.active:
                        self.active.remove(n)
                    self._asee_charged.append(n)

            # A grounded launch with no transaction must not enter recovery or
            # prevent the airborne queue from using the apron.
            for n in list(self._asee_queue):
                state = self.orch.drones[n].state
                if (n in self._asee_initial_pending and ('LAUNCH', n) not in self._apron.active
                        and not state.armed and not state.in_air):
                    self._apron.cancel_pending('LAUNCH', n)
                    self._asee_queue.remove(n)
                    self._deadline_deferred.add(n)
                    self._event('launch_deferred_for_recovery', vehicle=n)

            for n in (self._asee_queue if self.orch._progress_stopped() else
                      (self._asee_queue[:1] if self._asee_final else self._asee_queue)):
                if n not in self._asee_initial_pending and n not in self.launching:
                    slack = max(0., self._asee_battery(n, now) - (0. if self._asee_final else 300.))
                    deadline = now + slack
                    self._apron.request('LANDING', n, now, deadline, self.order.index(n))
            # Per-vehicle battery deadline: unchanged from before fix1. rf4_517ef63 failed UAV6
            # while landings ran every 32 s, so this does not also fire on queue-wait alone.
            expired = [(r, now - r.requested) for r in self._apron.pending.values()
                       if (not self._asee_final or not self.orch._progress_stopped()) and now >= r.deadline]
            if expired:
                req, waited = expired[0]
                self._apron_update_approaches()
                blocker = next((r.vehicle for r in self._apron.active.values()), None) or self._apron.corridor_blocker(req.vehicle)
                self._event('RECOVERY_INFEASIBLE', vehicle=req.vehicle, waited_s=waited, blocker=blocker)
                self.failure = 'RECOVERY_INFEASIBLE'
                return self.failure
            # Global stall: 120 s without ANY landing progress (not 120 s in the queue). FP01
            # (ckpt-asee-compliant-07272e4): _progress_stopped() is true for the rest of the
            # mission once a safety stop fires, so gating this on "not stopped" (as the deadline
            # check above still is) meant it could never fire during the one recovery that uses
            # it, and a genuine apron deadlock (every corridor blocked) spun forever instead of
            # reaching a decision. Bounded retry: refresh telemetry and allow
            # ASEE_RECOVERY_STALL_RETRY_LIMIT extra windows before failing closed, so a stale
            # blocker reading gets a chance to clear without turning this into the old
            # unconditional immediate-RECOVERY_INFEASIBLE-on-any-stop behaviour.
            if (self._asee_final and self._apron.pending and
                    now - getattr(self, '_asee_last_landing_s', -math.inf) >= ASEE_RECOVERY_STALL_WINDOW_S):
                stalled = min(self._apron.pending.values(), key=lambda r: r.requested)
                waited = now - stalled.requested
                self._apron_update_approaches()
                blocker = next((r.vehicle for r in self._apron.active.values()), None) or self._apron.corridor_blocker(stalled.vehicle)
                if self._asee_recovery_stall_retries < ASEE_RECOVERY_STALL_RETRY_LIMIT:
                    self._asee_recovery_stall_retries += 1
                    self._event('recovery_stall_retry', vehicle=stalled.vehicle, waited_s=waited, blocker=blocker,
                                attempt=self._asee_recovery_stall_retries, limit=ASEE_RECOVERY_STALL_RETRY_LIMIT)
                    self._asee_last_landing_s = now
                else:
                    self._event('RECOVERY_INFEASIBLE', vehicle=stalled.vehicle, waited_s=waited, blocker=blocker)
                    self.failure = 'RECOVERY_INFEASIBLE'
                    return self.failure
            if self._asee_relaunch is None and not self._asee_final:
                for n in self._asee_charged:
                    if not self._asee_launch_deadline_ok(n, now):
                        return 'deadline_recovery_start'
                    predictions, _ = self._asee_deadline_prediction(
                        now + ASEE_RELAUNCH_HORIZON_S * self.cfg.recovery_inflation, extra=n)
                    if any(e['slack'] <= ASEE_TRIGGER_LEAD_S for e in predictions):
                        self._event('launch_deferred', vehicle=n, reason='fleet_recovery_deadline')
                        return 'deadline_recovery_start'
                    if n not in self.active and self._apron_request('LAUNCH', n, now):
                        self._asee_relaunch_name = n
                        self._launch_admitted_at[n] = now
                        self._asee_relaunch = asyncio.create_task(self._launch_one(n, (*holding_slot(self.order.index(n), self._asee_side), self.cfg.altitude_m)))
                        break
                    if n not in self.active:
                        self._event('launch_deferred_for_recovery', vehicle=n)
            if self._asee_relaunch is not None:
                if not self._asee_relaunch.done():
                    # The queue head may still be on the L, far from the mouth.
                    # A direct mouth-hold command cuts corners and descends it.
                    return self.failure
                if not await self._asee_relaunch:
                    if getattr(self, '_asee_deferred_relaunch', None) is not None:
                        self._asee_deferred_relaunch = None
                        self._asee_relaunch = None
                        return None
                    return 'CHAIN_RELAUNCH_FAILED'
                self._event('rotation_relaunch', vehicle=self._asee_relaunch_name)
                self._asee_relaunch = None
            if not self._asee_queue:
                if self._asee_aborting:
                    return None
                if not self._asee_final and any(n not in self.active for n in self._asee_charged):
                    return None
                if any(n in self.launched and n not in self.active and n not in self._asee_charged
                       for n in self.launching | self._asee_initial_pending):
                    return None
                if self._asee_final:
                    self._asee_set_state('RECOVERED')
                    return None
                self._asee_rotations += 1
                self._asee_set_state('PARK')
                return None
            precedence_over = None
            eligible = [n for n in self._asee_queue if ('LANDING', n) in self._apron.pending]
            active_landing = next((n for op, n in self._apron.active if op == 'LANDING'), None)
            if active_landing in self._asee_queue:
                self._asee_queue.remove(active_landing)
                self._asee_queue.insert(0, active_landing)
            elif eligible:
                self._apron_update_approaches()
                earliest = min((self._apron.pending[('LANDING', n)] for n in eligible),
                               key=lambda r: (r.deadline, r.slot, r.vehicle))
                choice = self._apron.landing_choice()
                if choice is None:
                    self._apron_request('LANDING', earliest.vehicle, now)
                    return self.failure
                head = choice.vehicle
                if (head != earliest.vehicle and self._apron.corridor_blocker(earliest.vehicle) == head
                        and math.dist(self._position(head)[:2], mouth_point(self.identities[earliest.vehicle].pad[1]))
                        < math.dist(self._position(earliest.vehicle)[:2], mouth_point(self.identities[earliest.vehicle].pad[1]))):
                    precedence_over = earliest.vehicle
                self._asee_queue.remove(head)
                self._asee_queue.insert(0, head)
            head = self._asee_queue[0]
            if head in self._asee_initial_pending or head in self.launching:
                return None
            if not self._apron_request('LANDING', head, now, now + max(0., self._asee_battery(head, now) - 300.)):
                return self.failure
            if precedence_over is not None:
                self._event('apron_precedence', chosen=head, over=precedence_over, rule='physical_order')
            await self._asee_advance_followers(head)
            pad = self.identities[head].pad
            pos = self._position(head)
            mouth = mouth_point(pad[1])
            if head in self._apron.recovery_priority and self._asee_on_pad_column(head):
                self._asee_route_index[head] = 1
            if self._asee_route_index.get(head, 0) == 0 and math.dist(pos[:2], mouth) < 2.5:
                self._asee_route_index[head] = 1
            target = ((*pad[:2], 10. if pos[0] < -510. else self.cfg.altitude_m)
                      if self._asee_route_index.get(head, 0) else self._asee_approach_route(head)[1])
            if not (head in self._apron.recovery_priority and self._asee_on_pad_column(head)):
                await self._asee_move(head, target, tolerance=0.5)
            if self._asee_route_index.get(head, 0) and self._asee_land_ready(head):
                self._asee_landing = asyncio.create_task(self._asee_land(head))
            return self.failure
        if self.asee_state == 'PARK':
            if margin([self._asee_battery(n, now) for n in self.order]) <= 0:
                return 'rotation_reserve_exhausted'
            if all(math.dist(self._position(n)[:2], holding_slot(i, self._asee_side)) <= 3. for i, n in enumerate(self.order)):
                self._event('parked')
                self._asee_set_state('TRANSFER')
            return None
        if self.asee_state == 'TRANSFER':
            slots = l_slots(475.)
            names = (self._asee_partial_order if self._asee_sortie >= 2 else self.order)
            if self._asee_sortie >= 2 and not all(self._allowed((*slots[i], self.cfg.altitude_m)) for i in range(len(names))):
                return 'CHAIN_TARGET_OUTSIDE_GEOFENCE'
            for i, n in enumerate(names):
                await self._asee_move(n, (*slots[i], self.cfg.altitude_m))
            if all(math.dist(self._position(n), (*slots[i], self.cfg.altitude_m)) <= 3. for i, n in enumerate(names)):
                self.sweep_y = 475.
                self.direction = -1
                self.opening_sweep_done = True
                self._event('transfer_done')
                if self._asee_sortie >= 2:
                    self._formation_complete = True
                    self._asee_assembly_verified = True
                    self._asee_sweep_tick = now
                    self._event('sortie2_transfer_done', sim_time=now)
                    self._event('formation_complete')
                    self._set_phase('STEADY')
                self._asee_side *= -1
                self._asee_set_state('STEADY')
            return self.failure
        # Resume the existing sweep logic after transfer.
        if self._asee_sortie >= 2:
            for n, target in self._asee_sweep_slots(self.sweep_y).items():
                await self._asee_move(n, target, tolerance=0.5)
        else:
            await self._move_chain(1.)
        if margin([self._asee_battery(n, now) for n in self.order]) <= 0:
            if self._asee_deadline_gate(now, ASEE_RELAUNCH_HORIZON_S * self.cfg.recovery_inflation):
                return 'deadline_recovery_start'
            self._asee_queue = list(self.order)
            self._asee_charged = []
            self._asee_route_index = {}
            self._asee_set_state('ROTATING')
            self._event('rotation_start', queue=list(self._asee_queue), side=self._asee_side)
        return self.failure

    async def _tick(self, now):
        if getattr(self.cfg, "asee_mode", False):
            return await self._asee_tick(now)
        import asyncio
        import time
        deadline = time.monotonic() + TICK_BUDGET_S
        self._expire_distant_landing_holds(now)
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
        if self._deadline_deferred or self.in_transit is not None or self.returning:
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
        if self.cfg.concurrent_returns:
            await self._service_concurrent_returns(now)
        if self.rotation_task is not None and self.rotation_task.done():
            await self.rotation_task
            self.rotation_task = None
        if self.rotation_task is None:
            choice = self._rotation_choice(now) if self.active else None
            if (self.phase != 'INITIAL_DEPLOYMENT' and choice is not None and choice.reason != 'individual_deadline'
                    and self._execution_slack(now, airborne_only=True) <= self.cfg.rotation_lead_s):
                scheduled = {e['vehicle'] for e in self._return_slack(
                    now, detail=True, airborne_only=True)['entries']}
                eligible = [i for i, name in enumerate(self.active) if name in scheduled
                            and (not self.cfg.concurrent_returns or name not in self._return_state)]
                if eligible:
                    index = min(eligible, key=lambda i: choice.individual_margins_s[i])
                    choice = RotationChoice(index, 'staggered_return', choice.worst_margin_s,
                                            choice.individual_margins_s)
            if choice is not None and self.phase == 'INITIAL_DEPLOYMENT':
                choice = self._deployment_choice(now, choice)
            if (choice is not None and choice.index is not None and choice.reason == 'ordered'
                    and self.cfg.opening_sweep_defer_rotation and not self.opening_sweep_done):
                if not self._opening_sweep_deferred:
                    self._event('opening_sweep_defer_ordered', vehicle=self.active[choice.index])
                    self._opening_sweep_deferred = True
                choice = None
            if (choice is not None and choice.index is not None and self.cfg.concurrent_returns):
                name = self.active[choice.index]
                fixes = self._approach_fixes()
                free = next ( (f for f in fixes if f not in self._fix_of.values()), None)
                if name not in self._return_state and free is not None and len(self._return_state) < len(fixes):
                    self._early_return(name, choice.reason, now)
                    self._fix_of[name] = free
                    self._return_state[name] = 'ROUTING'
                    self.returning = set(self._return_state)
                    self._routing_tasks[name] = asyncio.create_task(self._route_to_fix(name))
                    self._event('rotation', vehicle=name, reason=choice.reason, batch=[name])
            elif choice is not None and choice.index is not None:
                import asyncio
                self.in_transit = self.active[choice.index]
                batch = [self.in_transit]
                if choice.reason == 'staggered_return':
                    self._event('return_slack_detail', trigger='staggered_return', vehicle=self.in_transit,
                                **self._return_slack(now, detail=True))
                if self.phase != 'INITIAL_DEPLOYMENT' and self.cfg.return_feasibility_model == 'wave_parallel':
                    schedule = self._return_slack(now, detail=True)
                    group = next((g for g in schedule['landing_groups'] if self.in_transit in g), [])
                    for member in group:
                        if (member != self.in_transit and member in self.active and member not in self.launching
                                and self.orch._commandable(member)[0]
                                and all(not self.pad_reservations.conflicts(self.identities[member].pad,
                                            self.identities[other].pad) for other in batch)):
                            batch.append(member)
                for member in batch:
                    self._early_return(member, choice.reason, now)
                self.returning = set(batch)
                self.rotation_task = asyncio.create_task(self._rotate_one(self.in_transit, batch) if len(batch) > 1
                                                         else self._rotate_one(self.in_transit))
                self._event('rotation', vehicle=self.in_transit, reason=choice.reason, batch=batch)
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
        outside = [n for n, d in self.orch.drones.items() if n not in self.active
                   and (getattr(d.state, 'armed', False) or getattr(d.state, 'in_air', False))]
        if self.launching or outside:
            self._event('contraction_stopped', reason='airborne vehicle outside chain',
                        vehicles=outside, launching=sorted(self.launching))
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
        if getattr(self.cfg, 'asee_mode', False):
            import asyncio
            self._asee_final = True
            # During a safety stop a blocked pad-column aircraft must not
            # prevent another aircraft with a clear corridor from recovering.
            self._apron.allow_clear_recovery_bypass = self.orch._progress_stopped()
            prior_failure = self.failure
            self.failure = None
            if self._asee_relaunch is not None and not self._asee_relaunch.done():
                self._asee_relaunch.cancel()
                await asyncio.gather(self._asee_relaunch, return_exceptions=True)
            # Transfer abandoned airborne launches into priority landing requests.
            now = self.orch.mission_clock.sim_elapsed_s
            for op, n in list(self._apron.active):
                state = self.orch.drones[n].state
                if op == 'LAUNCH' and not self._asee_airborne(n):
                    self._asee_cancel_ground_launch(n)
                elif op == 'LAUNCH':
                    if self._asee_on_pad_column(n):
                        deadline = now + max(0., self._asee_battery(n, now))
                        self._apron.convert_launch_to_landing(n, now, deadline, self.order.index(n))
                        self._event('apron_recovery_conversion', vehicle=n)
                    else:
                        self._apron.release_launch_for_recovery(n)
            for op, n in list(self._apron.pending):
                if op == 'LAUNCH':
                    self._apron.cancel_pending(op, n)
            self._asee_initial_pending.clear()
            self.launching.clear()
            self._asee_queue = [n for n in self.order if
                                (n in self._apron.recovery_priority or
                                 getattr(self.orch.drones[n].state, 'armed', False) or
                                 getattr(self.orch.drones[n].state, 'in_air', False) or
                                 getattr(self.orch.drones[n].state, 'relative_altitude_m', 0.) > .5)]
            for op, n in list(self._apron.pending):
                if op == 'LANDING' and n not in self._asee_queue:
                    self._apron.cancel_pending(op, n)
                elif op == 'LANDING' and n not in self._apron.recovery_priority:
                    self._apron.cancel_pending(op, n)
                    deadline = now + max(0., self._asee_battery(n, now))
                    self._apron.request(op, n, now, deadline, self.order.index(n))
            self._asee_queue.sort(key=lambda n: (n not in self._apron.recovery_priority,
                                                 self._asee_arc(self._position(n)), self.order.index(n)))
            self._asee_recovery_arcs = {}
            self._asee_last_landing_s = now
            self._asee_recovery_stall_retries = 0
            self.active = list(self._asee_queue)
            self.launched.update(self._asee_queue)
            now = self.orch.mission_clock.sim_elapsed_s
            self._asee_landing_deadlines = {n: (now, now + 120.) for op, n in self._apron.active if op == 'LANDING'}
            self._asee_route_index = {}
            self._asee_landing = None
            self._asee_relaunch = None
            self._asee_set_state('ROTATING')
            while self.asee_state != 'RECOVERED':
                self.orch.mission_clock.update()
                failure = await self._asee_tick(self.orch.mission_clock.sim_elapsed_s)
                if failure:
                    return False
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            confirmed = await self._confirm([n for n in self.order if n in self.launched])
            self.failure = prior_failure
            return confirmed
        if self.cfg.concurrent_returns:
            import asyncio
            while self._return_state and not self.failure:
                await self._service_concurrent_returns(self.orch.mission_clock.sim_elapsed_s)
                tasks = list(self._routing_tasks.values())
                if self._landing_task is not None:
                    tasks.append(self._landing_task)
                if not tasks:
                    break
                await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            if self._routing_tasks:
                await asyncio.gather(*self._routing_tasks.values())
            if self._landing_task is not None:
                await self._landing_task
            if self._return_state:
                return False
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

    def _asee_resortie_plan(self):
        """Conservatively check a fresh capped fleet with the existing recovery predictor."""
        budget = self.orch.search_sweep.max_search_sim_s
        decision = dict(allowed=False, reason=None, frontier=self.sweep_y,
                        predicted_formation=None, predicted_trigger=None, budget=budget)

        def refuse(reason):
            decision['reason'] = reason
            self._event('resortie_decision', **decision)
            return None

        if not getattr(self.cfg, 'asee_mode', False):
            return refuse('asee_disabled')
        if not self._asee_deployment_capped:
            return refuse('deployment_not_capped')
        if self._asee_sortie >= 2:
            return refuse('sortie_limit')
        if self.sweep_y >= 475.:
            return refuse('sweep_complete')
        if self._asee_first_formation_duration is None:
            return refuse('formation_duration_unknown')
        if self.failure:
            return refuse('executor_failure')
        if self.orch._progress_stopped():
            return refuse('progress_stopped')
        if self.orch._staged_live_guard():
            return refuse('live_guard')
        tolerance = getattr(getattr(self.orch, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
        for n in self.order:
            state = self.orch.drones[n].state
            if (state.armed or state.in_air or getattr(state, 'relative_altitude_m', 0.) > .5
                    or self.orch._recovery_ground_status(n) != 'ON_PAD'
                    or math.dist(self._position(n)[:2], self.identities[n].pad[:2]) > tolerance):
                return refuse('fleet_not_recovered_on_pads')
        from uavx.flight.asee_lchain import l_slots, mouth_point
        now = self.orch.mission_clock.sim_elapsed_s
        formation = now + self._asee_first_formation_duration
        decision['predicted_formation'] = formation
        test_time = formation + 60.
        slots = l_slots(self.sweep_y)
        entries = []
        for n in (self._asee_partial_order or self._asee_launch_order[:ASEE_MIN_FLEET]):
            i = self._asee_initial_slot_index(n)
            arc = self._asee_arc(slots[i])
            mouth = mouth_point(self.identities[n].pad[1])
            distance = max(0., arc - self._asee_arc(mouth)) + math.dist(mouth, self.identities[n].pad[:2])
            entries.append((arc, self.order.index(n), dict(vehicle=n, start_s=now + max(0., self.starts.get(n, self._asee_sortie_started or 0.) - (self._asee_sortie_started or 0.)),
                           transit_s=distance / min(5., self.cfg.max_speed_mps))))
        entries.sort(key=lambda e: (e[0], e[1]))
        battery = self.orch.config.safety.battery
        predictions, makespan = predict_ordered_recovery([e[2] for e in entries], test_time,
            endurance=battery.uav_max_flight_time_s,
            reserve=max(.25, self.orch.search_sweep.endurance_reserve_fraction),
            critical=max(.20, battery.critical_rth_percent / 100), inflation=self.cfg.recovery_inflation)
        lead = ASEE_TRIGGER_LEAD_S
        if not predictions:
            return refuse('no_recovery_prediction')
        margin = min(p['slack'] for p in predictions) - lead
        trigger = test_time + margin
        decision['predicted_trigger'] = trigger
        if margin < 0.:
            return refuse('insufficient_recovery_margin')
        if budget <= 0. or trigger + makespan + lead > budget:
            return refuse('insufficient_budget')
        # A modeled pack can be reset only when the underlying fresh battery
        # telemetry confirms a full pack after own-pad recovery.
        from uavx.flight.ardupilot_async_backend import LINK_FRESH_WALL_S
        for n in self.launched:
            drone = self.orch.drones[n]
            raw = getattr(getattr(getattr(drone, 'iface', None), 'telemetry', None), 'battery_percentage',
                          getattr(drone.state, 'battery_percentage', None))
            age = getattr(drone, 'rx_age_s', lambda _: None)('battery')
            if (age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S
                    or not isinstance(raw, (int, float)) or not math.isfinite(raw) or raw < 99.):
                return refuse('recharge_unconfirmed')
        decision.update(allowed=True, reason='eligible')
        self._event('resortie_decision', **decision)
        return dict(frontier=self.sweep_y, predicted_formation=formation, predicted_trigger=trigger)

    def _asee_prepare_resortie(self, plan=None):
        plan = plan or self._asee_resortie_plan()
        if plan is None:
            return False
        for n in self.launched:
            drone = self.orch.drones[n]
            model = getattr(drone, 'endurance', None)
            if model is not None:
                model.airborne_sim_s = 0.
                model._last_sim = getattr(getattr(drone, 'iface', None), 'autopilot_time_s', None)
                drone.iface.modelled_battery_pct = model.remaining_pct
            drone.state.battery_percentage = 100.
            self._event('resortie_recharged', vehicle=n)
        self._event('resortie_start', **plan)
        self._asee_sortie2_frontier = plan['frontier']
        self._asee_sortie2_count = len(self._asee_partial_order or self.active)
        self._asee_sortie += 1
        self._asee_sortie_started = self.orch.mission_clock.sim_elapsed_s
        self.finishing = False
        self._asee_final = False
        self._asee_deadline_stop = False
        self._formation_complete = False
        self._asee_deployment_capped = False
        self._asee_partial_order = None
        self._asee_assembly_verified = False
        self._asee_slot_assignments.clear()
        self._asee_frontier_routes.clear()
        self._asee_sortie2_paths.clear()
        self._asee_slot_fallback = False
        self._asee_clearance_wait.clear()
        self._asee_launch_holds.clear()
        self._asee_vertex_visits.clear()
        self._asee_vertex_holds.clear()
        self._asee_wait_for.clear()
        self._asee_cycle_yields.clear()
        self._asee_stall_since.clear()
        self._asee_stall_reason.clear()
        self._asee_initial_admitted.clear()
        self._asee_initial_pending.clear()
        self._asee_initial_tasks.clear()
        self._asee_in_slot.clear()
        self._asee_charged.clear()
        self._asee_queue.clear()
        self._asee_route_index.clear()
        self._asee_landing_deadlines.clear()
        self._asee_aborting.clear()
        self._deadline_deferred.clear()
        self._deferred_on_pad.clear()
        self._launch_admitted_at.clear()
        self.starts.clear()
        self.launched.clear()
        self.active.clear()
        self._asee_last_launch = self._asee_last_takeoff = -math.inf
        self._asee_sweep_tick = None
        self.asee_state = 'ASSEMBLING'
        self.orch._asee_recovery_owned = False
        return True

    async def run(self) -> str:
        # Keep all sorties within one orchestrator-owned mission.
        while True:
            reason = await self._run_sortie()
            if reason is not None:
                return reason

    async def _run_sortie(self):
        import asyncio
        reason = 'COMPLETED'
        self._set_phase('INITIAL_DEPLOYMENT')
        self.orch._mission_phase = 'SEARCH'
        self.battery_rotation_requests = set()
        self.orch._active_chain_executor = self
        if self._asee_sortie_started is None:
            self._asee_sortie_started = self.orch.mission_clock.sim_elapsed_s
        try:
            if getattr(self.cfg, "asee_mode", False):
                from uavx.flight.asee_lchain import l_slots
                from uavx.flight.asee_feasibility import evaluate
                if len(self.order) != 14 or not self._asee_mapping_valid:
                    self._event('FORMATION_INFEASIBLE', limiting_constraint='fleet_or_slot_map', worst_slot=None, min_margin=None, T=None)
                    self.failure = 'FORMATION_INFEASIBLE'
                    return self.failure
                result = evaluate([self.order.index(n) for n in self._asee_launch_order],
                                  [self.identities[n].pad[:2] for n in self.order])
                margins = result['margins_at_T']
                worst = min(margins, key=margins.get)
                if result['R_max'] is None:
                    self._event('FORMATION_INFEASIBLE', limiting_constraint='individual_deadline', worst_slot=worst,
                                min_margin=margins[worst], T=result['T'])
                    self.failure = 'FORMATION_INFEASIBLE'
                    return self.failure
                from uavx.flight.asee_lchain import launch_route
                self._asee_vertices = ({n: launch_route(
                    i, self.identities[n].pad[1], l_slots(self.sweep_y)[i])[:-1]
                    for i, n in enumerate(self.order)} if self._asee_sortie == 1 else {})
                self._event('ASEE_PREFLIGHT', T=result['T'], R_max=result['R_max'],
                            window=result['search_window'], min_margin=margins[worst])
                slots = [(*p, self.cfg.altitude_m) for p in l_slots(self.sweep_y)][:len(self.order)]
                self._asee_capped_slotting = True
                self._event("asee_state", state="ASSEMBLING")
            else:
                slots = self._slots(len(self.order))
            self._initial_launch = True
            launch_tasks = []
            initial_refused = False
            deadline_stop = False

            async def monitor_launch_separation():
                nonlocal deadline_stop
                last_asee_tick = -math.inf
                while True:
                    if getattr(self.cfg, 'asee_mode', False):
                        self.orch.mission_clock.update()
                        now = self.orch.mission_clock.sim_elapsed_s
                        if not deadline_stop and now - last_asee_tick >= 1.:
                            last_asee_tick = now
                            failure = await self._asee_tick(now)
                            if failure == 'deadline_recovery_start':
                                deadline_stop = True
                                self._asee_deadline_stop = True
                                deadline_triggered.set()
                            elif failure:
                                self.failure = failure
                                return
                    else:
                        await self._hold_separation()
                    await asyncio.sleep(min(self.orch._tick_s(), .2))

            deadline_triggered = asyncio.Event()
            supervisor = (asyncio.create_task(self._asee_deadline_supervisor(deadline_triggered))
                          if getattr(self.cfg, 'asee_mode', False) else None)
            monitor = asyncio.create_task(monitor_launch_separation())
            try:
                launch_order = self._asee_launch_order if getattr(self.cfg, "asee_mode", False) else self.order
                for name in launch_order:
                    target_index = (self._asee_initial_slot_index(name)
                                    if getattr(self.cfg, "asee_mode", False) else self.order.index(name))
                    target = slots[target_index]
                    if self.orch._progress_stopped():
                        reason = self.orch._stop_request or 'STOPPED'
                        break
                    while True:
                        if getattr(self.cfg, 'asee_mode', False) and not self._asee_launch_deadline_ok(
                                name, self.orch.mission_clock.sim_elapsed_s):
                            deadline_stop = True
                            break
                        if self._launch_window_available(name):
                            break
                        if getattr(self.cfg, 'asee_mode', False) and self.asee_state == 'ROTATING':
                            self._apron.cancel_pending('LAUNCH', name)
                            self._event('launch_deferred_for_recovery', vehicle=name)
                            initial_refused = True
                            deadline_stop = True
                            break
                        if self.orch._progress_stopped() or self.failure or deadline_stop or deadline_triggered.is_set():
                            break
                        await asyncio.sleep(min(self.orch._tick_s(), .2))
                    if self.orch._progress_stopped() or self.failure or initial_refused or deadline_stop or deadline_triggered.is_set():
                        break
                    if (not getattr(self.cfg, "asee_mode", False) and self.cfg.max_concurrent_launches > 1
                            and self._return_pending()):
                        now = self.orch.mission_clock.sim_elapsed_s
                        self._deployment_admission_refused(now, self._execution_slack(now, airborne_only=True), None)
                        for pending in self.order[self.order.index(name):]:
                            self._event('deployment_state', vehicle=pending, state='refused', reason='return')
                        initial_refused = True
                        break
                    now = self.orch.mission_clock.sim_elapsed_s
                    if getattr(self.cfg, "asee_mode", False):
                        while not deadline_stop and not deadline_triggered.is_set() and now - self._asee_last_launch < max(15., self.cfg.launch_spacing_s):
                            await self.orch._hop_safety_tick()
                            if self.orch._progress_stopped() or self.orch._staged_live_guard():
                                break
                            await asyncio.sleep(min(self.orch._tick_s(), .2))
                            self.orch.mission_clock.update()
                            now = self.orch.mission_clock.sim_elapsed_s
                        if self.orch._progress_stopped() or self.orch._staged_live_guard():
                            reason = "CHAIN_LIVE_GUARD"
                            break
                        if deadline_stop or deadline_triggered.is_set() or not self._asee_launch_deadline_ok(name, now):
                            self._apron.cancel_unstarted('LAUNCH', name)
                            deadline_stop = True
                            break
                        if not self._asee_reserve_ok(now):
                            self._apron.cancel_unstarted('LAUNCH', name)
                            deadline_stop = True
                            initial_refused = True
                            break
                        if not self._asee_coverage_admit(name, now):
                            self._apron.cancel_unstarted('LAUNCH', name)
                            break
                        if self._asee_launch_order.index(name) >= (self._asee_sortie2_count if self._asee_sortie >= 2 else min(len(self.order), (ASEE_MIN_FLEET if getattr(self.cfg, "asee_fleet_size", 8) == 8 else self.cfg.asee_fleet_size))):
                            self._asee_deployment_capped = True
                            self._apron.cancel_unstarted('LAUNCH', name)
                            self._event('deployment_capped', n=len(self._asee_initial_admitted),
                                        reason='planned_fleet_size')
                            break
                        fallback_before = self._asee_slot_fallback
                        while self._asee_capped_slotting and not self._asee_admit_clear_route(name):
                            await self.orch._hop_safety_tick()
                            await self._hold_separation()
                            await asyncio.sleep(min(self.orch._tick_s(), .2))
                            self.orch.mission_clock.update()
                            now = self.orch.mission_clock.sim_elapsed_s
                            if (self.orch._progress_stopped() or self.orch._staged_live_guard()
                                    or deadline_stop or deadline_triggered.is_set()
                                    or not self._asee_launch_deadline_ok(name, now)
                                    or not self._asee_reserve_ok(now)
                                    or not self._asee_coverage_admit(name, now)):
                                self._apron.cancel_unstarted('LAUNCH', name)
                                initial_refused = True
                                break
                        if initial_refused:
                            break
                        if (self._asee_slot_fallback != fallback_before and
                                (not self._asee_launch_deadline_ok(name, now) or
                                 not self._asee_coverage_admit(name, now))):
                            self._apron.cancel_unstarted('LAUNCH', name)
                            initial_refused = True
                            break
                        target_index = self._asee_initial_slot_index(name)
                        if self._asee_sortie >= 2:
                            from uavx.flight.asee_lchain import holding_slot
                            target = (*holding_slot(target_index, 1), self.cfg.altitude_m)
                        else:
                            target = (*l_slots(self.sweep_y)[target_index], self.cfg.altitude_m)
                        self._asee_last_launch = now
                    slack = (math.inf if getattr(self.cfg, "asee_mode", False) else
                             self._execution_slack(now, (name, now, target)))
                    if slack < self.cfg.rotation_lead_s:
                        self._launch_capped(name, now, slack, (name, now, target))
                        for pending in self.order[self.order.index(name):]:
                            self._event('deployment_state', vehicle=pending, state='refused', reason='slack')
                        initial_refused = True
                        break
                    self._climb_releases[name] = asyncio.Event()
                    self._launch_targets[name] = target
                    self._launch_admitted_at[name] = now
                    self._event('deployment_state', vehicle=name, state='admitted')
                    self._asee_initial_pending.add(name)
                    self._asee_initial_admitted.add(name)
                    task = asyncio.create_task(self._launch_one(name, target))
                    self._asee_initial_tasks[name] = task
                    launch_tasks.append((name, task))
                    task.add_done_callback(lambda done, n=name: self._asee_initial_pending.discard(n))
                    task.add_done_callback(lambda done, n=name: self._climb_releases[n].set()
                                           if n in self._climb_releases else None)
                    if self.cfg.max_concurrent_launches == 1 and not getattr(self.cfg, "asee_mode", False):
                        release = asyncio.create_task(self._climb_releases[name].wait())
                        try:
                            await asyncio.wait((task, release), return_when=asyncio.FIRST_COMPLETED)
                        finally:
                            release.cancel()
                            await asyncio.gather(release, return_exceptions=True)
                    else:
                        await asyncio.sleep(0)
                    if task.done() and not task.cancelled() and not task.result() and name not in self._deadline_deferred:
                        reason = self.orch._stop_request or 'CHAIN_LAUNCH_FAILED'
                        break
                gather = asyncio.gather(*(task for _, task in launch_tasks), return_exceptions=True)
                if supervisor is not None:
                    trigger_wait = asyncio.create_task(deadline_triggered.wait())
                    await asyncio.wait((gather, trigger_wait), return_when=asyncio.FIRST_COMPLETED)
                    if deadline_triggered.is_set():
                        deadline_stop = True
                        from uavx.flight.command_delivery import Owner
                        for name, task in launch_tasks:
                            if task.done():
                                continue
                            state = self.orch.drones[name].state
                            started = self._asee_airborne(name)
                            if not started:
                                self._asee_cancel_ground_launch(name)
                                task.cancel()
                            elif self._asee_on_pad_column(name):
                                # Transfer ownership before stopping the outbound worker.
                                now = self.orch.mission_clock.sim_elapsed_s
                                deadline = now + max(0., self._asee_battery(name, now))
                                if self._apron.convert_launch_to_landing(name, now, deadline, self.order.index(name)):
                                    self._event('apron_recovery_conversion', vehicle=name)
                                task.cancel()
                            else:
                                # Transfer the aircraft to recovery before stopping its
                                # worker; final recovery orders it by measured arc.
                                if name not in self._asee_queue:
                                    self._asee_queue.append(name)
                                task.cancel()
                        await asyncio.gather(*(task for _, task in launch_tasks), return_exceptions=True)
                        for name, task in launch_tasks:
                            state = self.orch.drones[name].state
                            if self._asee_airborne(name):
                                self._deadline_deferred.add(name)
                                if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                                    self.failure = 'CHAIN_COMMAND_FAILED'
                            else:
                                self._asee_cancel_ground_launch(name)
                        for op, name in list(self._apron.pending):
                            if op == 'LAUNCH':
                                self._apron.cancel_pending(op, name)
                    trigger_wait.cancel()
                    await asyncio.gather(trigger_wait, return_exceptions=True)
                results = await gather
                for (name, _), launched in zip(launch_tasks, results):
                    if (isinstance(launched, BaseException) or not launched) and name not in self._deadline_deferred and name not in self._asee_aborting and name not in self._asee_charged:
                        reason = self.orch._stop_request or 'CHAIN_LAUNCH_FAILED'
                if getattr(self.cfg, 'asee_mode', False) and not deadline_stop and reason == 'COMPLETED':
                    if self._asee_sortie < 2:
                        self._asee_assign_partial_slots()
                    self._asee_deployment_capped = True
                if self._asee_sortie < 2:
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
                    self._launch_admitted_at.pop(name, None)
            self._initial_launch = False
            # Recover interrupted airborne legs to their own pads. A vehicle
            # deferred before arming remains eligible for a later launch.
            from uavx.flight.command_delivery import Owner
            for name in self.order:
                if name not in self._deadline_deferred or name in self._asee_aborting or name in self._asee_charged:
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
            if supervisor is not None and deadline_triggered.is_set():
                deadline_stop = True
            if deadline_stop and reason == 'COMPLETED':
                reason = 'deadline_recovery_start'
            if initial_refused and not getattr(self.cfg, 'asee_mode', False) and reason == 'COMPLETED' and not self.orch._progress_stopped():
                self._launch_worker = asyncio.create_task(self._run_launch_worker())
            search_start = None
            if not self.active and not self.opening_sweep_done:
                self.opening_sweep_done = True
                self._event('opening_sweep_complete', sweep_y=self.sweep_y)
            if not self.active and reason == 'COMPLETED' and self._launch_worker is None:
                reason = 'CHAIN_NO_VEHICLES'
            coverage = getattr(self.orch, 'frame_coverage', None)
            coverage_total = (coverage.stats()['cells_total'] if coverage is not None
                              and hasattr(coverage, 'last') else None)
            last_tick = -math.inf
            while reason == 'COMPLETED':
                self.orch.mission_clock.update()
                now = self.orch.mission_clock.sim_elapsed_s
                if (getattr(self.cfg, 'asee_mode', False) and self._asee_deployment_capped
                        and ((self._asee_sortie < 2 and self.sweep_y >= 475.) or
                             (self._asee_sortie >= 2 and self.asee_state == 'STEADY'
                              and self.sweep_y <= self._asee_sortie2_frontier))):
                    self.opening_sweep_done = True
                    self._event('opening_sweep_complete', sweep_y=self.sweep_y)
                    break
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
                    if supervisor is not None:
                        tick_task = asyncio.create_task(self._tick(now))
                        trigger_wait = asyncio.create_task(deadline_triggered.wait())
                        await asyncio.wait((tick_task, trigger_wait), return_when=asyncio.FIRST_COMPLETED)
                        if deadline_triggered.is_set():
                            tick_task.cancel()
                            await asyncio.gather(tick_task, return_exceptions=True)
                            reason = 'deadline_recovery_start'
                        else:
                            reason = await tick_task or 'COMPLETED'
                        trigger_wait.cancel()
                        await asyncio.gather(trigger_wait, return_exceptions=True)
                    else:
                        reason = await self._tick(now) or 'COMPLETED'
                await asyncio.sleep(min(self.orch._tick_s(), .2))
        except Exception as exc:
            reason = 'CHAIN_EXECUTION_FAILED'
            self._event('execution_error', error=repr(exc))
        finally:
            if 'supervisor' in locals() and supervisor is not None:
                supervisor.cancel()
                await asyncio.gather(supervisor, return_exceptions=True)
                if deadline_triggered.is_set() and reason == 'COMPLETED':
                    reason = 'deadline_recovery_start'
            loop_reason = reason
            self._event('loop_exit', reason=loop_reason)
            self.finishing = True
            for task in (*self._asee_aborting.values(), self._asee_landing, self._asee_relaunch):
                if task is not None and not task.done():
                    task.cancel()
            await asyncio.gather(*(t for t in (*self._asee_aborting.values(), self._asee_landing, self._asee_relaunch) if t is not None),
                                 return_exceptions=True)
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
            if getattr(self.cfg, 'asee_mode', False) and self._asee_deadline_stop:
                from uavx.flight.command_delivery import Owner
                for name in self.order:
                    state = self.orch.drones[name].state
                    if (getattr(state, 'armed', False) or getattr(state, 'in_air', False)
                            or getattr(state, 'relative_altitude_m', 0.) > .5):
                        if not await self.orch._dispatch(name, 'hold', Owner.MISSION):
                            self.failure = 'CHAIN_COMMAND_FAILED'
            self.orch._mission_phase = 'RECOVERY'
            if getattr(self.cfg, 'asee_mode', False):
                self.orch._asee_recovery_owned = True
            self.orch._active_chain_executor = None
            recovered = await self._recover_all()
            if not recovered:
                reason = self.failure or 'RECOVERY_UNCONFIRMED'
            elif self.failure and reason == 'COMPLETED':
                reason = self.failure
        if not recovered and loop_reason == 'deadline_recovery_start' and getattr(self.cfg, 'asee_mode', False):
            self._event('resortie_decision', allowed=False, reason='recovery_unconfirmed',
                        frontier=self.sweep_y, predicted_formation=None, predicted_trigger=None,
                        budget=self.orch.search_sweep.max_search_sim_s)
        plan = self._asee_resortie_plan() if recovered and reason == 'deadline_recovery_start' else None
        if plan:
            self._asee_prepare_resortie(plan)
            return None
        self._event('termination', reason=reason, loop_reason=loop_reason)
        return reason
