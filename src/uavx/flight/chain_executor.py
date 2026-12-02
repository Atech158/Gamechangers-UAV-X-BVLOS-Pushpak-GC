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
        self.starts = {}
        self.next_index = 0
        self.sweep_y = geometry.bounds[2]
        self.direction = 1
        self.in_transit = None
        self.rotation_task = None
        self.failure = None
        self.finishing = False
        self.cycle_s = cfg.rotation_cycle_estimate_s
        self.campaign_cfg = CampaignConfig()
        self.campaign = {v.name: CampaignVehicle(v.name, v.sysid) for v in identities}
        self._last_tick = None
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

    async def _launch_one(self, name, target):
        import time
        from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
        if not self._allowed(target) or self.orch._progress_stopped():
            return False
        entry = self.orch._wave_fanout_schedule().get(name)
        if entry is None:
            self._event('launch_refused', vehicle=name, reason='missing fanout route')
            return False
        points = list(entry.trajectory.points)
        if points[-1].position != target:
            end = points[-1]
            points.append(TimedPoint(end.time_s + max(1.0, math.dist(end.position, target) /
                                                      min(5.0, self.cfg.max_speed_mps)), target))
        trajectory = Trajectory(name, entry.role, entry.trajectory.kind, tuple(points))
        single = ScheduledLaunch(entry.order, entry.role, trajectory, 0.0)
        self.launched.add(name)  # a failed launch may still be airborne
        self.orch._fanout_launch_started = True
        ok = await self.orch._fly_fanout_vehicle(name, single, time.monotonic())
        if ok:
            ok = await self.orch._fanout_wait_at(name, target, self.orch.fleet_safety_cfg.climb_timeout_wall_s,
                                                 tolerance_m=self.cfg.slot_tolerance_m)
        if ok:
            if name not in self.active:
                self.active.append(name)
                self.active.sort(key=self.order.index)
            self.starts[name] = self.orch.mission_clock.sim_elapsed_s
        self._event('launch', vehicle=name, success=bool(ok))
        return bool(ok)

    async def _move_chain(self, dt=1.0, advance=True):
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner
        names = list(self.active)
        if not names:
            return False
        positions = [self._position(n) for n in names]
        holds, closest = measured_separation_holds(positions, self.orch.config.safety.min_separation_m)
        if holds:
            for index in sorted(holds):
                if self.orch._commandable(names[index])[0]:
                    await self.orch._dispatch(names[index], 'hold', Owner.MISSION)
            self._event('separation_hold', vehicles=[names[i] for i in sorted(holds)], distance_m=closest)
            return False
        if self.in_transit in names:
            return False
        slots = self._slots(len(names))
        settled = all(math.dist(p, t) <= self.cfg.slot_tolerance_m for p, t in zip(positions, slots))
        if advance and settled and self.in_transit is None:
            ymin, ymax = self.geometry.bounds[2:]
            proposed = self.sweep_y + self.direction * min(1.0, max(0.0, dt)) * self.cfg.sweep_speed_mps
            if proposed >= ymax:
                proposed, self.direction = ymax, -1
            elif proposed <= ymin:
                proposed, self.direction = ymin, 1
            self.sweep_y = proposed
            slots = self._slots(len(names))
        # Root-first dispatch supports re-spacing after a member leaves.
        for name, pos, target in zip(names, positions, slots):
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
                lat, lon = local_xy_to_gps(*next_pose[:2])
                if not await self.orch._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, next_pose[2]):
                    self.failure = 'CHAIN_COMMAND_FAILED'
                    return False
                if self.in_transit is not None:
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
        import asyncio
        from uavx.mission_campaign import refresh_charge
        started = self.orch.mission_clock.sim_elapsed_s
        self.in_transit = name
        try:
            await self.orch._recover_fanout_search_tiered([name])
            if not await self._confirm([name]):
                self.failure = 'RECOVERY_UNCONFIRMED'
                return
            self.active.remove(name)
            vehicle = self.campaign[name]
            now = self.orch.mission_clock.sim_elapsed_s
            vehicle.sorties += 1
            vehicle.flown_since_charge_s += max(0.0, now - self.starts[name])
            vehicle.ready_at_sim_s = now + self.campaign_cfg.turnaround_s + self.campaign_cfg.recharge_full_s
            self._event('landed', vehicle=name, ready_at_sim_s=vehicle.ready_at_sim_s)
            while not self.finishing and not self.orch._progress_stopped() and not self.failure:
                now = self.orch.mission_clock.sim_elapsed_s
                refresh_charge(self.campaign_cfg, vehicle, now)
                if vehicle.flown_since_charge_s == 0:
                    break
                await asyncio.sleep(min(self.orch._tick_s(), .2))
            if self.finishing or self.orch._progress_stopped() or self.failure:
                return
            index = self.order.index(name)
            target = self._slots(len(self.active) + 1)[sum(self.order.index(n) < index for n in self.active)]
            if not await self._launch_one(name, target):
                self.failure = 'CHAIN_RELAUNCH_FAILED'
            self.cycle_s = max(self.cycle_s, self.orch.mission_clock.sim_elapsed_s - started)
            self.next_index = (index + 1) % len(self.order)
        finally:
            self.in_transit = None

    async def _tick(self, now):
        await self.orch._hop_safety_tick()
        self.orch._comms_now_s = now
        self.orch.route_dtn_packets_and_process_acks(now)
        if getattr(self.orch, '_reporting_task', None) is None:
            self.orch._reporting_tick()
        if self.orch._progress_stopped():
            return self.orch._stop_request or 'STOPPED'
        problem = self.orch._staged_live_guard()
        if problem:
            # Apply measured-separation holds before stopping on a live-guard violation.
            await self._move_chain(0.0, advance=False)
            self._event('live_guard', reason=str(problem))
            return 'CHAIN_LIVE_GUARD'
        dt = 1.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now
        await self._move_chain(dt)
        if self.failure:
            return self.failure
        if self.rotation_task is not None and self.rotation_task.done():
            await self.rotation_task
            self.rotation_task = None
        if self.active and self.rotation_task is None:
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
            if choice.index is not None:
                import asyncio
                self.in_transit = self.active[choice.index]
                self.rotation_task = asyncio.create_task(self._rotate_one(self.in_transit))
                self._event('rotation', vehicle=self.in_transit, reason=choice.reason)
        return None

    async def _recover_all(self):
        names = [n for n in self.order if n in self.launched]
        if names:
            await self.orch._recover_fanout_search_tiered(names)
            if not await self._confirm(names):
                return False
        return True

    async def run(self) -> str:
        import asyncio
        reason = 'COMPLETED'
        self.orch._mission_phase = 'SEARCH'
        try:
            slots = self._slots(len(self.order))
            for name, target in zip(self.order, slots):
                if self.orch._progress_stopped():
                    reason = self.orch._stop_request or 'STOPPED'
                    break
                await self._launch_one(name, target)
            if not self.active and reason == 'COMPLETED':
                reason = 'CHAIN_NO_VEHICLES'
            last_tick = -math.inf
            while (self.active or self.rotation_task is not None) and reason == 'COMPLETED':
                self.orch.mission_clock.update()
                now = self.orch.mission_clock.sim_elapsed_s
                if now >= self.orch.search_sweep.max_search_sim_s:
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
            if not await self._recover_all():
                reason = 'RECOVERY_UNCONFIRMED'
            self._event('termination', reason=reason)
        return reason
