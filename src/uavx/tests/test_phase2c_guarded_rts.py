"""
Phase 2C: guarded return-to-spawn (flight-safety hardening) and sim-time-aware timeouts.

All tests are MOCKED: a kinematic fake autopilot on a simulated clock (autopilot time advances
at a configurable real-time factor) stands in for ArduPilot SITL. They prove the decision logic,
not flight; live evidence is in phase_reports/phase_2C/.
"""

from __future__ import annotations

import asyncio
import math
import threading
from types import SimpleNamespace

import pytest

from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.flight.guarded_rts import (
    GuardedReturnToSpawn,
    RtsOutcome,
    RtsPolicy,
    SafeLandingZone,
    safe_zone_from_manifest,
)
from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.flight.uavsim_adapter import UAVSimVehicle
from uavx.flight.uavsim_binding import load_uavsim_manifest

SPAWN = (-356.0, -15.0, 0.195)
GROUND = 0.19
ZONE = SafeLandingZone(min_x=-365.0, max_x=-260.0, min_y=-250.0, max_y=250.0)
LIVE_RTF = 0.155  # measured in the Phase 2C live run


class Aborted(RuntimeError):
    pass


class KinematicAutopilot:
    """Fake ArduPilotFlightInterface: GUIDED position targets, LAND descent, auto-disarm, scripted faults."""

    def __init__(self, enu=(0.0, 0.0, 20.0), mode="GUIDED", armed=True, rtf=LIVE_RTF,
                 speed_mps=5.0, battery=80.0):
        self.uav_id = "kin"
        self.truth = list(enu)
        self.mode, self.armed = mode, armed
        self.rtf, self.speed = rtf, speed_mps
        self.wall = 1000.0
        self.sim = 50.0
        self.target = None
        self.telemetry = UAVTelemetryState(uav_id="kin")
        self.telemetry.battery_percentage = battery
        self.autopilot_time_s = None
        self.position_received = False
        self.link_up = True
        self.stuck_until_sim = -1.0       # no horizontal/vertical motion before this autopilot time
        self.crawl_mps = None             # override speed (slow progress)
        self.land_stuck = False
        self.auto_disarm = True
        self.reject_land = False
        self.events = []                  # (autopilot_time, fn)
        self.setpoints, self.mode_requests, self.disarms = [], [], []
        self.abort = threading.Event()
        self.ticks = 0
        self.poll_telemetry()

    # clocks for the procedure
    def wall_clock(self):
        return self.wall

    def make(self, return_alt=20.0, zone=ZONE, policy=None):
        return GuardedReturnToSpawn(self, SPAWN, return_alt, safe_zone=zone, policy=policy,
                                    wall_clock=self.wall_clock, epoch_clock=self.wall_clock)

    # adapter surface
    def poll_telemetry(self, timeout_s=0.1):
        for ev in [e for e in self.events if e[0] <= self.sim]:
            self.events.remove(ev)
            ev[1](self)
        if self.link_up:
            t = self.telemetry
            t.local_x_m, t.local_y_m, t.local_z_m = self.truth
            t.relative_altitude_m = self.truth[2]
            t.flight_mode, t.armed = self.mode, self.armed
            t.last_position_update_s = self.wall
            self.autopilot_time_s = self.sim
            self.position_received = True
        return self.telemetry

    def send_position_target_enu(self, e, n, u, yaw_deg=None):
        self.setpoints.append((self.sim, (e, n, u)))
        if self.mode == "GUIDED" and self.link_up:
            self.target = (e, n, u)
        return True

    def set_mode(self, mode, timeout_s=15.0):
        self.mode_requests.append(mode)
        if mode == "LAND" and self.reject_land:
            return False
        self.mode = mode
        self.poll_telemetry()
        return True

    def disarm(self, force=False):
        self.disarms.append((self.truth[2], force))
        if self.truth[2] <= GROUND + 0.05:
            self.armed = False
        return not self.armed

    def _sleep(self, seconds):
        if self.abort.is_set():
            raise Aborted("abort")
        self.ticks += 1
        if self.ticks > 200000:
            raise AssertionError("procedure did not terminate")
        self.wall += seconds
        dt = seconds * self.rtf
        self.sim += dt
        if not self.armed:
            return
        if self.mode == "GUIDED" and self.target and self.sim >= self.stuck_until_sim:
            v = self.crawl_mps if self.crawl_mps is not None else self.speed
            d = [self.target[i] - self.truth[i] for i in range(3)]
            n = math.sqrt(sum(c * c for c in d))
            step = min(n, v * dt)
            if n > 1e-9:
                self.truth = [self.truth[i] + d[i] / n * step for i in range(3)]
        elif self.mode == "LAND" and not self.land_stuck:
            self.truth[2] = max(GROUND, self.truth[2] - 0.5 * dt)
            if self.truth[2] <= GROUND and self.auto_disarm:
                self.armed = False


def assert_never_rtl(ap):
    assert not {"RTL", "SMART_RTL", "GUIDED"} & set(ap.mode_requests), ap.mode_requests


# =============================================================================
# Nominal behaviour
# =============================================================================

def test_nominal_return_under_slow_simulation_lands_at_spawn():
    """At RTF 0.155 the old wall-clock budgets expire; autopilot-time budgets do not."""
    ap = KinematicAutopilot(enu=(-290.0, 15.0, 20.0))
    res = ap.make().run()
    assert res.outcome == RtsOutcome.LANDED_AT_SPAWN and res.ok
    assert ap.mode_requests == ["LAND"]
    assert_never_rtl(ap)
    assert not ap.armed and math.hypot(ap.truth[0] - SPAWN[0], ap.truth[1] - SPAWN[1]) <= 2.0
    assert ap.wall - 1000.0 > 90.0, "scenario must exceed the legacy 90 s wall-clock budget"


def test_low_vehicle_climbs_in_place_before_transit():
    ap = KinematicAutopilot(enu=(-100.0, 0.0, 8.0))
    rts = ap.make(return_alt=20.0)
    assert rts.run().outcome == RtsOutcome.LANDED_AT_SPAWN
    first = ap.setpoints[0][1]
    assert first == pytest.approx((-100.0, 0.0, 20.0)), "first leg is a vertical climb over the current position"
    assert [p for p, _ in rts.events][:2] == ["climb", "climb"]


# =============================================================================
# Transit timeout / failed navigation
# =============================================================================

def test_transit_timeout_on_open_ground_lands_in_place():
    ap = KinematicAutopilot(enu=(-300.0, 0.0, 20.0))
    ap.crawl_mps = 0.1  # progressing, but too slowly for the budget
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_SAFE_ZONE and not res.ok
    assert any(p == "transit" and "timed out" in m for p, m in rts.events)
    assert ZONE.contains(ap.truth[0], ap.truth[1]) and not ap.armed
    assert_never_rtl(ap)


def test_failed_navigation_over_forest_never_lands():
    ap = KinematicAutopilot(enu=(0.0, 0.0, 20.0))
    ap.stuck_until_sim = math.inf  # the vehicle never makes progress anywhere
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN and not res.ok
    assert "LAND" not in ap.mode_requests, "must not land over the forest"
    assert ap.armed and ap.mode == "GUIDED"
    assert ap.setpoints[-1][1] == pytest.approx((0.0, 0.0, 20.0)), "final command is a hold at transit altitude"
    phases = [p for p, _ in rts.events]
    assert "hold" in phases and "escape" in phases and phases[-1] == "fallback"
    assert_never_rtl(ap)


def test_failed_navigation_over_forest_escapes_to_open_ground_then_lands():
    ap = KinematicAutopilot(enu=(0.0, 0.0, 20.0))
    ap.events.append((ap.sim + 75.0, lambda a: setattr(a, "stuck_until_sim", -1.0)))  # recovers during the hold
    ap.stuck_until_sim = math.inf
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_SAFE_ZONE
    assert ZONE.contains(ap.truth[0], ap.truth[1]) and not ap.armed
    assert [p for p, _ in rts.events].count("escape") >= 2


def test_low_battery_skips_the_hold_window():
    ap = KinematicAutopilot(enu=(0.0, 0.0, 20.0), battery=12.0)
    ap.stuck_until_sim = math.inf
    rts = ap.make()
    assert rts.run().outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN
    hold_msgs = [m for p, m in rts.events if p == "hold"]
    assert hold_msgs and "skipping the operator hold window" in hold_msgs[0]
    assert not any("OPERATOR ATTENTION" in m for m in hold_msgs)


def test_without_a_safe_zone_no_off_pad_landing_is_ever_commanded():
    ap = KinematicAutopilot(enu=(-300.0, 0.0, 20.0))
    ap.crawl_mps = 0.1
    res = ap.make(zone=None).run()
    assert res.outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN
    assert "LAND" not in ap.mode_requests


# =============================================================================
# Operator authority
# =============================================================================

def test_operator_land_during_transit_is_never_overridden():
    ap = KinematicAutopilot(enu=(-150.0, 0.0, 20.0))
    switch_at = ap.sim + 5.0
    ap.events.append((switch_at, lambda a: setattr(a, "mode", "LAND")))
    res = ap.make().run()
    assert res.outcome == RtsOutcome.OPERATOR_OVERRIDE
    assert ap.mode_requests == [], "the procedure must not change any mode after the operator did"
    assert all(t < switch_at + 0.5 for t, _ in ap.setpoints), "no setpoints after the override"


def test_return_not_started_when_operator_mode_active():
    ap = KinematicAutopilot(enu=(-150.0, 0.0, 20.0), mode="LOITER")
    res = ap.make().run()
    assert res.outcome == RtsOutcome.OPERATOR_OVERRIDE
    assert ap.setpoints == [] and ap.mode_requests == []


def test_operator_mode_change_during_landing_is_respected():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, 20.0))
    ap.events.append((ap.sim + 10.0, lambda a: setattr(a, "mode", "LOITER")))
    res = ap.make().run()
    assert res.outcome == RtsOutcome.OPERATOR_OVERRIDE
    assert ap.mode_requests == ["LAND"] and ap.disarms == []


def test_cancellation_stops_the_procedure_promptly():
    ap = KinematicAutopilot(enu=(0.0, 0.0, 20.0))
    ap.events.append((ap.sim + 3.0, lambda a: a.abort.set()))
    with pytest.raises(Aborted):
        ap.make().run()
    assert "LAND" not in ap.mode_requests


# =============================================================================
# Missing telemetry
# =============================================================================

def test_missing_telemetry_resends_target_and_gives_up_without_landing():
    ap = KinematicAutopilot(enu=(-150.0, 0.0, 20.0))
    lost_at = ap.sim + 4.0
    ap.events.append((lost_at, lambda a: setattr(a, "link_up", False)))
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.TELEMETRY_LOST
    assert "LAND" not in ap.mode_requests and ap.disarms == []
    blind = [sp for t, sp in ap.setpoints if t > lost_at]
    assert blind and all(sp == pytest.approx((SPAWN[0], SPAWN[1], 20.0)) for sp in blind)
    assert any(p == "telemetry" for p, _ in rts.events)


def test_telemetry_dropout_recovers_and_return_completes():
    ap = KinematicAutopilot(enu=(-200.0, 0.0, 20.0))
    ap.events.append((ap.sim + 4.0, lambda a: setattr(a, "link_up", False)))
    ap.events.append((ap.sim + 6.0, lambda a: setattr(a, "link_up", True)))  # ~13 s wall at RTF 0.155
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_AT_SPAWN
    assert any(m == "position telemetry recovered" for _, m in rts.events)


def test_no_telemetry_at_start_sends_nothing():
    ap = KinematicAutopilot(enu=(-150.0, 0.0, 20.0))
    ap.position_received = False   # link up but never delivered a position (timestamp is a dataclass default)
    ap.link_up = False
    res = ap.make().run()
    assert res.outcome == RtsOutcome.TELEMETRY_LOST
    assert ap.setpoints == [] and ap.mode_requests == []


# =============================================================================
# Landing confirmation
# =============================================================================

def test_failed_landing_confirmation_never_disarms_in_the_air():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, 20.0))
    ap.land_stuck = True
    rts = ap.make()
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDING_UNCONFIRMED
    assert ap.disarms == [] and ap.armed and ap.mode == "LAND"


def test_land_mode_rejected_is_reported_and_vehicle_left_holding():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, 20.0))
    ap.reject_land = True
    res = ap.make().run()
    assert res.outcome == RtsOutcome.LANDING_UNCONFIRMED
    assert ap.mode_requests == ["LAND", "LAND"] and ap.mode == "GUIDED" and ap.disarms == []


def test_on_ground_but_armed_gets_one_normal_disarm():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, 20.0))
    ap.auto_disarm = False
    res = ap.make().run()
    assert res.outcome == RtsOutcome.LANDED_AT_SPAWN
    assert len(ap.disarms) == 1 and ap.disarms[0][1] is False and ap.disarms[0][0] <= GROUND + 0.05


def test_landing_off_pad_is_not_reported_as_success():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, 20.0))
    ap.events.append((ap.sim + 5.0, lambda a: a.truth.__setitem__(0, -351.0)))  # drift 5 m during descent
    res = ap.make().run()
    assert res.outcome == RtsOutcome.LANDED_OFF_PAD and not res.ok


def test_disarmed_vehicle_is_not_airborne():
    ap = KinematicAutopilot(enu=(-356.0, -15.0, GROUND), armed=False)
    res = ap.make().run()
    assert res.outcome == RtsOutcome.NOT_AIRBORNE and ap.setpoints == []


# =============================================================================
# Safe zone, backend wiring, real adapter
# =============================================================================

def test_safe_zone_from_manifest_is_open_ground_between_gcs_and_forest():
    m = SimpleNamespace(roi={"mission_extent_enu": [-250, 250, -250, 250]}, gcs={"pose_enu": [-365, 0, 0, 0, 0, 0]})
    z = safe_zone_from_manifest(m)
    assert z == SafeLandingZone(-365.0, -260.0, -250.0, 250.0)
    assert z.contains(*SPAWN[:2]) and not z.contains(-255.0, 0.0) and not z.contains(0.0, 0.0)
    assert safe_zone_from_manifest(SimpleNamespace(roi={}, gcs={})) is None
    east_gcs = SimpleNamespace(roi={"mission_extent_enu": [-250, 250, -250, 250]}, gcs={"pose_enu": [365, 0]})
    assert safe_zone_from_manifest(east_gcs) is None


def test_safe_zone_from_live_manifest_file():
    manifest = load_uavsim_manifest({
        "schema_version": 4, "world": {"name": "rescue"},
        "roi": {"mission_extent_enu": [-250.0, 250.0, -250.0, 250.0]},
        "gcs": {"pose_enu": [-365, 0, 0, 0, 0, 0]}, "targets": {},
        "vehicles": [{"name": "ardupilot_iris_gimbal_0", "sysid": 1, "index": 0, "backend": "ardupilot",
                      "spawn": {"enu": list(SPAWN)}, "endpoints": {"mavlink": "udp:127.0.0.1:14650"}}],
    })
    assert safe_zone_from_manifest(manifest).contains(*SPAWN[:2])


def _vehicle():
    return UAVSimVehicle(name="kin", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999", spawn_enu=SPAWN)


class TakeoffRecorder:
    def __init__(self):
        self.telemetry = UAVTelemetryState(uav_id="kin")
        self.autopilot_time_s = None
        self.takeoff_kwargs = None

    def clear_abort(self):
        pass

    def request_abort(self):
        pass

    def takeoff(self, target_altitude_m, timeout_s=30.0, force_arm=False, arm_timeout_s=45.0, sim_budget_s=None):
        self.takeoff_kwargs = dict(timeout_s=timeout_s, force_arm=force_arm, arm_timeout_s=arm_timeout_s,
                                   sim_budget_s=sim_budget_s)
        return True


def test_arm_wait_scales_with_measured_real_time_factor_and_climb_is_bounded_in_sim_time(monkeypatch):
    # Phase 2D: the climb is now budgeted in autopilot time (RTF can change mid-climb); the wall-clock
    # value is a fixed hard cap. Only the arm wait still uses the measured RTF.
    import uavx.flight.ardupilot_async_backend as mod
    rec = TakeoffRecorder()
    backend = AsyncArduPilotBackend(_vehicle(), interface=rec)
    clock = [100.0]
    # Replace only the backend module's clock; patching the shared time module
    # freezes asyncio's event-loop clock and can deadlock executor deadlines.
    monkeypatch.setattr(mod, "time", SimpleNamespace(monotonic=lambda: clock[0], time=__import__("time").time))
    for k in range(3):                        # 6.5 wall seconds per autopilot second
        rec.autopilot_time_s = 10.0 + k * 1.0
        clock[0] = 100.0 + k * 6.5
        backend._update_rtf()
    assert backend.rtf_estimate == pytest.approx(1 / 6.5)
    asyncio.run(backend.takeoff(15.0))
    assert rec.takeoff_kwargs["force_arm"] is False
    assert rec.takeoff_kwargs["sim_budget_s"] == pytest.approx(30.0)
    assert rec.takeoff_kwargs["timeout_s"] == pytest.approx(30.0 / 0.05)
    assert rec.takeoff_kwargs["arm_timeout_s"] == pytest.approx(30.0 * 6.5)


def test_arm_wait_is_never_shorter_than_legacy_value():
    rec = TakeoffRecorder()
    backend = AsyncArduPilotBackend(_vehicle(), interface=rec)
    async def scenario():
        backend.rtf_estimate = 2.0           # faster than real time: keep the adapter's 45 s floor
        await backend.takeoff(15.0)
        assert rec.takeoff_kwargs["arm_timeout_s"] == pytest.approx(45.0)
        backend.rtf_estimate = None          # unknown: assume a slow simulation
        await backend.takeoff(15.0)
        assert rec.takeoff_kwargs["arm_timeout_s"] == pytest.approx(300.0)
    asyncio.run(scenario())


class GuardedAdapter(KinematicAutopilot):
    """KinematicAutopilot plus the adapter's guarded entry point and abort hooks, for the async backend."""

    def clear_abort(self):
        self.abort.clear()

    def request_abort(self):
        self.abort.set()

    def return_to_spawn_guarded(self, spawn_enu=None, return_alt_m=20.0, safe_zone=None, policy=None):
        return GuardedReturnToSpawn(self, spawn_enu, return_alt_m, safe_zone=safe_zone, policy=policy,
                                    wall_clock=self.wall_clock, epoch_clock=self.wall_clock).run()

    def close(self):
        pass


def test_backend_records_rts_outcome_and_reports_failure_honestly():
    async def scenario(stuck):
        ap = GuardedAdapter(enu=(0.0, 0.0, 20.0) if stuck else (-300.0, 0.0, 20.0))
        if stuck:
            ap.stuck_until_sim = math.inf
        backend = AsyncArduPilotBackend(_vehicle(), interface=ap, safe_landing_zone=ZONE)
        ok = await backend.return_to_spawn()
        return ok, backend, ap

    ok, backend, ap = asyncio.run(scenario(stuck=False))
    assert ok is True and backend.rts_outcome.outcome == RtsOutcome.LANDED_AT_SPAWN
    ok, backend, ap = asyncio.run(scenario(stuck=True))
    assert ok is False and backend.rts_outcome.outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN
    assert backend.rts_requested is True
    assert asyncio.run(backend.goto_location(0.0, 0.0, 20.0)) is False, "return-to-spawn stays latched"


pytest.importorskip("pymavlink")
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface  # noqa: E402


def test_real_adapter_parses_autopilot_time_from_time_boot_ms():
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15998")
    msgs = [SimpleNamespace(get_type=lambda: "LOCAL_POSITION_NED", time_boot_ms=77100,
                            x=-15.0, y=-356.0, z=-18.0, vx=0.0, vy=0.0, vz=0.5),
            SimpleNamespace(get_type=lambda: "GPS_RAW_INT", time_usec=1, fix_type=6, satellites_visible=10)]
    iface._conn = SimpleNamespace(recv_match=lambda blocking=False: msgs.pop(0) if msgs else None)
    iface.poll_telemetry()
    assert iface.autopilot_time_s == pytest.approx(77.1)
    assert iface.telemetry.local_z_m == pytest.approx(18.0)
    assert iface.telemetry.gps_fix_type == "FIX_6"


def test_real_adapter_exposes_braking_health_samples_without_a_socket():
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1)
    state = iface.telemetry
    assert state.pos_rx_monotonic is None and state.vel_rx_monotonic is None
    assert state.ekf_flags is None and state.gps_satellites is None
    msgs = [SimpleNamespace(get_type=lambda: "LOCAL_POSITION_NED", time_boot_ms=1000,
                            x=1, y=2, z=-20, vx=3, vy=4, vz=0),
            SimpleNamespace(get_type=lambda: "GPS_RAW_INT", fix_type=3, satellites_visible=12),
            SimpleNamespace(get_type=lambda: "EKF_STATUS_REPORT", flags=31, pos_horiz_variance=0.25)]
    iface._conn = SimpleNamespace(recv_match=lambda blocking=False: msgs.pop(0) if msgs else None)
    iface.poll_telemetry()
    assert state.pos_rx_monotonic == state.vel_rx_monotonic
    assert state.pos_boot_time_s == 1.0
    sample = iface.position_samples[-1]
    assert (sample['boot_s'], sample['x'], sample['y'], sample['up_m']) == (1.0, 2.0, 1.0, 20.0)
    assert (sample['vx'], sample['vy'], sample['up_velocity_mps']) == (4.0, 3.0, 0.0)
    assert sample['rx_monotonic'] == state.pos_rx_monotonic
    assert state.pos_rx_monotonic is not None and state.gps_rx_monotonic is not None
    assert state.ekf_rx_monotonic is not None
    assert (state.gps_fix_type, state.gps_satellites) == ("FIX_3", 12)
    assert (state.ekf_flags, state.ekf_pos_horiz_variance) == (31, 0.25)


def test_real_adapter_guarded_rts_never_sends_rtl_and_policy_is_bounded():
    p = RtsPolicy()
    assert p.rtf_floor > 0 and p.telemetry_recover_s < float("inf") and p.operator_hold_s < float("inf")
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15997",
                                     spawn_enu=SPAWN)
    sent = []
    iface._conn = SimpleNamespace(
        recv_match=lambda blocking=False: None,
        mav=SimpleNamespace(command_long_send=lambda *a: sent.append(("cmd", a)),
                            set_position_target_local_ned_send=lambda *a: sent.append(("sp", a))))
    res = iface.return_to_spawn_guarded(SPAWN, 20.0, safe_zone=ZONE,   # no telemetry at all
                                        policy=RtsPolicy(telemetry_recover_s=0.5))
    assert res.outcome == RtsOutcome.TELEMETRY_LOST
    assert sent == [], "with no telemetry nothing at all is sent"


def test_repositions_from_edge_before_land():
    ap = KinematicAutopilot(enu=(SPAWN[0] + 1.99, SPAWN[1], 20.0), rtf=1.0)
    procedure = ap.make()
    assert procedure.run().ok
    assert any(phase == "reposition" and "attempt" in msg for phase, msg in procedure.events)
    land = next(msg for phase, msg in procedure.events if phase == "land" and "commanding" in msg)
    assert float(land.rsplit(" ", 2)[-2]) <= 1.0


def test_reposition_exhausted_uses_existing_pad_tolerance():
    ap = KinematicAutopilot(enu=(SPAWN[0] + 1.99, SPAWN[1], 20.0), rtf=1.0)
    ap.stuck_until_sim = float("inf")
    procedure = ap.make(policy=RtsPolicy(reposition_attempts=3, reposition_timeout_s=3.0))
    assert procedure.run().ok
    assert len([1 for phase, msg in procedure.events if phase == "reposition" and "attempt" in msg]) == 3
    assert any("horizontal error 1.99 m" in msg for phase, msg in procedure.events if phase == "land")
