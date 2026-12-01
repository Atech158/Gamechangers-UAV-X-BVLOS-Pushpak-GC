"""
Phase 2D-FIX: failsafe priority, energy-aware return, autopilot failsafe audit, parameter overlay, PDR.

Everything here is MOCKED: scripted faults on fake autopilots and fake clocks. These tests prove decision
logic and command arbitration. Live evidence is reported separately in phase_reports/phase_2D_FIX/.
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import logging
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from pymavlink import mavutil

from uavx.flight.accel_preflight import diagnose_accel_calibration, load_parm_stack
from uavx.flight.ardupilot_async_backend import RTS_MAX_ATTEMPTS, AsyncArduPilotBackend
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.command_arbiter import CommandArbiter, CommandPriority
from uavx.flight.guarded_rts import RtsOutcome, RtsPolicy, RtsResult
from uavx.safety.failsafe_audit import AUDIT_PARAMS, audit_failsafes
from uavx.safety.failsafe_policy import FailsafeAction, FailsafeEvent, FailsafeInputs, FailsafeSupervisor
from uavx.telemetry.metrics_logger import MetricsLogger
from uavx.telemetry.metrics_verifier import MetricsVerifier
from uavx.telemetry.pdr import format_pdr, pdr_ratio, pdr_status
from uavx.tests import test_phase2c_guarded_rts as c
from uavx.tests import test_phase2d_compliance as d

SPAWN = c.SPAWN
ZONE = c.ZONE
OFFICIAL_PARM = d.OFFICIAL_PARM
OVERLAY_PARM = Path("config/uavsim_link_failsafe_overlay.parm")
BOOT_PARM = Path("phase_reports/phase_2D/evidence/session2_mav_boot.parm")
A, E = FailsafeAction, FailsafeEvent


def inputs(**overrides):
    base = dict(wall_s=0.0, sim_s=0.0, airborne=True, armed=True, mode="GUIDED", link_age_wall_s=0.5, gps_fix=6,
                gps_age_wall_s=0.5, battery_pct=80.0, battery_age_wall_s=0.5, rts_active=False,
                distance_to_target_m=None)
    base.update(overrides)
    return FailsafeInputs(**base)


# =============================================================================
# Task 1: the deterministic priority matrix, one row per required scenario
# =============================================================================

MATRIX = [
    ("nominal", {}, A.CONTINUE, []),
    ("1 temporary degradation", dict(link_age_wall_s=6.0), A.CONTINUE, [E.LINK_DEGRADED]),
    ("1 transient loss", dict(link_age_wall_s=20.0), A.SUSPEND_GUIDANCE, [E.LINK_LOST]),
    ("2 permanent loss", dict(link_age_wall_s=120.0), A.SUSPEND_GUIDANCE, [E.TOTAL_ISOLATION]),
    ("6 link loss beats low battery", dict(link_age_wall_s=120.0, battery_pct=15.0), A.SUSPEND_GUIDANCE,
     [E.TOTAL_ISOLATION]),
    ("6 link loss beats critical battery", dict(link_age_wall_s=120.0, battery_pct=5.0), A.SUSPEND_GUIDANCE,
     [E.TOTAL_ISOLATION]),
    ("7 heartbeat stale", dict(heartbeat_age_wall_s=65.0), A.SUSPEND_GUIDANCE, [E.HEARTBEAT_LOST, E.LINK_LOST]),
    ("7 position invalid", dict(position_valid=False), A.SUSPEND_GUIDANCE, [E.POSITION_INVALID, E.LINK_LOST]),
    ("7 battery stale", dict(battery_age_wall_s=60.0), A.CONTINUE, [E.BATTERY_TELEMETRY_STALE]),
    ("7 gps lost", dict(gps_fix=1), A.HOLD_POSITION, [E.GPS_LOST]),
    ("gps + low battery", dict(gps_fix=1, battery_pct=15.0), A.LAND_IF_OPEN_GROUND,
     [E.GPS_LOST, E.GPS_LOST_LOW_BATTERY]),
    ("gps + critical battery", dict(gps_fix=1, battery_pct=9.0), A.FORCED_LAND, [E.CRITICAL_BATTERY_FORCED_LAND]),
    ("8 operator", dict(mode="LOITER"), A.OPERATOR_TAKEOVER, [E.OPERATOR_TAKEOVER]),
    ("8 operator beats critical battery", dict(mode="LAND", battery_pct=5.0), A.OPERATOR_TAKEOVER,
     [E.OPERATOR_TAKEOVER]),
    ("8 operator beats gps + critical", dict(mode="LOITER", gps_fix=0, battery_pct=5.0), A.OPERATOR_TAKEOVER,
     [E.OPERATOR_TAKEOVER]),
    ("guarded return owns the vehicle", dict(rts_active=True, battery_pct=5.0), A.CONTINUE, []),
    ("not airborne", dict(armed=False, airborne=False, battery_pct=5.0, link_age_wall_s=500.0), A.CONTINUE, []),
]


@pytest.mark.parametrize("name,fault,action,events", MATRIX, ids=[row[0] for row in MATRIX])
def test_failsafe_priority_matrix(name, fault, action, events):
    decision = FailsafeSupervisor().evaluate(inputs(**fault))
    assert decision.action == action
    assert decision.events == events


@pytest.mark.parametrize("name,fault,action,events", MATRIX, ids=[row[0] for row in MATRIX])
def test_failsafe_policy_is_deterministic(name, fault, action, events):
    first = FailsafeSupervisor().evaluate(inputs(**fault))
    second = FailsafeSupervisor().evaluate(inputs(**fault))
    assert (first.action, first.events, first.detail) == (second.action, second.events, second.detail)


def test_native_rtl_is_not_an_action_the_policy_can_ever_choose():
    assert "RTL" not in " ".join(a.value for a in FailsafeAction)


# =============================================================================
# Task 4: heartbeat, connection loss and recovery
# =============================================================================

def test_heartbeat_at_the_slowest_observed_spacing_is_not_a_fault():
    # Maximum gap in both Phase 2D telemetry logs: 8.62 s of wall time at RTF about 0.155.
    assert FailsafeSupervisor().evaluate(inputs(heartbeat_age_wall_s=8.62)).events == []


def test_heartbeat_spacing_at_the_rtf_floor_is_not_a_fault():
    assert FailsafeSupervisor().evaluate(inputs(heartbeat_age_wall_s=45.0)).action == A.CONTINUE


def test_heartbeat_timeout_stops_commands_and_recovers_without_a_return():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(heartbeat_age_wall_s=61.0)).action == A.SUSPEND_GUIDANCE
    assert E.HEARTBEAT_LOST not in s.evaluate(inputs(heartbeat_age_wall_s=70.0)).events    # alerted once
    d = s.evaluate(inputs(heartbeat_age_wall_s=1.0))
    assert E.LINK_RECOVERED in d.events and d.action == A.CONTINUE


def test_complete_connection_loss_commands_nothing_until_it_recovers():
    s = FailsafeSupervisor()
    actions = [s.evaluate(inputs(link_age_wall_s=a, heartbeat_age_wall_s=a)).action for a in (20, 61, 200, 2000)]
    assert actions == [A.SUSPEND_GUIDANCE] * 4
    assert s.evaluate(inputs(link_age_wall_s=0.5, heartbeat_age_wall_s=0.5)).action == A.RETURN_TO_SPAWN


def test_position_recovery_after_invalid_values_resumes():
    s = FailsafeSupervisor()
    s.evaluate(inputs(position_valid=False))
    d = s.evaluate(inputs())
    assert E.LINK_RECOVERED in d.events and d.action == A.CONTINUE


# =============================================================================
# Task 4: battery telemetry and critical battery
# =============================================================================

def test_stale_battery_ends_the_mission_after_a_bounded_time_exactly_once():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(wall_s=0.0, battery_age_wall_s=40.0)).action == A.CONTINUE
    assert s.evaluate(inputs(wall_s=119.0, battery_age_wall_s=159.0)).action == A.CONTINUE
    d = s.evaluate(inputs(wall_s=121.0, battery_age_wall_s=161.0))
    assert E.BATTERY_STALE_RETURN in d.events and d.action == A.RETURN_TO_SPAWN
    assert s.evaluate(inputs(wall_s=300.0, battery_age_wall_s=340.0)).action == A.CONTINUE


def test_battery_telemetry_that_recovers_resets_the_window():
    s = FailsafeSupervisor()
    s.evaluate(inputs(wall_s=0.0, battery_age_wall_s=40.0))
    s.evaluate(inputs(wall_s=100.0, battery_age_wall_s=1.0))
    assert s.evaluate(inputs(wall_s=110.0, battery_age_wall_s=40.0)).action == A.CONTINUE
    assert s.evaluate(inputs(wall_s=200.0, battery_age_wall_s=130.0)).action == A.CONTINUE


def test_gps_loss_and_low_battery_escalates_instead_of_holding_indefinitely():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(gps_fix=0, battery_pct=19.0, wall_s=0.0)).action == A.LAND_IF_OPEN_GROUND
    assert s.evaluate(inputs(gps_fix=0, battery_pct=15.0, wall_s=10.0)).action == A.HOLD_POSITION
    assert s.evaluate(inputs(gps_fix=0, battery_pct=11.0, wall_s=20.0)).action == A.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(gps_fix=0, battery_pct=10.0, wall_s=30.0)).action == A.FORCED_LAND


def test_forced_landing_retries_are_rate_limited_and_finite():
    s = FailsafeSupervisor()
    actions = [s.evaluate(inputs(gps_fix=0, battery_pct=5.0, wall_s=float(t))).action for t in range(0, 400, 10)]
    assert actions.count(A.FORCED_LAND) == 3
    assert actions[:4] == [A.FORCED_LAND, A.SUSPEND_GUIDANCE, A.SUSPEND_GUIDANCE, A.FORCED_LAND]


# =============================================================================
# Task 4: dead-reckoning / autopilot failsafe mode changes
# =============================================================================

@pytest.mark.parametrize("mode", ["RTL", "SMART_RTL"])
def test_autopilot_rtl_entry_is_reported_and_never_fought(mode):
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(mode=mode, battery_pct=5.0, gps_fix=0))
    assert E.NATIVE_RTL_ACTIVE in d.events and d.action == A.OPERATOR_TAKEOVER


def test_autopilot_land_from_ekf_failsafe_is_not_overridden():
    # FS_EKF_ACTION=1: the vehicle goes to LAND by itself; the companion must not fight that.
    assert FailsafeSupervisor().evaluate(inputs(mode="LAND", gps_fix=0)).action == A.OPERATOR_TAKEOVER


# =============================================================================
# Energy-aware guarded return (kinematic fake autopilot)
# =============================================================================

class DrainingAutopilot(c.KinematicAutopilot):
    """Battery falls with autopilot time, as the backend's endurance model does."""

    def __init__(self, enu, start_pct, endurance_s=1200.0, **kw):
        super().__init__(enu=enu, **kw)
        self.endurance_s, self.sim0, self.start_pct = endurance_s, self.sim, start_pct
        self.modelled_battery_pct = start_pct

    def _sleep(self, seconds):
        super()._sleep(seconds)
        self.modelled_battery_pct = max(0.0, self.start_pct - 100.0 * (self.sim - self.sim0) / self.endurance_s)


def energy_policy(endurance_s=1200.0):
    return RtsPolicy(endurance_s=endurance_s, cruise_speed_mps=4.8)


def assert_no_rtl(ap):
    assert not {"RTL", "SMART_RTL", "GUIDED"} & set(ap.mode_requests), ap.mode_requests


def test_critical_battery_with_enough_energy_returns_to_the_pad():
    ap = DrainingAutopilot((-300.0, 0.0, 20.0), start_pct=9.5)
    res = ap.make(policy=energy_policy()).run()
    assert res.outcome == RtsOutcome.LANDED_AT_SPAWN
    assert ap.modelled_battery_pct > 0.0
    assert_no_rtl(ap)


def test_critical_battery_without_return_energy_diverts_to_reachable_open_ground():
    # 800 s endurance: 9.5% is 76 s. The pad (156 m + 40 s to land) needs 11.1%, the zone edge (65 m) needs 8.7%.
    ap = DrainingAutopilot((-200.0, 0.0, 20.0), start_pct=9.5, endurance_s=800.0)
    rts = ap.make(policy=energy_policy(800.0))
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_SAFE_ZONE, rts.events
    assert ZONE.contains(ap.truth[0], ap.truth[1]) and not ap.armed
    assert ap.modelled_battery_pct > 0.0
    assert_no_rtl(ap)


def test_critical_battery_with_no_reachable_ground_descends_rather_than_holds():
    ap = DrainingAutopilot((100.0, 100.0, 20.0), start_pct=9.5)     # deep in the forest
    rts = ap.make(policy=energy_policy())
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_EMERGENCY and not res.ok
    assert ap.mode_requests == ["LAND"] and not ap.armed
    assert math.hypot(ap.truth[0] - 100.0, ap.truth[1] - 100.0) < 0.5, "no transit attempted"
    assert any(p == "forced_descent" for p, _ in rts.events)


def test_low_battery_on_open_ground_without_return_energy_lands_in_place():
    ap = DrainingAutopilot((-300.0, 0.0, 20.0), start_pct=4.0)
    res = ap.make(policy=energy_policy()).run()
    assert res.outcome == RtsOutcome.LANDED_SAFE_ZONE and not ap.armed
    assert ap.truth[0] == pytest.approx(-300.0, abs=0.5)


def test_energy_running_out_mid_transit_stops_the_leg():
    # Enough at the start, then a much faster drain than the estimate: the check runs during the leg.
    ap = DrainingAutopilot((-100.0, 0.0, 20.0), start_pct=19.0, endurance_s=200.0)
    rts = ap.make(policy=energy_policy(1200.0))
    res = rts.run()
    assert any("cannot finish" in m for _, m in rts.events), rts.events
    assert res.outcome in (RtsOutcome.LANDED_EMERGENCY, RtsOutcome.LANDED_SAFE_ZONE)
    assert_no_rtl(ap)


def test_return_timeout_hold_over_forest_ends_in_descent_at_critical_battery():
    ap = DrainingAutopilot((0.0, 0.0, 20.0), start_pct=30.0, endurance_s=1200.0)
    ap.stuck_until_sim = 1e9     # navigation has failed: no leg makes progress
    rts = ap.make(policy=energy_policy())
    res = rts.run()
    assert res.outcome == RtsOutcome.LANDED_EMERGENCY, rts.events
    assert ap.modelled_battery_pct <= 10.0
    phases = [p for p, _ in rts.events]
    assert "hold" in phases and "escape" in phases and "forced_descent" in phases
    assert_no_rtl(ap)


def test_operator_during_the_final_hold_keeps_authority():
    ap = DrainingAutopilot((0.0, 0.0, 20.0), start_pct=30.0)
    ap.stuck_until_sim = 1e9
    ap.events.append((ap.sim + 150.0, lambda a: setattr(a, "mode", "LOITER")))   # after the bounded legs, above critical
    res = ap.make(policy=energy_policy()).run()
    assert res.outcome == RtsOutcome.OPERATOR_OVERRIDE
    assert "LAND" not in ap.mode_requests


def test_legacy_policy_without_endurance_keeps_its_final_hold():
    ap = c.KinematicAutopilot(enu=(0.0, 0.0, 20.0))
    ap.stuck_until_sim = 1e9
    assert ap.make().run().outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN
    assert "LAND" not in ap.mode_requests


def test_non_finite_position_is_never_navigated_on():
    ap = c.KinematicAutopilot(enu=(-300.0, 0.0, 20.0))
    ap.telemetry.local_x_m = float("nan")
    ap.link_up = False
    res = ap.make().run()
    assert res.outcome == RtsOutcome.TELEMETRY_LOST
    assert ap.setpoints == [] and ap.mode_requests == []


# =============================================================================
# Backend: forced landing, return retry, arbitration
# =============================================================================

class ScriptedInterface(d.LandFakeAdapter):
    """Adapter stand-in for the async backend: scripted return outcomes and link age."""

    def __init__(self, xy=(-300.0, 0.0), outcomes=()):
        super().__init__(xy)
        self.telemetry.flight_mode = "GUIDED"
        self.outcomes = list(outcomes)
        self.returns = 0
        self.position_age = 0.1
        self.setpoints = []
        self.on_setpoint = None

    def return_to_spawn_guarded(self, **kwargs):
        self.returns += 1
        return RtsResult(self.outcomes.pop(0))

    def rx_age_s(self, kind):
        return self.position_age

    def send_position_target_enu(self, e, n, u, yaw_deg=None):
        self.setpoints.append((e, n, u))
        if self.on_setpoint:
            self.on_setpoint()
        return True


def backend_for(iface, **kw):
    return AsyncArduPilotBackend(d.make_vehicle(), interface=iface, safe_landing_zone=ZONE, **kw)


def test_default_backend_return_is_energy_aware_and_explicit_policy_is_untouched():
    backend = backend_for(ScriptedInterface(), max_flight_time_s=600.0, speed_margin_mps=0.2)
    assert backend.rts_policy.endurance_s == 600.0 and backend.rts_policy.cruise_speed_mps == pytest.approx(4.8)
    custom = RtsPolicy()
    assert backend_for(ScriptedInterface(), rts_policy=custom).rts_policy is custom


def test_forced_land_descends_and_latches_mission_guidance_off():
    iface = ScriptedInterface(xy=(0.0, 0.0))     # over the forest, where land_if_open_ground refuses

    async def go():
        backend = backend_for(iface)
        assert await backend.land_if_open_ground() is False
        assert await backend.forced_land() is True
        assert await backend.goto_location(1.0, 1.0, 20.0) is False
        return backend
    backend = asyncio.run(go())
    assert iface.modes == ["LAND"] and backend.forced_land_requested and iface.setpoints == []


def test_forced_land_never_overrides_another_authority():
    iface = ScriptedInterface()
    iface.telemetry.flight_mode = "LOITER"
    backend = backend_for(iface)
    assert asyncio.run(backend.forced_land()) is False
    assert iface.modes == [] and not backend.rts_requested


def test_return_restarts_after_telemetry_loss_once_the_link_is_back():
    iface = ScriptedInterface(outcomes=[RtsOutcome.TELEMETRY_LOST, RtsOutcome.LANDED_AT_SPAWN])

    async def go():
        backend = backend_for(iface)
        assert await backend.return_to_spawn() is False
        assert backend.rts_outcome.outcome == RtsOutcome.TELEMETRY_LOST
        assert await backend.return_to_spawn() is True
        return backend
    assert asyncio.run(go()).rts_outcome.outcome == RtsOutcome.LANDED_AT_SPAWN
    assert iface.returns == 2


def test_return_does_not_restart_while_the_link_is_still_down():
    iface = ScriptedInterface(outcomes=[RtsOutcome.TELEMETRY_LOST, RtsOutcome.LANDED_AT_SPAWN])

    async def go():
        backend = backend_for(iface)
        await backend.return_to_spawn()
        iface.position_age = 30.0
        assert await backend.return_to_spawn() is False
    asyncio.run(go())
    assert iface.returns == 1


def test_return_restarts_are_bounded():
    iface = ScriptedInterface(outcomes=[RtsOutcome.TELEMETRY_LOST] * 20)

    async def go():
        backend = backend_for(iface)
        for _ in range(10):
            await backend.return_to_spawn()
    asyncio.run(go())
    assert iface.returns == RTS_MAX_ATTEMPTS


@pytest.mark.parametrize("outcome", [RtsOutcome.OPERATOR_OVERRIDE, RtsOutcome.LANDED_EMERGENCY,
                                     RtsOutcome.HOLDING_UNSAFE_TERRAIN, RtsOutcome.LANDING_UNCONFIRMED])
def test_other_return_outcomes_are_final(outcome):
    iface = ScriptedInterface(outcomes=[outcome, RtsOutcome.LANDED_AT_SPAWN])

    async def go():
        backend = backend_for(iface)
        await backend.return_to_spawn()
        await backend.return_to_spawn()
    asyncio.run(go())
    assert iface.returns == 1


def test_mission_waypoint_cannot_override_a_return_in_progress():
    iface = ScriptedInterface(outcomes=[RtsOutcome.LANDED_AT_SPAWN])

    async def go():
        backend = backend_for(iface)
        await backend.return_to_launch()
        assert await backend.goto_location(1.0, 1.0, 20.0) is False
        assert await backend.hold() is False
    asyncio.run(go())
    assert iface.setpoints == []


def test_operator_takeover_during_an_in_flight_command_stops_the_next_one():
    iface = ScriptedInterface()
    iface.on_setpoint = lambda: setattr(iface.telemetry, "flight_mode", "LAND")

    async def go():
        backend = backend_for(iface)
        assert await backend.goto_location(1.0, 1.0, 20.0) is True      # already on its way when the mode changed
        assert await backend.goto_location(2.0, 2.0, 20.0) is False
        assert await backend.hold() is False
    asyncio.run(go())
    assert len(iface.setpoints) == 1 and iface.modes == []


def test_arbiter_locks_out_mission_navigation_during_an_emergency():
    arbiter = CommandArbiter()
    assert arbiter.request_command("u", CommandPriority.BATTERY_RTH, "RTL")
    assert not arbiter.can_issue_mission_nav("u")
    assert not arbiter.request_command("u", CommandPriority.MISSION_POI_NAV, "GOTO")
    assert arbiter.request_command("u", CommandPriority.FAILSAFE_EMERGENCY, "LAND")


# =============================================================================
# Orchestrator end to end, on a fake autopilot with its own simulated clock
# =============================================================================

class FaultBackend(d.SimBackend):
    """SimBackend plus the Phase 2D-FIX surface. Mirrors the real backend's latches; scripted outcomes."""
    rts_script = None

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.ages["heartbeat"] = 0.1
        self.forced_land_requested = False
        self.rts_retry_available = True
        self.goto_sims = []

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        ok = await super().goto_location(lat, lon, alt, yaw_deg)
        if ok:
            self.goto_sims.append(self.sim_time_s - self.t0_sim)
        return ok

    async def land_if_open_ground(self):
        self.commands.append("land_if_open_ground")
        return False                        # over the forest: refused

    async def forced_land(self):
        self.commands.append("forced_land")
        self.rts_requested = self.forced_land_requested = True
        s = self.state
        s.armed, s.in_air, s.flight_mode, s.relative_altitude_m = False, False, "LAND", 0.0
        return True

    async def _rts(self):
        script = FaultBackend.rts_script
        outcome = script.pop(0) if script else RtsOutcome.LANDED_AT_SPAWN
        if outcome != RtsOutcome.TELEMETRY_LOST:
            self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        self.rts_outcome = RtsResult(outcome, "scripted")
        return self.rts_outcome.ok

    async def return_to_launch(self):
        if self._rts_task is not None and self._rts_task.done() and self.rts_outcome.outcome == RtsOutcome.TELEMETRY_LOST:
            self._rts_task = None
        return await super().return_to_launch()


@pytest.fixture
def fault_backend(monkeypatch):
    d.SimBackend.instances, d.SimBackend.sim_rate, d.SimBackend.takeoff_ok, d.SimBackend.script = [], 20.0, True, None
    FaultBackend.rts_script = None
    monkeypatch.setattr(d.orch_mod, "AsyncArduPilotBackend", FaultBackend)
    return d.SimBackend


def test_low_battery_without_gps_starts_no_transit_and_never_holds_to_the_ceiling(tmp_path, fault_backend):
    def faults(b, sim):
        if sim > 1.0:
            b.state.gps_fix_type = "FIX_0"
        if sim > 2.0:
            b.battery_override = 15.0
        if sim > 5.0:
            b.battery_override = 9.0
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    # Shutdown still calls return_to_spawn afterwards; the real procedure does nothing on a landed vehicle.
    before_landing = backend.commands[:backend.commands.index("forced_land")]
    assert "return_to_launch" not in before_landing, "a battery return must not transit without GPS"
    assert "hold" in before_landing and "land_if_open_ground" in before_landing
    assert summary.termination_reason == "FAILSAFE_FORCED_LANDING"
    assert "CRITICAL_BATTERY_FORCED_LAND" in summary.failsafe_events


def test_mission_ceiling_without_gps_lands_and_never_transits(tmp_path, fault_backend):
    def faults(b, sim):
        if sim > 1.0:
            b.state.gps_fix_type = "FIX_0"
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path, max_duration=4.0)
    assert summary.termination_reason == "MISSION_DURATION_CEILING_REACHED"
    assert "land_if_open_ground" in backend.commands and "forced_land" in backend.commands
    assert "return_to_launch" not in backend.commands and "return_to_spawn" not in backend.commands


def test_mission_ceiling_with_a_return_already_flying_keeps_that_return(tmp_path, fault_backend):
    def faults(b, sim):
        if sim > 1.0:
            b.state.gps_fix_type = "FIX_0"
        if b._rts_task is None and sim > 0.5:
            b.rts_requested = True
            b._rts_task = asyncio.create_task(asyncio.sleep(0.05, result=True))
            b.rts_outcome = RtsResult(RtsOutcome.LANDED_AT_SPAWN, "scripted")
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path, max_duration=4.0)
    assert "forced_land" not in backend.commands


def test_low_battery_with_gps_still_returns(tmp_path, fault_backend):
    def faults(b, sim):
        if sim > 2.0:
            b.battery_override = 15.0
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert "return_to_launch" in backend.commands and "forced_land" not in backend.commands
    assert summary.termination_reason == "RETURN_TO_SPAWN_COMPLETE"


def test_transient_link_loss_recovers_and_the_mission_completes(tmp_path, fault_backend):
    def faults(b, sim):
        b.ages["position"] = 20.0 if 1.0 < sim < 3.0 else 0.1
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert {"LINK_LOST", "LINK_RECOVERED"} <= set(summary.failsafe_events)
    assert summary.termination_reason == "ALL_POIS_COMPLETED" and summary.completed_pois == 2
    gaps = [g for g in backend.goto_sims if 1.5 < g < 2.9]
    assert gaps == [], "no mission target may be sent while the link is lost"


def test_heartbeat_loss_suspends_mission_targets_and_recovers(tmp_path, fault_backend):
    def faults(b, sim):
        b.ages["heartbeat"] = 70.0 if 1.0 < sim < 3.0 else 0.1
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert "HEARTBEAT_LOST" in summary.failsafe_events
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    assert [g for g in backend.goto_sims if 1.5 < g < 2.9] == []


def test_total_isolation_that_recovers_ends_in_one_guarded_return(tmp_path, fault_backend):
    def faults(b, sim):
        b.ages["position"] = 90.0 if 1.0 < sim < 3.0 else 0.1
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert {"TOTAL_ISOLATION", "ISOLATION_RECOVERED"} <= set(summary.failsafe_events)
    assert summary.termination_reason == "RETURN_TO_SPAWN_COMPLETE"


def test_link_and_low_battery_together_returns_after_the_link_recovers(tmp_path, fault_backend):
    fault_backend.sim_rate = 10.0
    FaultBackend.rts_script = [RtsOutcome.TELEMETRY_LOST, RtsOutcome.LANDED_AT_SPAWN]

    def faults(b, sim):
        b.ages["position"] = 90.0 if 1.0 < sim < 4.0 else 0.1
        if sim > 2.0:
            b.battery_override = 15.0
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert backend.commands.count("return_to_launch") >= 2, backend.commands
    assert summary.rts_outcome == "LANDED_AT_SPAWN"
    assert summary.termination_reason == "RETURN_TO_SPAWN_COMPLETE"


def test_autopilot_rtl_is_named_as_such_and_gets_no_return(tmp_path, fault_backend):
    def faults(b, sim):
        if sim > 2.0:
            b.state.flight_mode = "RTL"
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert summary.termination_reason == "AUTOPILOT_NATIVE_RTL"
    assert "NATIVE_RTL_ACTIVE" in summary.failsafe_events
    assert "return_to_launch" not in backend.commands and "return_to_spawn" not in backend.commands


@pytest.mark.parametrize("outcome", [RtsOutcome.HOLDING_UNSAFE_TERRAIN, RtsOutcome.LANDED_EMERGENCY,
                                     RtsOutcome.LANDED_SAFE_ZONE])
def test_failed_return_is_reported_as_what_happened(tmp_path, fault_backend, outcome):
    FaultBackend.rts_script = [outcome]

    def faults(b, sim):
        if sim > 2.0:
            b.battery_override = 15.0
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert summary.termination_reason == f"RETURN_TO_SPAWN_{outcome.value}"
    assert summary.rts_outcome == outcome.value


def test_relay_targets_respect_a_suspension(tmp_path, fault_backend, monkeypatch):
    waypoint = {"v": None}
    orig = d.orch_mod.SwarmOrchestrator.compute_relay_waypoints

    def relay_waypoints(self):
        uav = next(iter(self.drones))
        lat, lon, _ = self.bridge.local_cartesian_to_gps(-300.0, 0.0, 20.0)
        waypoint["v"] = uav
        return {uav: (lat, lon, 20.0)}
    monkeypatch.setattr(d.orch_mod.SwarmOrchestrator, "compute_relay_waypoints", relay_waypoints)

    def faults(b, sim):
        if sim > 1.0:
            b.state.gps_fix_type = "FIX_0"
    fault_backend.script = faults
    orch, summary, backend = d.run_sim_mission(tmp_path, max_duration=4.0)
    assert orig is not relay_waypoints and waypoint["v"]
    assert "GPS_LOST" in summary.failsafe_events
    assert [g for g in backend.goto_sims if g > 1.5] == []


# =============================================================================
# Task 2 and 3: autopilot failsafe audit, parameter overlay
# =============================================================================

OFFICIAL = dict(AHRS_EKF_TYPE=10, FS_DR_ENABLE=2, FS_GCS_ENABLE=0, MAV_GCS_SYSID=255, BATT_FS_LOW_ACT=0, BATT_FS_CRT_ACT=0)
ORIGIN = (0.0, 0.0, 0.0)
LIVE_HOME = (-355.99896, -14.99465, 0.19)    # HOME_POSITION in both Phase 2D telemetry logs


@pytest.mark.parametrize("params,home,expected", [
    (dict(OFFICIAL), LIVE_HOME, "UNREACHABLE_SIM_AHRS"),
    (dict(OFFICIAL), ORIGIN, "UNREACHABLE_SIM_AHRS"),
    (dict(OFFICIAL, AHRS_EKF_TYPE=3), LIVE_HOME, "RTL_TO_SPAWN"),
    (dict(OFFICIAL, AHRS_EKF_TYPE=3), ORIGIN, "RTL_UNSAFE"),
    (dict(OFFICIAL, AHRS_EKF_TYPE=3), None, "RTL_HOME_UNKNOWN"),
    (dict(OFFICIAL, AHRS_EKF_TYPE=3, FS_DR_ENABLE=1), ORIGIN, "NO_RTL_ACTION"),
    (dict(OFFICIAL, AHRS_EKF_TYPE=3, FS_DR_ENABLE=6), ORIGIN, "RTL_UNSAFE"),
    ({}, LIVE_HOME, "UNKNOWN"),
])
def test_dead_reckoning_policy_from_the_real_activation_condition(params, home, expected):
    assert audit_failsafes(params, home, SPAWN).dead_reckoning == expected


def test_only_a_reachable_rtl_to_an_unsafe_home_is_critical():
    assert audit_failsafes(OFFICIAL, ORIGIN, SPAWN).critical_findings == []
    assert audit_failsafes(dict(OFFICIAL, AHRS_EKF_TYPE=3), LIVE_HOME, SPAWN).critical_findings == []
    assert audit_failsafes(dict(OFFICIAL, AHRS_EKF_TYPE=3), ORIGIN, SPAWN).critical_findings


@pytest.mark.parametrize("gcs,sysid,companion,expected,critical", [
    (0, 255, None, "NO_AUTOPILOT_FALLBACK", False),
    (5, 255, None, "LAND_BUT_COMPANION_NOT_WATCHED", True),
    (5, 255, 250, "LAND_BUT_COMPANION_NOT_WATCHED", True),
    (5, 250, 250, "LAND_ON_COMPANION_LOSS", False),
    (1, 250, 250, "RTL_ON_GCS_LOSS", True),
])
def test_link_loss_audit_knows_which_heartbeat_the_autopilot_watches(gcs, sysid, companion, expected, critical):
    audit = audit_failsafes(dict(OFFICIAL, FS_GCS_ENABLE=gcs, MAV_GCS_SYSID=sysid), None, SPAWN, companion)
    assert audit.link_loss == expected and bool(audit.critical_findings) == critical


def test_link_audit_rejects_a_sysid_range_that_would_include_mavproxy():
    params = dict(OFFICIAL, FS_GCS_ENABLE=5, MAV_GCS_SYSID=250, MAV_GCS_SYSID_HI=255)
    audit = audit_failsafes(params, None, SPAWN, 250)
    assert audit.link_loss == "LAND_BUT_COMPANION_NOT_WATCHED" and audit.critical_findings
    audit = audit_failsafes(dict(params, MAV_GCS_SYSID_HI=0), None, SPAWN, 250)
    assert audit.link_loss == "LAND_ON_COMPANION_LOSS"


def test_audit_on_the_live_official_parameters():
    if not BOOT_PARM.exists():
        pytest.skip("Phase 2D evidence not present")
    params = load_parm_stack([BOOT_PARM])
    audit = audit_failsafes({k: params.get(k) for k in AUDIT_PARAMS}, LIVE_HOME, SPAWN)
    assert (audit.dead_reckoning, audit.link_loss, audit.battery, audit.home) == (
        "UNREACHABLE_SIM_AHRS", "NO_AUTOPILOT_FALLBACK", "NO_AUTOPILOT_FALLBACK", "AT_SPAWN")


def test_official_parameter_file_is_unchanged():
    if not OFFICIAL_PARM.exists():
        pytest.skip("official UAVSim checkout not present")
    digest = hashlib.sha256(OFFICIAL_PARM.read_bytes()).hexdigest()
    assert digest == "82fca0591f45c5b559aa1b109878b07a5ea332877d15139db90af1047e26282f"


def test_overlay_changes_only_the_intended_parameters_and_keeps_arming_valid():
    overlay = load_parm_stack([OVERLAY_PARM])
    assert overlay == {"MAV_GCS_SYSID": 250.0, "FS_GCS_ENABLE": 5.0, "FS_DR_ENABLE": 1.0, "FS_OPTIONS": 24.0}   # 24: 2026-11-25
    if BOOT_PARM.exists():
        stacked = load_parm_stack([BOOT_PARM, OVERLAY_PARM])
        assert diagnose_accel_calibration(stacked).ok
        assert stacked["ARMING_SKIPCHK"] == 0
        audit = audit_failsafes({k: stacked.get(k) for k in AUDIT_PARAMS}, LIVE_HOME, SPAWN, 250)
        assert audit.link_loss == "LAND_ON_COMPANION_LOSS" and audit.critical_findings == []
        assert audit.dead_reckoning == "NO_RTL_ACTION"


class HeartbeatConn(d.FakeConn):
    def __init__(self):
        super().__init__()
        self.heartbeats = 0
        self.mav.heartbeat_send = self._hb
        self.mav.command_long_send = self._cmd
        self.mav.request_data_stream_send = lambda *args: None
        self.commands = []

    def _hb(self, *a):
        self.heartbeats += 1

    def _cmd(self, *a):
        self.commands.append(a)


def test_no_companion_heartbeat_unless_enabled():
    conn = HeartbeatConn()
    iface = d.adapter(conn)
    iface.poll_telemetry(0.0)
    assert conn.heartbeats == 0


def test_companion_heartbeat_is_rate_limited_and_identifies_the_companion(monkeypatch):
    conn = HeartbeatConn()
    calls = {}

    def fake_connection(endpoint, **kw):
        calls.update(kw)
        return conn
    monkeypatch.setattr("uavx.flight.ardupilot_interface.mavutil.mavlink_connection", fake_connection)
    conn.wait_heartbeat = lambda timeout=None: SimpleNamespace(get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999")
    backend = AsyncArduPilotBackend(d.make_vehicle(), interface=iface, companion_heartbeat_sysid=250)
    assert backend.companion_heartbeat_sysid == 250
    assert iface.connect(1.0) is True
    assert calls["source_system"] == 250
    sent = conn.heartbeats
    assert sent == 1
    for _ in range(5):
        iface.poll_telemetry(0.0)
    assert conn.heartbeats == sent, "at most once per wall second"
    iface._companion_hb_last -= 2.0
    iface.poll_telemetry(0.0)
    assert conn.heartbeats == sent + 1


def test_default_connection_keeps_the_pymavlink_default_identity(monkeypatch):
    conn = HeartbeatConn()
    calls = {}

    def fake_connection(endpoint, **kw):
        calls.update(kw)
        return conn
    monkeypatch.setattr("uavx.flight.ardupilot_interface.mavutil.mavlink_connection", fake_connection)
    conn.wait_heartbeat = lambda timeout=None: SimpleNamespace(get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)
    ArduPilotFlightInterface(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999").connect(1.0)
    assert calls == {}


def test_home_position_is_parsed_into_the_world_frame():
    conn = d.FakeConn()
    iface = d.adapter(conn)
    conn.queue.append(d.FakeMsg("HOME_POSITION", x=-14.99465, y=-355.99896, z=-0.19))
    iface.poll_telemetry(0.05)
    assert iface.home_enu == pytest.approx(LIVE_HOME)


def test_failsafe_audit_never_writes_a_parameter():
    conn = d.FakeConn(params={k: 1.0 for k in AUDIT_PARAMS})
    iface = d.adapter(conn)
    assert iface.read_params(AUDIT_PARAMS) == {k: 1.0 for k in AUDIT_PARAMS}
    assert not [m for m in conn.sent if m[0] == "param_set"]


def test_audit_reaches_the_summary_and_does_not_block_a_flight():
    params = dict.fromkeys(AUDIT_PARAMS, 0.0)
    params.update(OFFICIAL)

    class Audited(ScriptedInterface):
        home_enu = LIVE_HOME

        def read_params(self, names):
            return params

    async def go():
        backend = backend_for(Audited())
        await backend._run_failsafe_audit()
        return backend
    audit = asyncio.run(go()).failsafe_audit
    assert audit.dead_reckoning == "UNREACHABLE_SIM_AHRS" and audit.home == "AT_SPAWN"
    json.dumps(audit.as_dict())


# =============================================================================
# Task 3: packet delivery reporting
# =============================================================================

def summary_for(tmp_path, pending, delivered):
    cfg = d.load_mission_config(d.VALIDATION_CONFIG)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    orch = d.SwarmOrchestrator(config=cfg, sim_mode="kinematic", is_smoke_test=True,
                               custom_log_dir=str(tmp_path / "run"), flight_backend="ardupilot",
                               uavsim_manifest=d.test_manifest(), uavsim_vehicle="v")
    pkt = SimpleNamespace(latency_ms=5.0, delivered_at_s=None, created_at_s=0.0)
    orch.relay_manager.pending_packets = [pkt] * pending
    orch.relay_manager.delivered_packets = [pkt] * delivered
    return orch, orch.metrics_logger.generate_summary(orch.planner, orch.relay_manager, orch.reconfig, orch.safety,
                                                      comms_downtime_s=0.0, duration_limit_s=300.0)


@pytest.mark.parametrize("pending,delivered,ratio,status,text", [
    (0, 0, None, "UNDEFINED_NO_PACKETS", "N/A (no packets generated)"),
    (5, 5, 0.5, "MEASURED", "0.500 (5/10 packets)"),
    (10, 0, 0.0, "MEASURED", "0.000 (0/10 packets)"),
    (0, 10, 1.0, "MEASURED", "1.000 (10/10 packets)"),
], ids=["zero", "partial", "none_delivered", "full"])
def test_human_and_machine_pdr_agree(tmp_path, caplog, pending, delivered, ratio, status, text):
    orch, summary = summary_for(tmp_path, pending, delivered)
    assert summary.packet_delivery_ratio == ratio and summary.packet_delivery_status == status
    path = orch.metrics_logger.save_summary_json(summary)
    saved = json.loads(Path(path or orch.metrics_logger.summary_file).read_text(encoding="utf-8"))
    assert saved["packet_delivery_ratio"] == ratio and saved["packet_delivery_status"] == status
    assert saved["phase_2_dtn_routing"]["packet_delivery_ratio"] == ratio
    with caplog.at_level(logging.INFO):
        orch.metrics_logger.log_summary(summary)
    assert f"Packet Delivery Ratio (PDR):  {text}" in caplog.text
    assert format_pdr(delivered, pending + delivered) == text


@pytest.mark.parametrize("data,ratio,status", [
    ({"total_packets_generated": 0, "total_packets_delivered": 0, "packet_delivery_ratio": 1.0},
     None, "UNDEFINED_NO_PACKETS"),                                       # what Phase 2D wrote for 0/0
    ({"total_packets_generated": 0, "total_packets_delivered": 0, "packet_delivery_ratio": None},
     None, "UNDEFINED_NO_PACKETS"),
    ({"total_packets_generated": 10, "total_packets_delivered": 5, "packet_delivery_ratio": 0.5}, 0.5, "MEASURED"),
    ({"total_packets_generated": 10, "total_packets_delivered": 10}, 1.0, "MEASURED"),
    ({"packet_delivery_ratio": 1.0}, 1.0, "MEASURED"),                    # counts absent: keep what was stored
    ({}, None, "UNDEFINED_NO_PACKETS"),
])
def test_verifier_pdr(tmp_path, data, ratio, status):
    (tmp_path / "flight_summary.json").write_text(json.dumps(data), encoding="utf-8")
    report = MetricsVerifier(tmp_path).verify()
    assert report.packet_delivery_ratio == ratio and report.packet_delivery_status == status
    out = json.loads(MetricsVerifier(tmp_path).save_verified_report_json().read_text(encoding="utf-8"))
    assert out["packet_delivery_ratio"] == ratio


def test_relay_manager_has_no_ratio_without_packets(tmp_path):
    orch, _ = summary_for(tmp_path, 0, 0)
    assert orch.relay_manager.packet_delivery_ratio is None
    assert orch.relay_manager.packet_loss_rate_percent is None


def test_pdr_helpers_preserve_valid_ratios():
    assert pdr_ratio(0, 0) is None and pdr_status(0) == "UNDEFINED_NO_PACKETS"
    assert pdr_ratio(3, 4) == 0.75 and pdr_status(4) == "MEASURED"


def test_operator_takeover_before_any_packet_does_not_claim_delivery(tmp_path, fault_backend, caplog):
    def operator(b, sim):
        if sim > 0.5:
            b.state.flight_mode = "LAND"
    fault_backend.script = operator
    with caplog.at_level(logging.INFO):
        orch, summary, backend = d.run_sim_mission(tmp_path)
    assert summary.total_packets_generated == 0
    assert summary.packet_delivery_ratio is None and summary.packet_delivery_status == "UNDEFINED_NO_PACKETS"
    assert "1.000 (0/0" not in caplog.text
    verified = json.loads((Path(orch.flight_logger.run_dir) / "verified_metrics_report.json").read_text(encoding="utf-8"))
    assert verified["packet_delivery_ratio"] is None
    assert "100%" not in (Path(orch.flight_logger.run_dir) / "milestones.log").read_text(encoding="utf-8")


def test_completed_mission_reports_its_measured_delivery(tmp_path, fault_backend):
    orch, summary, backend = d.run_sim_mission(tmp_path)
    assert summary.packet_delivery_status == "MEASURED" and summary.total_packets_generated > 0
    assert summary.packet_delivery_ratio == pytest.approx(
        summary.total_packets_delivered / summary.total_packets_generated)
    milestones = (Path(orch.flight_logger.run_dir) / "milestones.log").read_text(encoding="utf-8")
    assert f"PDR {format_pdr(summary.total_packets_delivered, summary.total_packets_generated)}" in milestones
