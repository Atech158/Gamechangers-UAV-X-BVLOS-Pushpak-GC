"""
Phase 2F-1c0: wall-clock deadline, in-flight hop safety supervision, SIGINT/SIGTERM recovery. MOCKED ONLY.

These tests drive the real SwarmOrchestrator with fake backends. They show the control logic; they are not a
validation of any failsafe on a real or simulated aircraft.
"""

import asyncio
import os
import signal
import time

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of, hop_orch
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401  (fixture)

V0, V1 = "ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"
GUIDANCE = ("goto_location", "takeoff")


class SafeFake(HopFake):
    """HopFake with the link/GPS/battery ages the FailsafeSupervisor reads, plus failsafe landings and timing."""
    ages = {}            # sysid -> {kind: age}
    rts_delay_s = {}     # sysid -> seconds return_to_spawn takes
    rts_hang = set()     # sysids whose return never finishes
    loops = []           # (uav_id, call, loop id) for every recovery/disconnect

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self.state.gps_fix_type = "FIX_3"
        self.state.flight_mode = "GUIDED"
        self.forced_land_requested = False
        self._rts_task = None
        self.mission_target_enu = None

    def rx_age_s(self, kind):
        return SafeFake.ages.get(int(self.vehicle.sysid), {}).get(kind, 0.1)

    async def takeoff(self, altitude_m=15.0):
        ok = await super().takeoff(altitude_m)
        self.state.flight_mode = "GUIDED"
        return ok

    async def return_to_spawn(self):
        SafeFake.loops.append((self.uav_id, "return_to_spawn", id(asyncio.get_running_loop())))
        sysid = int(self.vehicle.sysid)
        if sysid in SafeFake.rts_hang:
            self.calls.append(("return_to_spawn",))
            await asyncio.sleep(3600)
        await asyncio.sleep(SafeFake.rts_delay_s.get(sysid, 0.0))
        return await super().return_to_spawn()

    async def forced_land(self):
        self.calls.append(("forced_land",))
        self.rts_requested, self.forced_land_requested = True, True
        self.state.flight_mode = "LAND"
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True

    async def disconnect(self):
        SafeFake.loops.append((self.uav_id, "disconnect", id(asyncio.get_running_loop())))
        await super().disconnect()


@pytest.fixture
def safe(monkeypatch, fleet_fake):
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    SafeFake.ages, SafeFake.rts_delay_s, SafeFake.rts_hang, SafeFake.loops = {}, {}, set(), []
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", SafeFake)
    return SafeFake


def fast(extra_hop=None, extra_safety=None):
    def mutate(c):
        c.flight_backend.short_hop.update(hold_sim_s=1.0, dwell_sim_s=1.0, safety_tick_wall_s=0.05,
                                          recovery_confirm_wall_s=0.3, leg_timeout_wall_s=5.0, **(extra_hop or {}))
        if extra_safety:
            c.flight_backend.fleet_safety.update(**extra_safety)
    return mutate


def all_called(name):
    """Condition: every vehicle has already received `name` (e.g. its takeoff or its leg goto)."""
    return lambda: HopFake.instances and all(calls_of(f, name) for f in HopFake.instances)


def at_phase(orch, phase, action, when=None):
    """Run action(orch) once, the first time the mission is in `phase` and `when()` holds (hooked on the deadline
    check, which every stage and the safety loop call)."""
    original, fired = orch._deadline_check, []

    def hooked():
        if not fired and orch._mission_phase == phase and (when is None or when()):
            fired.append(True)
            action(orch)
        original()
    orch._deadline_check = hooked
    return fired


def expire_deadline(orch):
    orch._deadline_epoch_s = time.time() - 1.0


def fakes(safe):
    return {f.uav_id: f for f in safe.instances}


def run(orch):
    return asyncio.run(orch.run(max_duration_s=600.0))


def assert_recovered_and_confirmed(orch, safe, both=True):
    tl = orch.safety_timeline
    assert tl["recovery_started_epoch_s"] is not None and tl["recovery_completed_epoch_s"] is not None
    assert tl["recovery_started_epoch_s"] <= tl["recovery_completed_epoch_s"]
    assert tl["recovery_status"] == "CONFIRMED_LANDED_DISARMED" and tl["airborne_after_recovery"] == []
    for f in safe.instances:
        assert not f.state.armed and f.state.relative_altitude_m <= 0.5
    if both:
        assert HopFake.recovery_order == [V0, V1]            # staggered, lowest layer first, one each


def guidance_after_stop(fake, stop_index):
    return [c for c in fake.calls[stop_index:] if c[0] == "goto_location"]


# =============================================================================== 1. wall-clock deadline

def test_deadline_defaults_to_process_start_and_cli_epoch_overrides(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    assert orch.safety_timeline["deadline_source"].startswith("PROCESS_START+720")
    assert 700 < orch._deadline_epoch_s - time.time() <= 720
    orch2 = hop_orch(tmp_path, fast(), deadline_epoch_s=1234.0)
    assert orch2._deadline_epoch_s == 1234.0 and orch2.safety_timeline["deadline_source"] == "CLI_DEADLINE_EPOCH"


def test_deadline_already_expired_before_takeoff_sends_no_takeoff(safe, tmp_path):
    orch = hop_orch(tmp_path, fast(), deadline_epoch_s=time.time() - 5)    # e.g. simulator start-up ate the budget
    run(orch)
    assert orch._termination_reason == "WALL_CLOCK_DEADLINE"
    assert orch.safety_timeline["deadline_activated"]["phase"] == "INIT"
    for f in safe.instances:
        assert not calls_of(f, "takeoff") and not calls_of(f, "goto_location") and not calls_of(f, "return_to_spawn")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"   # nothing ever left the ground


@pytest.mark.parametrize("phase", ["TAKEOFF", "HOLD", "LEG", "DWELL"])
def test_deadline_in_each_flight_stage_stops_progression_then_staggered_recovery(safe, tmp_path, phase):
    if phase == "LEG":
        HopFake.frozen_sysids = {1, 2}            # still flying the leg when the deadline hits
    orch = hop_orch(tmp_path, fast())
    when = {"TAKEOFF": all_called("takeoff"), "LEG": all_called("goto_location")}.get(phase)
    fired = at_phase(orch, phase, expire_deadline, when)
    run(orch)
    assert fired
    tl = orch.safety_timeline
    assert orch._termination_reason == "WALL_CLOCK_DEADLINE"
    assert tl["deadline_activated"]["phase"] == phase and tl["stop"]["phase"] == phase
    assert tl["deadline_activated"]["epoch_s"] <= tl["recovery_started_epoch_s"]
    assert_recovered_and_confirmed(orch, safe)
    f = fakes(safe)
    if phase in ("TAKEOFF", "HOLD"):
        assert not calls_of(f[V0], "goto_location") and not calls_of(f[V1], "goto_location")
    if phase == "TAKEOFF":
        assert all(len(calls_of(x, "takeoff")) == 1 for x in safe.instances)   # mid-climb: then recovery
    if phase == "LEG":
        for v in (V0, V1):
            assert orch.short_hop_result["legs"][v]["outcome"] == "STOPPED"
            assert len(calls_of(f[v], "goto_location")) == 1                # no further leg after the deadline
    if phase != "DWELL":
        assert orch.short_hop_result.get("phase") != "DONE"


def test_deadline_during_recovery_never_abandons_recovery(safe, tmp_path):
    safe.rts_delay_s = {1: 0.4, 2: 0.4}
    orch = hop_orch(tmp_path, fast())
    fired = at_phase(orch, "RECOVERY", expire_deadline)
    run(orch)
    assert fired
    tl = orch.safety_timeline
    assert tl["deadline_activated"]["phase"] == "RECOVERY"
    assert tl["stop"] is None                                         # nothing was "stopped": recovery carried on
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    assert_recovered_and_confirmed(orch, safe)


# =============================================================================== 2. in-flight safety

def set_battery(sysid, pct):
    def act(orch):
        fake = next(f for f in HopFake.instances if int(f.vehicle.sysid) == sysid)
        fake.state.battery_percentage = pct
    return act


def test_low_battery_on_one_vehicle_stops_its_guidance_and_recovers_fleet_staggered(safe, tmp_path):
    HopFake.frozen_sysids = {1}
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "LEG", set_battery(1, 15.0), all_called("goto_location"))   # below the 20 % return threshold
    run(orch)
    tl = orch.safety_timeline
    assert orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert tl["stop"]["reason"] == "SAFETY_RECOVERY_REQUIRED" and V0 in tl["stop"]["detail"]
    assert orch._hop_recovery_required == {V0: "BATTERY_RTH_REQUESTED"}
    assert orch.short_hop_result["legs"][V0]["outcome"] == "SUSPENDED"
    f = fakes(safe)
    assert len(calls_of(f[V0], "goto_location")) == 1
    for name in ("land", "forced_land", "land_if_open_ground"):
        assert not calls_of(f[V1], name)                            # nothing meant for vehicle 0 reaches vehicle 1
    assert_recovered_and_confirmed(orch, safe)


def test_critical_battery_with_position_goes_through_the_staggered_queue(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", set_battery(2, 5.0))
    run(orch)
    assert orch._hop_recovery_required.get(V1) == "BATTERY_CRITICAL_BATTERY"
    assert not calls_of(fakes(safe)[V1], "forced_land")              # a position is known: guarded return, no LAND
    # 2F-1c-C (battery-aware landing): the critical vehicle now lands FIRST because that is verified safe; before
    # 2F-1c-C this expected the default order [V0, V1]. Every other check of the helper is kept.
    assert_recovered_and_confirmed(orch, safe, both=False)
    assert HopFake.recovery_order == [V1, V0]                         # staggered, one each, critical battery first
    assert any(d["uav"] == V1 and d["decision"] == "PRIORITY_CHANGE" for d in orch.safety_timeline["landing_decisions"])


def test_critical_battery_without_gps_forced_landing_on_that_vehicle_only(safe, tmp_path):
    def act(orch):
        set_battery(2, 5.0)(orch)
        safe.ages[2] = {"gps": 60.0}                                # existing policy: no transit possible
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", act)
    run(orch)
    f = fakes(safe)
    assert calls_of(f[V1], "forced_land") and not calls_of(f[V0], "forced_land")
    assert orch.vehicle_outcomes.get(V1) == "FAILSAFE_FORCED_LANDING"
    assert not calls_of(f[V1], "return_to_spawn")                   # never re-commanded after its own landing
    assert calls_of(f[V0], "return_to_spawn")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_link_loss_suspends_one_vehicle_while_the_other_completes_its_leg(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", lambda o: safe.ages.__setitem__(1, {"position": 20.0}))    # > 15 s: LINK_LOST
    # 2F-1c-C: a TRANSIENT loss (the policy's "suspend, resume on recovery"): the link is back when recovery starts.
    # Before 2F-1c-C the stale vehicle was sent a return anyway and this fake reported success; now a vehicle without a
    # fresh link is never commanded (permanent loss: test_phase2f_1c_c_landing.py). All assertions below unchanged.
    recover = orch._recover_fleet_staggered

    async def link_back_then_recover(vehicles):
        safe.ages.pop(1, None)
        await recover(vehicles)
    orch._recover_fleet_staggered = link_back_then_recover
    run(orch)
    f = fakes(safe)
    legs = orch.short_hop_result["legs"]
    assert legs[V0]["outcome"] == "SUSPENDED" and not calls_of(f[V0], "goto_location")
    assert legs[V1]["outcome"] == "ARRIVED" and len(calls_of(f[V1], "goto_location")) == 1
    assert orch._termination_reason == "SHORT_HOP_PARTIAL"           # the other vehicle stayed operational
    kinds = {(e["uav"], e["kind"]) for e in orch.safety_timeline["safety_events"]}
    assert (V0, "FAILSAFE_LINK_LOST") in kinds and not any(u == V1 for u, _ in kinds)
    assert_recovered_and_confirmed(orch, safe)


def test_geofence_breach_stops_guidance_and_recovers(safe, tmp_path):
    HopFake.frozen_sysids = {2}

    def breach(orch):
        fakes(safe)[V1].state.local_x_m = 5000.0                    # outside the configured arena
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "LEG", breach, all_called("goto_location"))
    run(orch)
    assert orch._hop_recovery_required.get(V1) == "GEOFENCE"
    assert orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert orch.safety.geofence_violations >= 1
    assert_recovered_and_confirmed(orch, safe)


def test_both_vehicles_needing_recovery_are_landed_one_at_a_time(safe, tmp_path):
    def both(orch):
        set_battery(1, 15.0)(orch)
        set_battery(2, 15.0)(orch)
    safe.rts_delay_s = {1: 0.2, 2: 0.2}
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", both)
    run(orch)
    assert set(orch._hop_recovery_required) == {V0, V1}
    assert_recovered_and_confirmed(orch, safe)
    seq = [(u, c) for u, c, _ in safe.loops if c == "return_to_spawn"]
    assert seq == [(V0, "return_to_spawn"), (V1, "return_to_spawn")]


def test_operator_takeover_isolates_that_vehicle_and_shutdown_reports_unconfirmed_while_it_flies(safe, tmp_path):
    def takeover(orch):
        fakes(safe)[V0].state.flight_mode = "LOITER"                # operator switched mode on vehicle 0
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", takeover)
    run(orch)
    f = fakes(safe)
    assert orch.vehicle_outcomes.get(V0) == "OPERATOR_TAKEOVER"
    assert not calls_of(f[V0], "goto_location") and not calls_of(f[V0], "return_to_spawn")   # it is the operator's
    assert orch.short_hop_result["legs"][V1]["outcome"] == "ARRIVED"
    tl = orch.safety_timeline
    assert tl["recovery_status"] == "BLOCKED" and tl["airborne_after_recovery"] == [V0]
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"         # never success while it is still airborne
    assert tl["termination_before_recovery"] == "SHORT_HOP_PARTIAL"


def test_recovery_timeout_locks_zone_continues_queue_and_reports_blocked(safe, tmp_path):
    safe.rts_hang = {1}
    orch = hop_orch(tmp_path, fast(extra_safety={"recovery_timeout_wall_s": 0.3}))
    run(orch)
    summary = orch.landing_scheduler.summary()
    assert summary[V0]["state"] == "BLOCKED" and summary[V0]["reason"] == "RECOVERY_TIMEOUT"
    assert summary[V1]["state"] == "LANDED"                          # the queue moved on
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"
    assert orch.safety_timeline["airborne_after_recovery"] == [V0]
    assert orch.safety_timeline["termination_before_recovery"] == "SHORT_HOP_COMPLETE"


def test_safety_loop_runs_through_recovery_and_stops_after_confirmation(safe, tmp_path):
    safe.rts_delay_s = {1: 0.3, 2: 0.3}
    orch = hop_orch(tmp_path, fast())
    seen = []
    original = orch._hop_safety_tick

    async def spy():
        seen.append(orch._mission_phase)
        await original()
    orch._hop_safety_tick = spy
    run(orch)
    assert "RECOVERY" in seen and {"HOLD", "DWELL"} & set(seen)
    assert orch._hop_safety_task is None


# =============================================================================== 3. SIGINT / SIGTERM

def send_signal(sig=signal.SIGINT, times=1):
    def act(orch):
        for _ in range(times):
            os.kill(os.getpid(), sig)
    return act


@pytest.mark.parametrize("phase", ["TAKEOFF", "HOLD", "LEG"])
def test_sigint_in_flight_stops_progression_and_recovers_in_the_same_event_loop(safe, tmp_path, phase, monkeypatch):
    if phase == "LEG":
        HopFake.frozen_sysids = {1, 2}
    if phase == "TAKEOFF":
        climb = SafeFake.takeoff

        async def slow_climb(self, altitude_m=15.0):          # Ctrl-C while both vehicles are still climbing
            # 2F-1c-B: the vehicles are genuinely part-way up when the signal arrives (armed, 40 % of the layer).
            # Before 2F-1c-B the stop waited for the climb to finish; now the climb is interrupted mid-air, the
            # vehicles hold, and the same staggered recovery follows. Every assertion below is unchanged.
            self.state.armed, self.state.in_air, self.state.flight_mode = True, True, "GUIDED"
            self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[0], self.vehicle.spawn_enu[1]
            self.state.relative_altitude_m = altitude_m * 0.4
            if int(self.vehicle.sysid) == 1:
                os.kill(os.getpid(), signal.SIGINT)
            await asyncio.sleep(0.3)
            return await climb(self, altitude_m)
        monkeypatch.setattr(SafeFake, "takeoff", slow_climb)
    orch = hop_orch(tmp_path, fast())
    if phase != "TAKEOFF":
        at_phase(orch, phase, send_signal(), all_called("goto_location") if phase == "LEG" else None)
    run(orch)
    tl = orch.safety_timeline
    assert orch._termination_reason == "OPERATOR_SIGINT"
    assert tl["signals"][0]["phase"] == phase
    assert tl["signals"][0]["effect"] == "STOP_PROGRESSION_THEN_STAGGERED_RECOVERY"
    assert_recovered_and_confirmed(orch, safe)
    # Recovery ran in the mission's own loop, and the links were closed only afterwards.
    loops = {lid for _, _, lid in safe.loops}
    assert len(loops) == 1
    order = [c for _, c, _ in safe.loops]
    assert order.index("disconnect") > max(i for i, c in enumerate(order) if c == "return_to_spawn")
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler    # handlers removed afterwards


def test_sigint_during_landing_does_not_start_a_second_recovery(safe, tmp_path):
    safe.rts_delay_s = {1: 0.3, 2: 0.3}
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "RECOVERY", send_signal())
    run(orch)
    tl = orch.safety_timeline
    assert tl["signals"] and tl["signals"][0]["phase"] == "RECOVERY"
    assert tl["signals"][0]["effect"] == "IGNORED_RECOVERY_ALREADY_OWNED"
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    for f in safe.instances:
        assert len(calls_of(f, "return_to_spawn")) == 1
    assert_recovered_and_confirmed(orch, safe)


def test_repeated_sigint_and_sigterm_give_one_stop_and_one_recovery(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    at_phase(orch, "HOLD", send_signal(signal.SIGINT, times=3))
    run(orch)
    tl = orch.safety_timeline
    effects = [s["effect"] for s in tl["signals"]]
    assert effects[0] == "STOP_PROGRESSION_THEN_STAGGERED_RECOVERY"
    assert len(effects) >= 2 and all(e == "IGNORED_RECOVERY_ALREADY_OWNED" for e in effects[1:])
    for f in safe.instances:
        assert len(calls_of(f, "return_to_spawn")) == 1
    assert_recovered_and_confirmed(orch, safe)

    orch2 = hop_orch(tmp_path, fast())
    HopFake.recovery_order = []
    at_phase(orch2, "HOLD", send_signal(signal.SIGTERM))
    run(orch2)
    assert orch2._termination_reason == "OPERATOR_SIGTERM"


def test_second_shutdown_call_returns_the_first_result_without_new_commands(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    first = run(orch)
    counts = {f.uav_id: len(f.calls) for f in safe.instances}
    again = asyncio.run(orch.shutdown())                            # e.g. the KeyboardInterrupt fallback in main()
    assert again is first
    assert {f.uav_id: len(f.calls) for f in safe.instances} == counts


def test_interrupted_shutdown_is_never_restarted(safe, tmp_path):
    orch = hop_orch(tmp_path, fast())
    orch._shutdown_started = True                                   # a previous shutdown died half-way
    assert asyncio.run(orch.shutdown()) is None
    for f in safe.instances:
        assert not calls_of(f, "return_to_spawn")


def test_single_uav_path_has_no_signal_handlers_or_deadline(tmp_path):
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config("config/default_mission.yaml")
    cfg.logging.output_dir = str(tmp_path / "m")
    orch = SwarmOrchestrator(config=cfg, sim_mode="realtime", is_smoke_test=True, custom_log_dir=str(tmp_path / "r"))
    assert orch._deadline_epoch_s is None and orch.altitude_plan is None
    assert orch._progress_stopped() is False
