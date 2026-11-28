"""
Phase 2F-1c-E: recovery supervisor. MOCKED ONLY: fake backends and fake files.
These tests exercise control and evidence logic; they say nothing about a real or simulated aircraft, and nothing here
protects vehicles after the mission process has died (see STEP_2F_1C_E_REPORT.md §4).
"""

import asyncio
import json
import os
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.flight.fleet_safety import AltitudePlan, FleetSafetyConfig, LandingScheduler, RecoveryState
from uavx.flight.recovery_supervisor import (
    FinalStatus, Liveness, RecoveryWatch, WatchStatus, assess_final_state, classify_liveness, write_liveness,
)
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of, hop_orch
from uavx.tests.test_phase2f_1b_fleet_safety import ids
from uavx.tests.test_phase2f_1c0_safety import fast
from uavx.tests.test_phase2f_1c_b_climb import ClimbFake, cf, fleet, multi_orch, takeoff_then_shutdown  # noqa: F401
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401

V = [f"ardupilot_iris_gimbal_{i}" for i in range(6)]
CFG = FleetSafetyConfig()
CHECKER = os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "check_mission_liveness.py")


def st(armed=False, alt=0.0):
    return SimpleNamespace(armed=armed, relative_altitude_m=alt)


FRESH = {"heartbeat": 0.2, "position": 0.2}


def init(tmp_path, n=2):
    orch = hop_orch(tmp_path, fast()) if n == 2 else multi_orch(tmp_path, n)
    assert asyncio.run(orch.initialize()) is True
    return orch


def fly_all(orch, cf):
    """Put every vehicle airborne at a legal standoff.

    Official pads are 6 m apart. A fixture that leaves 4 or 6 vehicles hovering
    over their pads is inside the 22 m clearance / 20 m R_SAFE bubble, so recovery
    correctly refuses a normal return-to-spawn and uses land_if_open_ground
    instead. Launch clearance would already have moved them; the fixture must too.
    """
    pads = [v.pad for v in orch.fleet_identities]
    need = orch._pad_clearance_m()
    origin_x = max(p[0] for p in pads) if pads else 0.0
    origin_y = pads[0][1] if pads else 0.0
    for i, (u, f) in enumerate(fleet(cf).items()):
        f.state.armed, f.state.in_air = True, True
        f.state.relative_altitude_m = orch.altitude_plan.altitude(u)
        f.state.local_x_m = origin_x + need + i * need
        f.state.local_y_m = origin_y


# =============================================================================== 1. final state: evidence only

@pytest.mark.parametrize("state,ages,expected", [
    (st(False, 0.0), FRESH, FinalStatus.CONFIRMED_LANDED_DISARMED),
    (st(False, 0.0), None, FinalStatus.CONFIRMED_LANDED_DISARMED),              # stand-in without age evidence
    (st(True, 0.0), FRESH, FinalStatus.ARMED_OR_AIRBORNE),
    (st(True, 12.0), FRESH, FinalStatus.ARMED_OR_AIRBORNE),
    (st(True, 12.0), {"heartbeat": 99.0, "position": 99.0}, FinalStatus.ARMED_OR_AIRBORNE),   # never a success
    (st(False, 12.0), FRESH, FinalStatus.CONTRADICTORY),                        # disarmed in the air
    (st(False, float("nan")), FRESH, FinalStatus.CONTRADICTORY),                # before step E: counted as landed
    (st(False, float("inf")), FRESH, FinalStatus.CONTRADICTORY),
    (SimpleNamespace(armed=None, relative_altitude_m=0.0), FRESH, FinalStatus.CONTRADICTORY),
    (st(False, 0.0), {"heartbeat": 9.0, "position": 0.2}, FinalStatus.STALE_UNCONFIRMED),
    (st(False, 0.0), {"heartbeat": 0.2, "position": 9.0}, FinalStatus.STALE_UNCONFIRMED),
    (st(False, 0.0), {"heartbeat": None, "position": 0.2}, FinalStatus.STALE_UNCONFIRMED),
    (st(False, 0.0), {"heartbeat": float("nan"), "position": 0.2}, FinalStatus.STALE_UNCONFIRMED),
    (None, FRESH, FinalStatus.MISSING),
])
def test_landed_only_on_fresh_finite_consistent_evidence(state, ages, expected):
    a = assess_final_state(state, ages)
    assert a.status == expected
    assert a.confirmed is (expected == FinalStatus.CONFIRMED_LANDED_DISARMED)


# =============================================================================== 2. recovery watch

def test_watch_detects_a_stall_and_keeps_the_first_abnormal_verdict():
    t = {"now": 0.0}
    w = RecoveryWatch(stall_wall_s=5.0, clock=lambda: t["now"])
    w.start()
    t["now"] = 4.9
    assert not w.is_stalled()
    w.progress("queue")
    t["now"] = 9.8
    assert not w.is_stalled()
    t["now"] = 10.0
    assert w.is_stalled()
    w.finish(WatchStatus.STALLED, "x")
    w.finish(WatchStatus.COMPLETED)
    assert w.status == WatchStatus.STALLED and not w.healthy


# =============================================================================== 3. explicit transitions

@pytest.mark.parametrize("n", (2, 4, 6))
def test_illegal_recovery_transitions_are_refused_recorded_and_need_a_human(n):
    fl = ids(n)
    s = LandingScheduler(fl, AltitudePlan(CFG, fl, 100.0), CFG)
    pos = {v.name: (v.pad[0], v.pad[1], s.recs[v.name].layer) for v in fl}
    first = s.next_release(pos)
    s.mark_landed(first, disarmed=True)
    s.mark_blocked(first, "LATE_TIMEOUT")                       # LANDED is terminal
    assert s.recs[first].state == RecoveryState.LANDED
    other = s.order[-1]
    s.declare_emergency(other, (0.0, 0.0), "FORCED_LAND")
    assert s._transition(other, RecoveryState.RECOVERING, "release an emergency") is False
    assert s.recs[other].state == RecoveryState.EMERGENCY
    assert [(v["from"], v["to"]) for v in s.violations] == [("LANDED", "BLOCKED"), ("EMERGENCY", "RECOVERING")]
    assert any("ILLEGAL_RECOVERY_TRANSITION" in r for r in s.operator_interventions[first])
    assert [(h["from"], h["to"]) for h in s.history[:2]] == [("QUEUED", "RECOVERING"), ("RECOVERING", "LANDED")]


@pytest.mark.parametrize("n", (2, 4, 6))
def test_nominal_recovery_records_every_transition_and_confirms_each_vehicle(cf, tmp_path, n):
    orch = multi_orch(tmp_path, n)
    asyncio.run(takeoff_then_shutdown(orch))
    tl = orch.safety_timeline
    assert tl["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert tl["recovery_supervisor"]["status"] == "COMPLETED"
    assert {u: v["status"] for u, v in tl["final_vehicle_status"].items()} == \
        {u: "CONFIRMED_LANDED_DISARMED" for u in V[:n]}
    pairs = [(h["uav"], h["from"], h["to"]) for h in tl["recovery_transitions"]]
    for u in V[:n]:
        assert (u, "QUEUED", "RECOVERING") in pairs and (u, "RECOVERING", "LANDED") in pairs
    assert tl["recovery_transition_violations"] == []


# =============================================================================== 4. supervisor fault and stall

@pytest.mark.parametrize("n", (2, 4, 6))
def test_recovery_loop_exception_is_a_fault_never_a_success(cf, tmp_path, n, monkeypatch):
    orch = init(tmp_path, n)
    fly_all(orch, cf)

    async def broken(self):
        raise RuntimeError("synthetic recovery fault")
    monkeypatch.setattr(ClimbFake, "return_to_spawn", broken)
    asyncio.run(orch.shutdown())
    tl = orch.safety_timeline
    assert tl["recovery_supervisor"]["status"] == "FAULT" and "synthetic" in tl["recovery_supervisor"]["detail"]
    assert tl["recovery_status"] == "BLOCKED" and orch._termination_reason == "RECOVERY_UNCONFIRMED"
    assert set(tl["airborne_after_recovery"]) == set(V[:n])
    assert any("RECOVERY_SUPERVISOR_FAULT" in r for r in tl["operator_interventions"]["_recovery_supervisor"])
    for f in fleet(cf).values():                                # one attempt only, then nothing else commanded
        assert not calls_of(f, "land_if_open_ground") and not calls_of(f, "forced_land")


def test_fault_after_every_vehicle_landed_is_operator_intervention_not_success(cf, tmp_path, monkeypatch):
    orch = init(tmp_path)
    fly_all(orch, cf)
    orig, fired = LandingScheduler.summary, []

    def once(self):                                   # the recovery loop's last call raises, once
        if not fired:
            fired.append(1)
            raise RuntimeError("late fault")
        return orig(self)
    monkeypatch.setattr(LandingScheduler, "summary", once)
    asyncio.run(orch.shutdown())
    tl = orch.safety_timeline
    assert tl["recovery_supervisor"]["status"] == "FAULT"
    assert tl["airborne_after_recovery"] == []
    assert tl["recovery_status"] == "LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED"
    assert orch._termination_reason == "RECOVERY_OPERATOR_INTERVENTION"


@pytest.mark.parametrize("evidence", ["stop", "blocked", "crash"])
def test_disarmed_after_safety_event_is_not_reported_as_normal_landing(cf, tmp_path, caplog, evidence):
    orch = init(tmp_path)
    if evidence == "stop":
        orch._termination_reason = "SAFETY_RECOVERY_REQUIRED"
    elif evidence == "blocked":
        orch.landing_scheduler = LandingScheduler(orch.fleet_identities, orch.altitude_plan, orch.fleet_safety_cfg)
        orch.landing_scheduler.mark_blocked(V[0], "RECOVERY_OPERATOR_OVERRIDE")
    else:
        orch.drones[V[0]].iface = SimpleNamespace(failsafe_log=[{"text": "Crash: Disarming"}])
    asyncio.run(orch._confirm_fleet_recovery(0))
    assert orch.safety_timeline["recovery_status"] == "DISARMED_ATTENTION_REQUIRED"
    assert "Recovery confirmed: every vehicle landed and disarmed" not in caplog.text


@pytest.mark.parametrize("n", (2, 4, 6))
def test_stalled_recovery_loop_is_cancelled_and_reported_never_hangs(cf, tmp_path, n):
    orch = init(tmp_path, n)
    fly_all(orch, cf)
    orch.recovery_stall_wall_s = 0.4
    hung = fleet(cf)[V[n - 1]]

    async def hang():
        hung.calls.append(("hold",))
        await asyncio.sleep(60)
    hung.hold = hang
    t0 = time.monotonic()
    asyncio.run(orch.shutdown())
    assert time.monotonic() - t0 < 10.0
    tl = orch.safety_timeline
    assert tl["recovery_supervisor"]["status"] == "STALLED"
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"
    rec = [r for r in tl["commands"] if r["uav"] == V[n - 1] and r["op"] == "hold"][-1]
    assert rec["status"] == "DELIVERY_UNKNOWN"                       # cancelled mid-command: not assumed received
    for f in fleet(cf).values():
        assert not calls_of(f, "return_to_spawn")                  # nothing released after the stall


# =============================================================================== 5. stale / contradictory at the end

@pytest.mark.parametrize("bad", ["stale_heartbeat", "stale_position", "nan_alt", "disarmed_in_air"])
def test_confirmation_refuses_stale_missing_or_contradictory_state(cf, tmp_path, bad):
    orch = init(tmp_path)
    for f in fleet(cf).values():
        f.state.armed, f.state.relative_altitude_m = False, 0.0
    f1 = fleet(cf)[V[1]]
    if bad == "stale_heartbeat":
        ClimbFake.ages[2] = {"heartbeat": 30.0}
    elif bad == "stale_position":
        ClimbFake.ages[2] = {"position": 30.0}
    elif bad == "nan_alt":
        f1.state.relative_altitude_m = float("nan")
    else:
        f1.state.relative_altitude_m = 15.0
    asyncio.run(orch._confirm_fleet_recovery(0.2))
    tl = orch.safety_timeline
    assert tl["recovery_status"] == "BLOCKED" and orch._termination_reason == "RECOVERY_UNCONFIRMED"
    assert tl["airborne_after_recovery"] == [V[1]]
    assert tl["final_vehicle_status"][V[1]]["status"] in ("STALE_UNCONFIRMED", "CONTRADICTORY")
    assert tl["final_vehicle_status"][V[0]]["status"] == "CONFIRMED_LANDED_DISARMED"


# =============================================================================== 6. isolation of commands

@pytest.mark.parametrize("n", (2, 4, 6))
def test_one_vehicles_identity_fault_never_redirects_commands_to_another(cf, tmp_path, n):
    orch = init(tmp_path, n)
    fly_all(orch, cf)
    bad = V[1]
    fleet(cf)[bad].iface._target_system = 1                     # bound to V0's sysid: would steer V0
    asyncio.run(orch.shutdown())
    calls = {u: [c[0] for c in f.calls if c[0] not in ("connect", "disconnect")] for u, f in fleet(cf).items()}
    assert calls[bad] == []                                     # nothing on the mis-bound link
    for r in orch.safety_timeline["commands"]:
        if r["uav"] == bad:
            assert r["status"] == "COMMAND_FAILED" and "identity" in r["detail"]
    for u in V[:n]:
        if u != bad:
            assert calls[u].count("return_to_spawn") == 1      # each only its own recovery, once
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED" and bad in orch.safety_timeline["airborne_after_recovery"]


def test_swapped_bindings_command_neither_vehicle(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    fleet(cf)[V[0]].iface._target_system, fleet(cf)[V[1]].iface._target_system = 2, 1
    asyncio.run(orch.shutdown())
    for f in fleet(cf).values():
        assert not [c for c in f.calls if c[0] in ("hold", "return_to_spawn", "land_if_open_ground", "forced_land")]
    assert set(orch.safety_timeline["airborne_after_recovery"]) == {V[0], V[1]}


# =============================================================================== 7. duplicates, signals, restart

def test_second_shutdown_during_recovery_starts_no_second_recovery(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)

    async def scenario():
        first = asyncio.create_task(orch.shutdown())
        await asyncio.sleep(0.01)
        second = await orch.shutdown()
        return await first, second
    first, second = asyncio.run(scenario())
    assert second is None and first is not None
    for f in fleet(cf).values():
        assert len(calls_of(f, "return_to_spawn")) == 1
    assert asyncio.run(orch.shutdown()) is first                  # after completion: the same result, nothing new


@pytest.mark.parametrize("n", (4, 6))
def test_repeated_stop_signals_give_one_recovery_per_vehicle(cf, tmp_path, n):
    orch = multi_orch(tmp_path, n)

    def fire(f):
        for _ in range(4):
            orch._on_stop_signal("SIGTERM")
    cf.inject[(1, 4)] = fire
    asyncio.run(takeoff_then_shutdown(orch))
    effects = [s["effect"] for s in orch.safety_timeline["signals"]]
    assert effects[0] == "STOP_PROGRESSION_THEN_STAGGERED_RECOVERY" and len(effects) == 4
    # Official 6 m pads launch in serial waves (22 m clearance). SIGTERM during the
    # first climb must not invent recoveries for vehicles that never left the pad.
    launched = [f for f in fleet(cf).values() if any(c[0] == "takeoff" for c in f.calls)]
    assert launched
    for f in launched:
        assert len(calls_of(f, "return_to_spawn")) == 1
    for f in fleet(cf).values():
        if f not in launched:
            assert len(calls_of(f, "return_to_spawn")) == 0
    assert cf.max_concurrent_recoveries == 1


@pytest.mark.parametrize("n", (2, 4, 6))
def test_restarted_recovery_never_recommands_landed_vehicles(cf, tmp_path, n):
    orch = init(tmp_path, n)
    fly_all(orch, cf)
    asyncio.run(orch._supervised_recovery(V[:n]))
    before = {u: len(f.calls) for u, f in fleet(cf).items()}
    asyncio.run(orch._supervised_recovery(V[:n]))               # a supervisor restart over the same vehicles
    assert {u: len(f.calls) for u, f in fleet(cf).items()} == before
    assert set(orch.safety_timeline["recovery_skipped_already_landed"]) == set(V[:n])


def test_restart_after_a_stall_recovers_only_the_vehicles_still_airborne(cf, tmp_path):
    orch = init(tmp_path, 4)
    fly_all(orch, cf)
    orch.recovery_stall_wall_s = 0.4
    f = fleet(cf)
    orig_hold = ClimbFake.hold
    state = {"hang": True}

    async def maybe_hang(self):
        if self.uav_id == V[2] and state["hang"]:
            await asyncio.sleep(60)
        return await orig_hold(self)
    ClimbFake.hold = maybe_hang
    try:
        asyncio.run(orch._supervised_recovery(V[:4]))
        assert orch.recovery_watch.status == WatchStatus.STALLED
        state["hang"] = False
        for u in (V[0], V[1]):                                    # these two landed by other means meanwhile
            f[u].state.armed, f[u].state.relative_altitude_m = False, 0.0
        asyncio.run(orch._supervised_recovery(V[:4]))
    finally:
        ClimbFake.hold = orig_hold
    assert orch.recovery_watch.status == WatchStatus.COMPLETED
    assert not calls_of(f[V[0]], "return_to_spawn") and not calls_of(f[V[1]], "return_to_spawn")
    assert len(calls_of(f[V[2]], "return_to_spawn")) == 1 and len(calls_of(f[V[3]], "return_to_spawn")) == 1


# =============================================================================== 8. liveness record (read-only)

def test_liveness_classification(tmp_path):
    p = str(tmp_path / "live.json")
    assert classify_liveness(p).state == Liveness.MISSING
    (tmp_path / "live.json").write_text("{not json")
    assert classify_liveness(p).state == Liveness.CORRUPT
    rec = {"epoch_s": 1000.0, "vehicles": {"a": {"armed": True, "alt_m": 20.0}, "b": {"armed": False, "alt_m": 0.0},
                                           "c": {"armed": False, "alt_m": float("nan")}}}
    assert write_liveness(p, rec) and not os.path.exists(p + ".tmp")
    assert classify_liveness(p, now_epoch=1005.0).state == Liveness.ALIVE
    v = classify_liveness(p, now_epoch=1011.0)
    assert v.state == Liveness.STALE and v.airborne == ["a", "c"]           # NaN altitude is not "down"
    assert classify_liveness(p, now_epoch=900.0).state == Liveness.CORRUPT   # from the future
    write_liveness(p, dict(rec, final=True, recovery_status="BLOCKED"))
    assert classify_liveness(p, now_epoch=99999.0).state == Liveness.FINISHED
    assert write_liveness(str(tmp_path / "no" / "such" / "dir.json"), rec) is False   # never raises


@pytest.mark.parametrize("record,now,code", [
    ({"epoch_s": 100.0, "vehicles": {}}, 105.0, 0),
    ({"epoch_s": 100.0, "vehicles": {"a": {"armed": True, "alt_m": 20}}}, 200.0, 2),
    ({"epoch_s": 100.0, "final": True, "recovery_status": "CONFIRMED_LANDED_DISARMED", "vehicles": {}}, 999.0, 0),
    ({"epoch_s": 100.0, "final": True, "recovery_status": "BLOCKED", "vehicles": {}}, 999.0, 3),
])
def test_checker_exit_codes(tmp_path, monkeypatch, record, now, code):
    import importlib.util
    spec = importlib.util.spec_from_file_location("check_mission_liveness", CHECKER)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    p = tmp_path / "l.json"
    p.write_text(json.dumps(record))
    monkeypatch.setattr(mod.time if hasattr(mod, "time") else time, "time", lambda: now)
    import uavx.flight.recovery_supervisor as rs
    monkeypatch.setattr(rs.time, "time", lambda: now)
    assert mod.main([str(p)]) == code
    assert mod.main([str(tmp_path / "missing.json")]) == 1


def test_mission_writes_liveness_and_a_final_record(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    v = classify_liveness(orch.liveness_path)
    assert v.state == Liveness.FINISHED and v.record["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert v.airborne == [] and v.record["seq"] >= 2 and v.record["pid"] == os.getpid()


def test_mission_process_crash_leaves_a_stale_record_listing_airborne_vehicles(cf, tmp_path):
    """
    The crash is simulated by cancelling the mission task (no shutdown). The record stops updating; an outside reader
    sees STALE with the vehicles it last saw airborne. This DETECTS the condition; it does not protect the vehicles.
    """
    orch = hop_orch(tmp_path, fast())

    async def scenario():
        task = asyncio.create_task(orch.run(max_duration_s=600.0))
        while orch._mission_phase not in ("HOLD", "LEG", "DWELL") or orch._liveness_seq < 2:
            await asyncio.sleep(0.02)
        await asyncio.sleep(0.05)
        task.cancel()                       # the process is gone: nothing after this runs
        await asyncio.gather(task, return_exceptions=True)
    asyncio.run(scenario())
    rec = json.load(open(orch.liveness_path))
    v = classify_liveness(orch.liveness_path, now_epoch=rec["epoch_s"] + 30.0)
    assert v.state == Liveness.STALE and set(v.airborne) == {V[0], V[1]}
    assert rec["final"] is False and rec["recovery_status"] is None
    assert all(f.state.armed for f in fleet(cf).values())              # still airborne: honestly unresolved
