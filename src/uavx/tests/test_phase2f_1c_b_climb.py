"""
Phase 2F-1c-B: interruptible, supervised climb. MOCKED ONLY: fake backends whose climb is a stepped coroutine.
These tests exercise the orchestrator's control logic; they say nothing about a real or simulated aircraft.
"""

import asyncio
import os
import signal
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of, hop_orch
from uavx.tests.test_phase2f_1c0_safety import fast
from uavx.tests.test_phase2f_multi_uav import FleetFakeBackend, fleet_fake, fleet_manifest, make_orch  # noqa: F401

V = [f"ardupilot_iris_gimbal_{i}" for i in range(6)]
STEPS, STEP_S = 20, 0.1


class ClimbFake(HopFake):
    """
    Climbs in STEPS steps (STEP_S each). `inject[(sysid, step)]` runs a fault at that step. `iface.request_abort`
    is cooperative like the real worker loop. Telemetry ages per sysid. Return-to-spawn mirrors the real guarded
    return's refusal to fly on stale telemetry (TELEMETRY_LOST) and tracks concurrent recoveries.
    """
    inject = {}
    ages = {}
    cooperative = True
    active_recoveries = 0
    max_concurrent_recoveries = 0
    log = []

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self.aborted = False
        self.iface = SimpleNamespace(_target_system=int(vehicle.sysid), sysid=int(vehicle.sysid),
                                     battery_remaining_raw=90, landed_state_raw=1)
        if ClimbFake.cooperative:
            self.iface.request_abort = self._request_abort
        self.state.gps_fix_type, self.state.flight_mode = "FIX_3", "GUIDED"
        self.state.local_x_m, self.state.local_y_m = vehicle.spawn_enu[0], vehicle.spawn_enu[1]
        self.forced_land_requested, self._rts_task, self.mission_target_enu = False, None, None
        self.rts_outcome = None

    def _request_abort(self):
        self.aborted = True

    def rx_age_s(self, kind):
        return ClimbFake.ages.get(int(self.vehicle.sysid), {}).get(kind, 0.1)

    def stale(self):
        return self.rx_age_s("position") > 5.0

    async def takeoff(self, altitude_m=15.0):
        sysid = int(self.vehicle.sysid)
        self.calls.append(("takeoff", altitude_m))
        self.aborted = False
        self.state.armed, self.state.in_air, self.state.flight_mode = True, True, "GUIDED"
        for i in range(1, STEPS + 1):
            if self.aborted:
                ClimbFake.log.append((self.uav_id, "climb_aborted", self.state.relative_altitude_m))
                return False
            self.state.relative_altitude_m = altitude_m * i / STEPS
            hook = ClimbFake.inject.get((sysid, i))
            if hook:
                hook(self)
            await asyncio.sleep(STEP_S)
        return True

    async def hold(self):
        self.calls.append(("hold", round(self.state.relative_altitude_m, 2)))
        ClimbFake.log.append((self.uav_id, "hold", self.state.relative_altitude_m))
        return True

    async def land(self):
        self.calls.append(("land",))
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True

    async def forced_land(self):
        self.calls.append(("forced_land",))
        self.rts_requested = self.forced_land_requested = True
        self.state.flight_mode = "LAND"
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True

    async def return_to_spawn(self):
        self.calls.append(("return_to_spawn",))
        ClimbFake.active_recoveries += 1
        ClimbFake.max_concurrent_recoveries = max(ClimbFake.max_concurrent_recoveries, ClimbFake.active_recoveries)
        ClimbFake.log.append((self.uav_id, "rts_start", self.state.relative_altitude_m))
        try:
            await asyncio.sleep(0.05)
            if self.stale():                 # like guarded_rts: no fresh position -> TELEMETRY_LOST, nothing flown
                self.rts_outcome = SimpleNamespace(outcome=SimpleNamespace(value="TELEMETRY_LOST"))
                return False
            HopFake.recovery_order.append(self.uav_id)
            self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
            return True
        finally:
            ClimbFake.active_recoveries -= 1
            ClimbFake.log.append((self.uav_id, "rts_end", self.state.relative_altitude_m))


@pytest.fixture
def cf(monkeypatch, fleet_fake):
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    ClimbFake.inject, ClimbFake.ages, ClimbFake.cooperative = {}, {}, True
    ClimbFake.active_recoveries = ClimbFake.max_concurrent_recoveries = 0
    ClimbFake.log = []
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", ClimbFake)
    return ClimbFake


def fleet(cf):
    return {f.uav_id: f for f in cf.instances}


def multi_orch(tmp_path, n):
    cfg = load_mission_config("config/default_mission.yaml")
    cfg.flight_backend.fleet_safety = {"climb_timeout_wall_s": 30.0}
    return make_orch(cfg, tmp_path, n=n)


async def takeoff_then_shutdown(orch):
    assert await orch.initialize() is True
    await orch.takeoff_fleet()
    summary = await orch.shutdown()
    return summary


def interrupts(orch):
    return {e["uav"]: e for e in orch.safety_timeline.get("climb_interruptions", [])}


def assert_landed_after_safety_stop(orch):
    tl = orch.safety_timeline
    assert orch._stop_request == "SAFETY_RECOVERY_REQUIRED"
    assert tl["airborne_after_recovery"] == []
    assert set(tl["final_vehicle_status"]) == set(orch.drones)
    assert all(v["status"] == "CONFIRMED_LANDED_DISARMED" for v in tl["final_vehicle_status"].values())
    assert tl["recovery_status"] == "DISARMED_ATTENTION_REQUIRED"


def commands_after_takeoff(fake):
    names = fake.names()
    return names[names.index("takeoff") + 1:] if "takeoff" in names else names


# =============================================================================== fleet-wide stops during the climb

@pytest.mark.parametrize("n", (2, 4, 6))
def test_deadline_during_simultaneous_climbs_holds_every_vehicle_then_staggered_recovery(cf, tmp_path, n):
    orch = multi_orch(tmp_path, n)
    cf.inject[(1, 4)] = lambda f: setattr(orch, "_deadline_epoch_s", time.time() - 1.0)
    t0 = time.monotonic()
    asyncio.run(takeoff_then_shutdown(orch))
    assert orch.safety_timeline["deadline_activated"]["phase"] == "TAKEOFF"
    ints = interrupts(orch)
    assert set(ints) == set(V[:n])
    layers = {u: orch.altitude_plan.altitude(u) for u in V[:n]}
    for u, f in fleet(cf).items():
        assert ints[u]["outcome"] == "INTERRUPTED_HELD" and ints[u]["alt_m"] < layers[u]   # held part-way
        assert ints[u]["climb_task"] == "ABORTED_COOPERATIVELY"
        assert commands_after_takeoff(f)[:1] == ["hold"]                 # first command after the climb: hold
        assert len(calls_of(f, "hold")) >= 1 and len(calls_of(f, "return_to_spawn")) == 1
        assert not calls_of(f, "land") and not calls_of(f, "goto_location")
    assert cf.max_concurrent_recoveries == 1                             # one descent at a time
    assert HopFake.recovery_order == sorted(V[:n], key=lambda u: layers[u])   # lowest layer first
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert time.monotonic() - t0 < STEPS * STEP_S * 3                     # nowhere near a 240 s wait


@pytest.mark.parametrize("n", (2, 4, 6))
def test_stop_signal_during_simultaneous_climbs_interrupts_within_one_tick(cf, tmp_path, n):
    orch = multi_orch(tmp_path, n)
    stamp = {}

    def fire(f):
        stamp["t"] = time.monotonic()
        orch._on_stop_signal("SIGINT")                     # the handler run() installs (real signal: next test)
    cf.inject[(1, 4)] = fire
    asyncio.run(takeoff_then_shutdown(orch))
    assert orch._stop_request == "OPERATOR_SIGINT"
    assert any(w == "hold" for _, w, _ in cf.log)
    for u, e in interrupts(orch).items():
        assert e["outcome"] == "INTERRUPTED_HELD" and e["reason"] == "OPERATOR_SIGINT"
    for f in fleet(cf).values():
        assert len(calls_of(f, "return_to_spawn")) == 1
    climbed = [a for u, w, a in cf.log if w == "climb_aborted"]
    assert len(climbed) == n and all(a < 25.0 for a in climbed)        # every climb stopped part-way


def test_real_sigint_during_climb_in_the_hop_mission(cf, tmp_path):
    cf.inject[(1, 4)] = lambda f: os.kill(os.getpid(), signal.SIGINT)
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "OPERATOR_SIGINT"
    assert orch.safety_timeline["signals"][0]["phase"] == "TAKEOFF"
    assert {e["outcome"] for e in interrupts(orch).values()} == {"INTERRUPTED_HELD"}
    for f in fleet(cf).values():
        assert not calls_of(f, "goto_location") and len(calls_of(f, "return_to_spawn")) == 1
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler


def test_repeated_signals_during_climb_give_one_hold_and_one_recovery_each(cf, tmp_path):
    def fire(f):
        for _ in range(3):
            os.kill(os.getpid(), signal.SIGINT)
    cf.inject[(1, 4)] = fire
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.run(max_duration_s=600.0))
    effects = [s["effect"] for s in orch.safety_timeline["signals"]]
    assert effects[0] == "STOP_PROGRESSION_THEN_STAGGERED_RECOVERY"
    assert all(e == "IGNORED_RECOVERY_ALREADY_OWNED" for e in effects[1:])
    for f in fleet(cf).values():
        assert len(calls_of(f, "hold")) == 2                 # one at the interruption, one at the start of recovery
        assert len(calls_of(f, "return_to_spawn")) == 1
    assert len(orch.safety_timeline["climb_interruptions"]) == 2


# =============================================================================== one vehicle's fault

def run_fault(cf, tmp_path, sysid, step, fault, n=2):
    cf.inject[(sysid, step)] = fault
    orch = multi_orch(tmp_path, n) if n != 2 else hop_orch(tmp_path, fast())
    if n == 2:
        asyncio.run(orch.run(max_duration_s=600.0))
    else:
        asyncio.run(takeoff_then_shutdown(orch))
    return orch


@pytest.mark.parametrize("n", (2, 4, 6))
def test_one_vehicle_link_loss_sends_it_nothing_others_hold_and_it_ends_unconfirmed(cf, tmp_path, n):
    def lose_link(f):
        ClimbFake.ages[2] = {"position": 9.0, "heartbeat": 9.0, "gps": 9.0}
    orch = run_fault(cf, tmp_path, 2, 4, lose_link, n)
    ints, f = interrupts(orch), fleet(cf)
    lost = V[1]
    assert ints[lost]["reason"] == "TELEMETRY_STALE" and ints[lost]["outcome"] == "INTERRUPTED_NO_COMMAND"
    assert not calls_of(f[lost], "hold") and not calls_of(f[lost], "land")     # nothing assumed deliverable
    for u in V[:n]:
        if u != lost:
            assert ints[u]["outcome"] == "INTERRUPTED_HELD"
            assert all(c[0] != "forced_land" for c in f[u].calls)
    # still tracked: the recovery attempt finds no fresh position and the run is NOT reported as recovered
    assert orch.safety_timeline["recovery_status"] == "BLOCKED"
    assert lost in orch.safety_timeline["airborne_after_recovery"]
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"


@pytest.mark.parametrize("n", (2, 4, 6))
def test_gps_degradation_on_one_vehicle_holds_it_and_stops_the_fleet(cf, tmp_path, n):
    orch = run_fault(cf, tmp_path, 2, 4, lambda f: setattr(f.state, "gps_fix_type", "FIX_1"), n)
    ints = interrupts(orch)
    assert ints[V[1]]["reason"] == "GPS_DEGRADED" and ints[V[1]]["outcome"] == "INTERRUPTED_HELD"
    assert all(ints[u]["outcome"] == "INTERRUPTED_HELD" for u in V[:n])
    assert orch._stop_request == "SAFETY_RECOVERY_REQUIRED"
    assert cf.max_concurrent_recoveries == 1


@pytest.mark.parametrize("n", (2, 4, 6))
def test_critical_battery_with_position_during_climb(cf, tmp_path, n):
    orch = run_fault(cf, tmp_path, 3 if n > 2 else 1, 4, lambda f: setattr(f.state, "battery_percentage", 5.0), n)
    u = V[2] if n > 2 else V[0]
    assert interrupts(orch)[u]["reason"] == "BATTERY_CRITICAL_BATTERY"
    assert interrupts(orch)[u]["outcome"] == "INTERRUPTED_HELD"
    assert_landed_after_safety_stop(orch)


def test_critical_battery_without_gps_gets_the_existing_forced_landing_not_a_hold(cf, tmp_path):
    def fault(f):
        f.state.battery_percentage = 5.0
        ClimbFake.ages[2] = {"gps": 60.0}
    orch = run_fault(cf, tmp_path, 2, 4, fault)
    f = fleet(cf)
    e = interrupts(orch)[V[1]]
    assert e["reason"] == "SUPERVISOR_FORCED_LAND" and e["outcome"] == "INTERRUPTED_FAILSAFE_LANDING"
    assert calls_of(f[V[1]], "forced_land") and not calls_of(f[V[1]], "hold")
    assert not calls_of(f[V[0]], "forced_land")
    assert not calls_of(f[V[1]], "return_to_spawn")                    # never re-commanded after its landing
    assert_landed_after_safety_stop(orch)


def test_battery_unknown_minus_one_interrupts_the_climb(cf, tmp_path):
    orch = run_fault(cf, tmp_path, 1, 4, lambda f: setattr(f.iface, "battery_remaining_raw", -1))
    assert interrupts(orch)[V[0]]["reason"] == "BATTERY_UNKNOWN"


@pytest.mark.parametrize("fault,reason,outcome,commanded", [
    (lambda f: setattr(f.state, "local_x_m", 5000.0), "GEOFENCE", "INTERRUPTED_HELD", True),
    (lambda f: setattr(f.state, "relative_altitude_m", 40.0), "ALTITUDE_OVERSHOOT", "INTERRUPTED_HELD", True),
    (lambda f: setattr(f.state, "flight_mode", "LOITER"), "OPERATOR_TAKEOVER", "INTERRUPTED_OPERATOR", False),
    (lambda f: setattr(f.state, "armed", False), "UNEXPECTED_DISARM", "INTERRUPTED_NO_COMMAND", False),
    (lambda f: setattr(f.iface, "_target_system", 7), "IDENTITY_FAULT", "INTERRUPTED_NO_COMMAND", False),
    (lambda f: ClimbFake.ages.__setitem__(1, {"heartbeat": 8.0}), "TELEMETRY_STALE", "INTERRUPTED_NO_COMMAND", False),
])
def test_each_climb_check_interrupts_and_commands_only_when_deliverable(cf, tmp_path, fault, reason, outcome, commanded):
    orch = hop_orch(tmp_path, fast())
    cf.inject[(1, 4)] = fault
    asyncio.run(orch.initialize())
    asyncio.run(orch.takeoff_fleet())
    e = interrupts(orch)[V[0]]
    assert (e["reason"], e["outcome"]) == (reason, outcome)
    v0 = fleet(cf)[V[0]]
    assert bool(calls_of(v0, "hold")) is commanded
    assert not calls_of(v0, "land")
    assert interrupts(orch)[V[1]]["outcome"] == "INTERRUPTED_HELD"       # the other vehicle: its own hold only
    assert orch._stop_request == "SAFETY_RECOVERY_REQUIRED"


def test_missing_telemetry_is_never_a_pass(cf, tmp_path):
    orch = run_fault(cf, tmp_path, 1, 4, lambda f: ClimbFake.ages.__setitem__(1, {"position": None}))
    assert interrupts(orch)[V[0]]["reason"] == "TELEMETRY_STALE"


# =============================================================================== isolation and recovery

def test_recovery_of_one_vehicle_while_the_other_remains_airborne_and_untouched(cf, tmp_path):
    orch = run_fault(cf, tmp_path, 1, 4, lambda f: setattr(f.state, "battery_percentage", 15.0), n=4)
    order = [(u, w) for u, w, _ in cf.log if w in ("rts_start", "rts_end")]
    # strictly sequential: each start is followed by its own end before the next start
    for i in range(0, len(order), 2):
        assert order[i][1] == "rts_start" and order[i + 1] == (order[i][0], "rts_end")
    first = order[0][0]
    for u, f in fleet(cf).items():
        if u != first:
            before = f.calls[: [i for i, c in enumerate(f.calls) if c[0] == "return_to_spawn"][0]]
            assert [c[0] for c in before if c[0] not in ("connect", "takeoff")] == ["hold", "hold"]   # its own holds only


def test_interrupt_is_idempotent_no_duplicate_commands(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.initialize())

    async def scenario():
        u = V[0]
        orch.climb_status[u] = "CLIMBING"
        await orch.drones[u].takeoff(5.0)
        first = await orch._interrupt_climb(u, None, "TEST", "first", True)
        second = await orch._interrupt_climb(u, None, "TEST", "second", True)
        return first, second
    first, second = asyncio.run(scenario())
    assert first == second == "INTERRUPTED_HELD"
    assert len(calls_of(fleet(cf)[V[0]], "hold")) == 1
    assert len(orch.safety_timeline["climb_interruptions"]) == 1


def test_non_cooperative_worker_is_cancelled_after_the_grace_period(cf, tmp_path, monkeypatch):
    cf.cooperative = False
    monkeypatch.setattr(orch_mod, "ABORT_GRACE_S", 0.0)
    orch = run_fault(cf, tmp_path, 1, 4, lambda f: setattr(f.state, "battery_percentage", 5.0))
    assert {e["climb_task"] for e in orch.safety_timeline["climb_interruptions"]} == {"CANCELLED"}
    assert {e["outcome"] for e in orch.safety_timeline["climb_interruptions"]} == {"INTERRUPTED_HELD"}


def test_vehicle_waiting_for_release_is_still_supervised(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    cf.inject[(1, STEPS)] = lambda f: None
    asyncio.run(orch.initialize())

    async def scenario():
        orig = orch._takeoff_safety_tick
        calls = {"n": 0}

        async def tick(tasks):
            if not tasks:
                calls["n"] += 1
            if not tasks and calls["n"] == 1:                 # first release-wait tick: battery drops
                fleet(cf)[V[1]].state.battery_percentage = 15.0
                fleet(cf)[V[1]].state.relative_altitude_m = 20.0   # not yet at its 25 m layer: release waits
                fleet(cf)[V[0]].state.relative_altitude_m = 20.0
            await orig(tasks)
        orch._takeoff_safety_tick = tick
        await orch.takeoff_fleet()
    orig_takeoff = ClimbFake.takeoff

    async def short(self, altitude_m=15.0):
        ok = await orig_takeoff(self, altitude_m)
        self.state.relative_altitude_m = altitude_m - 5.0 if int(self.vehicle.sysid) == 2 else altitude_m
        return ok
    ClimbFake.takeoff = short
    try:
        asyncio.run(scenario())
    finally:
        ClimbFake.takeoff = orig_takeoff
    e = interrupts(orch)[V[1]]
    assert e["reason"] == "BATTERY_RTH_REQUESTED" and e["climb_task"] == "NOT_RUNNING"
    assert e["outcome"] == "INTERRUPTED_HELD"
    assert orch._stop_request == "SAFETY_RECOVERY_REQUIRED"


def test_climb_timeout_without_a_link_sends_no_land(cf, tmp_path):
    cfg = load_mission_config("config/default_mission.yaml")
    cfg.flight_backend.fleet_safety = {"climb_timeout_wall_s": 0.3}
    orch = make_orch(cfg, tmp_path, n=2)
    asyncio.run(orch.initialize())

    orig = ClimbFake.takeoff

    async def slow(self, altitude_m=15.0):
        if int(self.vehicle.sysid) == 2:
            self.calls.append(("takeoff", altitude_m))
            self.state.armed, self.state.relative_altitude_m = True, 3.0
            ClimbFake.ages[2] = {"position": 9.0, "heartbeat": 9.0}
            await asyncio.sleep(5.0)
        return await orig(self, altitude_m)
    ClimbFake.takeoff = slow
    try:
        # the stale link is itself a climb fault, so it is caught before the timeout: no command either way
        asyncio.run(orch.takeoff_fleet())
    finally:
        ClimbFake.takeoff = orig
    f = fleet(cf)[V[1]]
    assert not calls_of(f, "land") and not calls_of(f, "hold")


def test_land_and_isolate_refuses_to_send_land_without_a_fresh_link(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.initialize())
    ClimbFake.ages[2] = {"position": 30.0}
    asyncio.run(orch._land_and_isolate(V[1], "CLIMB_TIMEOUT"))
    assert not calls_of(fleet(cf)[V[1]], "land")
    assert orch.vehicle_outcomes[V[1]] == "CLIMB_TIMEOUT" and orch.climb_status[V[1]] == "CLIMB_TIMEOUT_NO_COMMAND"


def test_interrupted_vehicles_are_labelled_in_the_telemetry_log(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    cf.inject[(1, 6)] = lambda f: setattr(orch, "_deadline_epoch_s", time.time() - 1)
    asyncio.run(orch.run(max_duration_s=600.0))
    import csv
    phases = {r["vehicle_phase"] for r in csv.DictReader(open(orch.telemetry_log.paths[V[0]]))}
    assert "CLIMB_INTERRUPTED" in phases and "HOLD" not in phases and "LEG" not in phases


def test_nominal_climb_is_unchanged(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    assert orch.climb_status == {V[0]: "CLIMBED", V[1]: "CLIMBED"}
    assert "climb_interruptions" not in orch.safety_timeline
