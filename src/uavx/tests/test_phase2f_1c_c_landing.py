"""
Phase 2F-1c-C: battery-aware, safety-constrained landing scheduler. MOCKED ONLY: pure scheduler logic plus the
orchestrator's staggered recovery driving fake backends. Nothing here says anything about a real or simulated aircraft.
"""

import asyncio
import math
import random
from types import SimpleNamespace

import pytest

from uavx.flight.fleet_safety import (
    AltitudePlan, BatteryLevel, FleetSafetyConfig, LandingScheduler, RecoveryState, assess_battery,
)
from uavx.tests.test_phase2f_1b_fleet_safety import CFG, airborne, ids
from uavx.tests.test_phase2f_1b2_short_hop import HopFake
from uavx.tests.test_phase2f_1c_b_climb import ClimbFake, cf, fleet, multi_orch  # noqa: F401
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401

V = [f"ardupilot_iris_gimbal_{i}" for i in range(6)]
SIZES = (2, 4, 6)


def bat(pct, raw="same", age=1.0):
    return assess_battery(pct, pct if raw == "same" else raw, age)


def normal(fleet_ids):
    return {v.name: bat(80.0) for v in fleet_ids}


def ok_links(fleet_ids):
    return {v.name: (True, "") for v in fleet_ids}


def fresh_all(fleet_ids):
    return {v.name: True for v in fleet_ids}


def setup(n):
    f = ids(n)
    plan = AltitudePlan(CFG, f, 100.0)
    return f, plan, LandingScheduler(f, plan, CFG), airborne(f, plan)


# =============================================================================== 1. battery assessment
@pytest.mark.parametrize("pct,raw,age,level,reason", [
    (80.0, 80, 1.0, BatteryLevel.NORMAL, "OK"),
    (20.0, 20, 1.0, BatteryLevel.LOW, "<= 20.0%"),
    (10.0, 10, 1.0, BatteryLevel.CRITICAL, "<= 10.0%"),
    (73.0, -1, 1.0, BatteryLevel.UNKNOWN, "AUTOPILOT_UNKNOWN(-1)"),        # old % is NOT reused as healthy
    (100.0, None, None, BatteryLevel.UNKNOWN, "NO_BATTERY_MESSAGE"),       # default 100 % with no message ever
    (90.0, 90, 30.5, BatteryLevel.UNKNOWN, "STALE"),
    (90.0, 90, float("nan"), BatteryLevel.UNKNOWN, "STALE"),
    (150.0, 150, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
    (-5.0, 0, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
    (float("nan"), 0, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
    ("85", 85, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
    (None, 85, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
    (True, 85, 1.0, BatteryLevel.UNKNOWN, "INVALID_VALUE"),
])
def test_battery_assessment_fails_closed_and_keeps_age_and_validity(pct, raw, age, level, reason):
    a = assess_battery(pct, raw, age)
    assert a.level == level and a.reason.startswith(reason)
    assert a.valid == (level != BatteryLevel.UNKNOWN)
    d = a.as_dict()
    assert set(d) == {"level", "pct", "age_s", "valid", "reason"}
    if age is not None and not (isinstance(age, float) and math.isnan(age)):
        assert d["age_s"] == age                         # the reading is never reported without its age


# =============================================================================== 2. prioritisation (pure scheduler)
@pytest.mark.parametrize("n", SIZES)
def test_critical_vehicle_waiting_in_queue_gets_priority_when_safe(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name                                    # highest layer: last in the default order
    b = normal(f)
    b[crit] = bat(5.0)
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) == crit
    assert any(d["uav"] == crit and d["decision"] == "PRIORITY_CHANGE" for d in s.decisions)
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) is None        # never a second descent
    s.mark_landed(crit, disarmed=True)
    order = []
    while not s.done:
        u = s.next_release(pos, b, ok_links(f), fresh_all(f))
        order.append(u)
        s.mark_landed(u, disarmed=True)
    assert order == [v.name for v in f[:-1]]                              # then the default order
    assert s.operator_interventions == {}


@pytest.mark.parametrize("n", SIZES)
def test_all_low_battery_keeps_the_default_order(n):
    f, plan, s, pos = setup(n)
    b = {v.name: bat(15.0) for v in f}
    order = []
    while not s.done:
        u = s.next_release(pos, b, ok_links(f), fresh_all(f))
        order.append(u)
        s.mark_landed(u, disarmed=True)
    assert order == [v.name for v in f]
    assert not any(d["decision"] == "PRIORITY_CHANGE" for d in s.decisions)


@pytest.mark.parametrize("n", SIZES)
@pytest.mark.parametrize("bad", [bat(100.0, raw=None, age=None), bat(90.0, age=45.0), bat(150.0), bat(73.0, raw=-1)])
def test_unknown_battery_is_never_treated_as_healthy(n, bad):
    f, plan, s, pos = setup(n)
    b = normal(f)
    b[f[-1].name] = bad
    assert bad.level == BatteryLevel.UNKNOWN
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) == f[-1].name   # ahead of every NORMAL vehicle


def test_known_critical_goes_before_unknown_and_unknown_before_low():
    f, plan, s, pos = setup(4)
    b = {f[0].name: bat(80.0), f[1].name: bat(15.0), f[2].name: bat(73.0, raw=-1), f[3].name: bat(5.0)}
    order = []
    while not s.done:
        u = s.next_release(pos, b, ok_links(f), fresh_all(f))
        order.append(u)
        s.mark_landed(u, disarmed=True)
    assert order == [f[3].name, f[2].name, f[1].name, f[0].name]


@pytest.mark.parametrize("n", SIZES)
def test_link_lost_vehicle_is_never_released_even_if_critical(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name
    b = normal(f)
    b[crit] = bat(5.0)
    links = ok_links(f)
    links[crit] = (False, "link not fresh (position age 20.0)")
    first = s.next_release(pos, b, links, fresh_all(f))
    assert first == f[0].name and s.recs[crit].state == RecoveryState.QUEUED
    assert any("URGENT_BATTERY_NOT_RELEASABLE" in r for r in s.operator_interventions[crit])


def test_identity_mismatch_is_never_released():
    f, plan, s, pos = setup(2)
    links = ok_links(f)
    links[f[0].name] = (False, "identity: bound sysid 2 != 1")
    assert s.next_release(pos, normal(f), links, fresh_all(f)) == f[1].name
    assert s.recs[f[0].name].state == RecoveryState.QUEUED


@pytest.mark.parametrize("n", SIZES)
def test_landing_zone_occupied_blocks_the_critical_vehicle_and_requires_an_operator(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name
    s.mark_blocked(f[-2].name, "RECOVERY_TIMEOUT", f[-1].pad)          # a stuck vehicle protects the critical's pad
    b = normal(f)
    b[crit] = bat(5.0)
    u = s.next_release(pos, b, ok_links(f), fresh_all(f))
    assert u != crit and s.recs[crit].state == RecoveryState.QUEUED
    assert any("COLUMN_NOT_CLEAR" in r for r in s.operator_interventions[crit])


@pytest.mark.parametrize("n", SIZES)
def test_crossing_recovery_path_refuses_the_priority_change(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name
    cpad = f[-1].pad
    layer = plan.altitude(crit)
    pos[crit] = (cpad[0] + 40.0, cpad[1], layer)                        # after its leg: transit needed
    pos[f[0].name] = (cpad[0] + 20.0, cpad[1], layer - 1.0)            # part-way climb, ON the transit line
    b = normal(f)
    b[crit] = bat(5.0)
    u = s.next_release(pos, b, ok_links(f), fresh_all(f))
    assert u != crit
    assert any(d["uav"] == crit and d["decision"] == "PRIORITY_CHANGE_REFUSED" and "crosses" in d["detail"]
               for d in s.decisions)
    assert any("PRIORITY_CHANGE_REFUSED" in r for r in s.operator_interventions[crit])


@pytest.mark.parametrize("n", SIZES)
def test_vehicle_inside_the_descent_column_blocks_the_critical_vehicle(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name
    pos[f[0].name] = (f[-1].pad[0] + 1.0, f[-1].pad[1], 12.0)          # hovering under the critical's pad
    b = normal(f)
    b[crit] = bat(5.0)
    s.next_release(pos, b, ok_links(f), fresh_all(f))
    assert s.recs[crit].state == RecoveryState.QUEUED
    assert crit in s.operator_interventions


@pytest.mark.parametrize("n", SIZES)
def test_stale_position_of_any_other_vehicle_refuses_the_priority_change(n):
    f, plan, s, pos = setup(n)
    crit = f[-1].name
    b = normal(f)
    b[crit] = bat(5.0)
    fresh = fresh_all(f)
    fresh[f[0].name] = False
    u = s.next_release(pos, b, ok_links(f), fresh)
    assert u != crit and s.recs[crit].state == RecoveryState.QUEUED
    assert any("not fresh" in d["detail"] for d in s.decisions if d["decision"] == "PRIORITY_CHANGE_REFUSED")


def test_stale_own_position_refuses_the_priority_change():
    f, plan, s, pos = setup(2)
    b = normal(f)
    b[f[1].name] = bat(5.0)
    fresh = fresh_all(f)
    fresh[f[1].name] = False
    assert s.next_release(pos, b, ok_links(f), fresh) == f[0].name


@pytest.mark.parametrize("n", SIZES)
def test_urgent_battery_waiting_behind_an_active_descent_requires_an_operator(n):
    f, plan, s, pos = setup(n)
    b = normal(f)
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) == f[0].name
    b[f[-1].name] = bat(5.0)                                           # degrades while the lowest is descending
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) is None   # no second descent, no preemption
    s.review_waiting(b, pos)
    assert any("CRITICAL_BATTERY_WAITING_FOR_ACTIVE_DESCENT" in r for r in s.operator_interventions[f[-1].name])
    s.mark_landed(f[0].name, disarmed=True)
    assert s.next_release(pos, b, ok_links(f), fresh_all(f)) == f[-1].name


def test_never_two_descents_even_if_configured():
    cfg = FleetSafetyConfig(max_concurrent_descents=3)
    f = ids(4)
    plan = AltitudePlan(cfg, f, 100.0)
    s = LandingScheduler(f, plan, cfg)
    pos = airborne(f, plan)
    assert s.next_release(pos, normal(f), ok_links(f), fresh_all(f)) == f[0].name
    assert s.next_release(pos, normal(f), ok_links(f), fresh_all(f)) is None
    assert s.next_release(pos) is None                                # legacy call path too


def test_repeated_identical_evaluations_are_recorded_once():
    f, plan, s, pos = setup(2)
    links = {v.name: (False, "link not fresh") for v in f}               # nobody releasable: evaluated every call
    for _ in range(50):
        assert s.next_release(pos, normal(f), links, fresh_all(f)) is None
    for v in f:
        assert sum(1 for d in s.decisions if d["uav"] == v.name) == 1


@pytest.mark.parametrize("n", SIZES)
@pytest.mark.parametrize("seed", range(5))
def test_randomised_invariants(n, seed):
    """Random batteries, links, freshness and landings: one descent at most, never an unreachable release, never a
    priority change without full fresh evidence."""
    rng = random.Random(seed * 10 + n)
    f, plan, s, pos = setup(n)
    names = [v.name for v in f]
    for _ in range(200):
        b = {u: bat(rng.choice([80.0, 15.0, 5.0, 150.0]), raw=rng.choice(["same", -1]),
                    age=rng.choice([1.0, 1.0, 45.0, None])) for u in names}
        links = {u: (rng.random() > 0.2, "x") for u in names}
        fresh = {u: rng.random() > 0.1 for u in names}
        before = len(s.decisions)
        u = s.next_release(pos, b, links, fresh)
        recovering = [x for x in names if s.recs[x].state == RecoveryState.RECOVERING]
        assert len(recovering) <= 1
        if u is not None:
            assert links[u][0]
            if any(d["decision"] == "PRIORITY_CHANGE" and d["uav"] == u for d in s.decisions[before:]):
                assert all(fresh.values()) or all(fresh[x] for x in names if s.recs[x].state != RecoveryState.LANDED)
        if recovering and rng.random() < 0.4:
            s.mark_landed(recovering[0], disarmed=True)
        if s.done:
            break


# =============================================================================== 3. orchestrator recovery (fakes)
class LandFake(ClimbFake):
    """Recovery takes rts_delay[sysid] s; during_rts[sysid](fleet) runs once after that vehicle's recovery starts."""
    rts_delay = {}
    during_rts = {}
    active = peak = 0

    async def return_to_spawn(self):
        sysid = int(self.vehicle.sysid)
        LandFake.active += 1
        LandFake.peak = max(LandFake.peak, LandFake.active)
        try:
            hook = LandFake.during_rts.pop(sysid, None)
            if hook:
                hook({x.uav_id: x for x in LandFake.instances})
            await asyncio.sleep(LandFake.rts_delay.get(sysid, 0.0))
            return await super().return_to_spawn()
        finally:
            LandFake.active -= 1


@pytest.fixture
def lf(monkeypatch, cf):
    import uavx.swarm_orchestrator as orch_mod
    LandFake.rts_delay, LandFake.during_rts, LandFake.active, LandFake.peak = {}, {}, 0, 0
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", LandFake)
    return LandFake


def set_bat(fake, pct, raw="same"):
    fake.state.battery_percentage = pct
    fake.iface.battery_remaining_raw = int(pct) if raw == "same" else raw


def recover(tmp_path, n, prepare=None, link_wait=0.6):
    orch = multi_orch(tmp_path, n)
    orch.recovery_link_wait_s = link_wait

    async def go():
        assert await orch.initialize() is True
        for fk in LandFake.instances:
            fk.state.armed, fk.state.in_air, fk.state.flight_mode = True, True, "GUIDED"
            fk.state.relative_altitude_m = orch.altitude_plan.altitude(fk.uav_id)
        if prepare:
            prepare({x.uav_id: x for x in LandFake.instances}, orch)
        orch._mission_phase = "RECOVERY"
        await orch._recover_fleet_staggered(orch._active_vehicle_ids())
        await orch._confirm_fleet_recovery(0.3)
        await orch._stop_fleet_telemetry_log()
    asyncio.run(go())
    return orch


def rts_calls(orch):
    return {u: sum(1 for c in fk.calls if c[0] == "return_to_spawn") for u, fk in
            ((x.uav_id, x) for x in LandFake.instances)}


def decisions(orch, kind):
    return [d for d in orch.safety_timeline.get("landing_decisions", []) if d["decision"] == kind]


@pytest.mark.parametrize("n", SIZES)
def test_orchestrator_critical_vehicle_lands_first_identity_and_isolation_intact(lf, tmp_path, n):
    crit = V[n - 1]
    orch = recover(tmp_path, n, lambda fl, o: set_bat(fl[crit], 5.0))
    assert HopFake.recovery_order[0] == crit and sorted(HopFake.recovery_order) == sorted(V[:n])
    assert LandFake.peak == 1                                            # never two simultaneous descents
    assert all(c == 1 for c in rts_calls(orch).values())                 # each vehicle commanded once, on its own link
    for fk in LandFake.instances:
        assert fk.iface._target_system == int(fk.vehicle.sysid)
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert any(e["uav"] == crit and e["level"] == "CRITICAL" and e["age_s"] is not None
               for e in orch.safety_timeline["battery_events"])


@pytest.mark.parametrize("n", SIZES)
def test_orchestrator_all_low_keeps_default_order(lf, tmp_path, n):
    orch = recover(tmp_path, n, lambda fl, o: [set_bat(x, 15.0) for x in fl.values()])
    assert HopFake.recovery_order == V[:n] and LandFake.peak == 1
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


@pytest.mark.parametrize("n", SIZES)
@pytest.mark.parametrize("kind", ["missing", "stale", "invalid", "minus_one"])
def test_orchestrator_bad_battery_readings_are_unknown_and_recorded(lf, tmp_path, n, kind):
    target = V[n - 1]

    def prep(fl, o):
        fk = fl[target]
        if kind == "missing":
            ClimbFake.ages[int(fk.vehicle.sysid)] = {"battery": None}
        elif kind == "stale":
            ClimbFake.ages[int(fk.vehicle.sysid)] = {"battery": 45.0}
        elif kind == "invalid":
            set_bat(fk, 150.0)
        else:
            set_bat(fk, 73.0, raw=-1)
    orch = recover(tmp_path, n, prep)
    ev = [e for e in orch.safety_timeline["battery_events"] if e["uav"] == target]
    assert ev and ev[0]["level"] == "UNKNOWN" and ev[0]["valid"] is False
    assert HopFake.recovery_order[0] == target                            # treated as urgent, never as healthy
    assert LandFake.peak == 1


@pytest.mark.parametrize("n", SIZES)
def test_orchestrator_battery_degradation_while_another_descends(lf, tmp_path, n):
    late = V[n - 1]
    LandFake.rts_delay = {1: 1.2}
    LandFake.during_rts = {1: lambda fl: set_bat(fl[late], 5.0)}
    orch = recover(tmp_path, n)
    assert HopFake.recovery_order[:2] == [V[0], late]                    # waits, never pre-empts, then goes next
    assert LandFake.peak == 1
    assert sum(1 for c in next(x for x in LandFake.instances if x.uav_id == late).calls
               if c[0] == "return_to_spawn") == 1
    tl = orch.safety_timeline
    assert any("CRITICAL_BATTERY_WAITING" in r for r in tl["operator_interventions"][late])
    assert tl["recovery_status"] == "LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED"   # not reported as a success
    assert orch._termination_reason == "RECOVERY_OPERATOR_INTERVENTION"


def test_orchestrator_battery_degradation_of_the_descending_vehicle_is_recorded_only(lf, tmp_path):
    LandFake.rts_delay = {1: 1.0}
    LandFake.during_rts = {1: lambda fl: set_bat(fl[V[0]], 4.0)}
    orch = recover(tmp_path, 2)
    assert decisions(orch, "BATTERY_DEGRADED_DURING_RECOVERY")[0]["uav"] == V[0]
    assert HopFake.recovery_order == [V[0], V[1]] and LandFake.peak == 1
    fk0 = next(x for x in LandFake.instances if x.uav_id == V[0])
    assert [c[0] for c in fk0.calls].count("return_to_spawn") == 1         # no second, conflicting command


@pytest.mark.parametrize("n", SIZES)
def test_orchestrator_permanent_link_loss_sends_nothing_and_is_not_a_success(lf, tmp_path, n):
    lost = V[n - 1]

    def prep(fl, o):
        ClimbFake.ages[int(fl[lost].vehicle.sysid)] = {"position": 40.0, "heartbeat": 40.0, "battery": 40.0}
    orch = recover(tmp_path, n, prep)
    fk = next(x for x in LandFake.instances if x.uav_id == lost)
    assert not any(c[0] in ("return_to_spawn", "hold", "land", "land_if_open_ground") for c in fk.calls)
    assert orch.landing_scheduler.recs[lost].state == RecoveryState.BLOCKED
    assert orch.landing_scheduler.recs[lost].reason == "NOT_COMMANDABLE"
    assert sorted(HopFake.recovery_order) == sorted(V[:n - 1])
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"
    assert any("NOT_COMMANDABLE" in r for r in orch.safety_timeline["operator_interventions"][lost])


def test_orchestrator_battery_priority_changes_during_recovery(lf, tmp_path):
    LandFake.during_rts = {1: lambda fl: set_bat(fl[V[2]], 6.0)}       # while V0 lands, V2 becomes critical
    orch = recover(tmp_path, 4)
    assert HopFake.recovery_order == [V[0], V[2], V[1], V[3]] and LandFake.peak == 1
    assert decisions(orch, "PRIORITY_CHANGE")[0]["uav"] == V[2]


def test_orchestrator_repeated_priority_changes_never_double_command(lf, tmp_path):
    flip = {"i": 0}

    def flapping(fl):
        async def flap():
            for i in range(12):
                set_bat(fl[V[2]], 5.0 if i % 2 == 0 else 80.0)
                set_bat(fl[V[3]], 80.0 if i % 2 == 0 else 5.0)
                flip["i"] += 1
                await asyncio.sleep(0.1)
        asyncio.get_running_loop().create_task(flap())
    LandFake.rts_delay = {1: 1.4}
    LandFake.during_rts = {1: flapping}
    orch = recover(tmp_path, 4)
    assert flip["i"] == 12 and LandFake.peak == 1
    assert all(c == 1 for c in rts_calls(orch).values())
    assert sorted(HopFake.recovery_order) == sorted(V[:4]) and HopFake.recovery_order[0] == V[0]


@pytest.mark.parametrize("n", (4, 6))
def test_orchestrator_simultaneous_safety_events(lf, tmp_path, n):
    """Two critical vehicles and one link-lost vehicle at the same moment."""
    lost = V[1]

    def prep(fl, o):
        set_bat(fl[V[n - 1]], 5.0)
        set_bat(fl[V[n - 2]], 7.0)
        ClimbFake.ages[int(fl[lost].vehicle.sysid)] = {"position": 40.0, "heartbeat": 40.0}
    orch = recover(tmp_path, n, prep)
    # The lost vehicle's position is stale, so separation cannot be verified: the critical vehicles' priority change is
    # REFUSED (fail closed), the default order runs, and a human is required for each critical vehicle.
    assert HopFake.recovery_order[0] == V[0]
    refused = decisions(orch, "PRIORITY_CHANGE_REFUSED")
    assert refused and all("not fresh" in d["detail"] for d in refused)
    ops = orch.safety_timeline["operator_interventions"]
    assert any("PRIORITY_CHANGE_REFUSED" in r for r in ops[V[n - 2]])
    assert V[n - 1] in ops
    crit_pos = [HopFake.recovery_order.index(V[n - 2]), HopFake.recovery_order.index(V[n - 1])]
    assert crit_pos[0] < crit_pos[1]                                   # both critical: default order between them
    assert lost not in HopFake.recovery_order and LandFake.peak == 1
    fk = next(x for x in LandFake.instances if x.uav_id == lost)
    assert not any(c[0] == "return_to_spawn" for c in fk.calls)
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"


def test_orchestrator_nominal_recovery_unchanged(lf, tmp_path):
    orch = recover(tmp_path, 2)
    assert HopFake.recovery_order == [V[0], V[1]] and LandFake.peak == 1
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert orch.safety_timeline["operator_interventions"] == {}
    assert not decisions(orch, "PRIORITY_CHANGE")


def test_orchestrator_stuck_vehicle_without_a_link_gets_no_emergency_command(lf, tmp_path):
    """V0 hovers over V1's pad and its return fails there (zone locked on V1's pad); V1 has no link. V1 can never be
    released: it is declared stuck, but no landing command is sent over a dead link; a human is required."""
    def prep(fl, o):
        fl[V[0]].state.local_x_m, fl[V[0]].state.local_y_m = fl[V[1]].vehicle.spawn_enu[0], fl[V[1]].vehicle.spawn_enu[1]
        ClimbFake.ages[2] = {"position": 40.0, "heartbeat": 40.0}
    LandFake.during_rts = {1: lambda fl: ClimbFake.ages.__setitem__(1, {"position": 9.0})}   # V0's return: TELEMETRY_LOST
    orch = recover(tmp_path, 2, prep)
    s = orch.landing_scheduler
    assert s.recs[V[0]].state == RecoveryState.BLOCKED
    assert s.recs[V[1]].state == RecoveryState.EMERGENCY and s.recs[V[1]].reason == "PAD_BLOCKED"
    fk1 = next(x for x in LandFake.instances if x.uav_id == V[1])
    assert not any(c[0] in ("land_if_open_ground", "return_to_spawn", "land", "hold") for c in fk1.calls)
    assert any("PAD_BLOCKED_NOT_COMMANDABLE" in r for r in orch.safety_timeline["operator_interventions"][V[1]])
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"
