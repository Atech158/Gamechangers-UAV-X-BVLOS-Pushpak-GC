"""
Phase 2F-1c-D: link-loss resilience and failure recovery. MOCKED ONLY: fake backends and fake MAVLink messages.
These tests exercise control logic; they say nothing about a real or simulated aircraft or autopilot failsafe.
"""

import asyncio
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.flight.command_delivery import CommandLedger, Delivery, Owner, classify
from uavx.flight.fleet_safety import AltitudePlan, FleetSafetyConfig, LandingScheduler, RecoveryState
from uavx.safety.failsafe_audit import audit_failsafes
from uavx.safety.failsafe_policy import FailsafeAction, FailsafeInputs, FailsafeSupervisor
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of, hop_orch
from uavx.tests.test_phase2f_1b_fleet_safety import airborne, ids
from uavx.tests.test_phase2f_1c0_safety import fast
from uavx.tests.test_phase2f_1c_b_climb import (  # noqa: F401
    STEPS, ClimbFake, cf, fleet, interrupts, multi_orch, takeoff_then_shutdown,
)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401

V = [f"ardupilot_iris_gimbal_{i}" for i in range(6)]
CFG = FleetSafetyConfig()
BOOT_DUMP = Path("phase_reports/phase_2D_FIX/evidence/live/sessionA/mav_boot.parm")


def ledger_of(orch, uav, op=None):
    return [r for r in orch.command_ledger.records if r.uav == uav and (op is None or r.op == op)]


def init(tmp_path, n=2):
    orch = hop_orch(tmp_path, fast()) if n == 2 else multi_orch(tmp_path, n)
    assert asyncio.run(orch.initialize()) is True
    return orch


def fly_all(orch, cf):
    for u, f in fleet(cf).items():
        f.state.armed, f.state.in_air = True, True
        f.state.relative_altitude_m = orch.altitude_plan.altitude(u)


# =============================================================================== 1. delivery classification

@pytest.mark.parametrize("op,result,fresh,raised,expected", [
    ("hold", True, True, False, Delivery.SENT),               # no MAVLink ACK exists: never ACKNOWLEDGED
    ("goto_location", True, True, False, Delivery.SENT),
    ("hold", True, False, False, Delivery.UNKNOWN),           # link gone after the write: delivery unknown
    ("hold", False, True, False, Delivery.FAILED),
    ("hold", False, False, False, Delivery.UNKNOWN),
    ("land_if_open_ground", True, False, False, Delivery.ACKNOWLEDGED),   # mode seen in the vehicle's HEARTBEAT
    ("forced_land", True, True, False, Delivery.ACKNOWLEDGED),
    ("forced_land", False, False, False, Delivery.UNKNOWN),   # timed out on a dead link: may still have arrived
    ("land_if_open_ground", False, True, False, Delivery.FAILED),
    ("return_to_launch", True, True, False, Delivery.REQUESTED),
    ("return_to_spawn", True, True, False, Delivery.ACKNOWLEDGED),
    ("return_to_spawn", False, False, False, Delivery.UNKNOWN),
    ("takeoff", True, True, False, Delivery.ACKNOWLEDGED),
    ("hold", True, True, True, Delivery.UNKNOWN),
    ("forced_land", True, True, True, Delivery.UNKNOWN),
])
def test_delivery_is_never_better_than_the_evidence(op, result, fresh, raised, expected):
    assert classify(op, result, fresh, raised) == expected


def test_emergency_ownership_latches_and_excludes_every_other_owner():
    led = CommandLedger()
    assert led.owner_allows("a", Owner.SCHEDULER) == (True, "")
    led.claim("a", Owner.EMERGENCY)
    led.claim("a", Owner.SCHEDULER)                       # cannot take it back
    for owner in (Owner.SCHEDULER, Owner.FAILSAFE, Owner.CLIMB, Owner.MISSION):
        assert led.owner_allows("a", owner)[0] is False
    assert led.owner_allows("a", Owner.EMERGENCY)[0] is True
    assert led.owner_allows("b", Owner.SCHEDULER)[0] is True       # per vehicle only


# =============================================================================== 2. the dispatch gate

def test_dead_link_between_detection_and_dispatch_sends_nothing(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    assert orch._commandable(V[1])[0] is True               # failure detected while the link was still fresh
    ClimbFake.ages[2] = {"position": 7.0, "heartbeat": 7.0}  # ... and it went stale before the command
    assert asyncio.run(orch._dispatch(V[1], "hold", Owner.FAILSAFE)) is False
    assert not calls_of(fleet(cf)[V[1]], "hold")
    rec = ledger_of(orch, V[1], "hold")[-1]
    assert rec.status == "COMMAND_FAILED" and rec.detail.startswith("not dispatched")


def test_link_recovery_allows_the_command_again(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    ClimbFake.ages[1] = {"position": 9.0}
    assert asyncio.run(orch._dispatch(V[0], "hold", Owner.FAILSAFE)) is False
    ClimbFake.ages.pop(1)
    assert asyncio.run(orch._dispatch(V[0], "hold", Owner.FAILSAFE)) is True
    assert [r.status for r in ledger_of(orch, V[0], "hold")] == ["COMMAND_FAILED", "COMMAND_SENT"]
    assert len(calls_of(fleet(cf)[V[0]], "hold")) == 1


@pytest.mark.parametrize("attr,value,why", [("_target_system", 7, "sysid"), ("_target_component", 0, "component"),
                                            ("_target_component", 154, "component")])
def test_wrong_system_or_component_identity_gets_no_command(cf, tmp_path, attr, value, why):
    orch = init(tmp_path)
    fly_all(orch, cf)
    setattr(fleet(cf)[V[0]].iface, attr, value)
    for op, owner in (("hold", Owner.FAILSAFE), ("forced_land", Owner.EMERGENCY), ("land", Owner.CLIMB)):
        assert asyncio.run(orch._dispatch(V[0], op, owner)) is False
    assert fleet(cf)[V[0]].names().count("hold") == 0 and "forced_land" not in fleet(cf)[V[0]].names()
    assert all(why in r.detail for r in ledger_of(orch, V[0]))
    assert asyncio.run(orch._dispatch(V[1], "hold", Owner.FAILSAFE)) is True        # the other vehicle unaffected


def test_mode_command_needs_a_heartbeat_not_a_position(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    ClimbFake.ages[1] = {"position": 30.0, "heartbeat": 0.2}     # no position, but the vehicle still talks
    assert asyncio.run(orch._dispatch(V[0], "hold", Owner.FAILSAFE)) is False
    assert asyncio.run(orch._dispatch(V[0], "forced_land", Owner.EMERGENCY)) is True
    ClimbFake.ages[2] = {"position": 0.2, "heartbeat": 30.0}     # no heartbeat: no command of any kind
    assert asyncio.run(orch._dispatch(V[1], "forced_land", Owner.EMERGENCY)) is False


def test_link_lost_during_the_call_is_delivery_unknown_not_success(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    f = fleet(cf)[V[0]]

    async def hold_then_lose():
        f.calls.append(("hold",))
        ClimbFake.ages[1] = {"position": 9.0, "heartbeat": 9.0}
        return True
    f.hold = hold_then_lose
    assert asyncio.run(orch._dispatch(V[0], "hold", Owner.MISSION)) is True
    assert ledger_of(orch, V[0], "hold")[-1].status == "DELIVERY_UNKNOWN"


@pytest.mark.parametrize("failure", ["raise", "cancel"])
def test_raised_or_cancelled_command_is_delivery_unknown_and_propagates(cf, tmp_path, failure):
    orch = init(tmp_path)
    fly_all(orch, cf)
    f = fleet(cf)[V[1]]

    async def broken():
        if failure == "raise":
            raise RuntimeError("link write failed")
        await asyncio.sleep(10)
    f.forced_land = broken

    async def scenario():
        task = asyncio.create_task(orch._dispatch(V[1], "forced_land", Owner.EMERGENCY))
        await asyncio.sleep(0.05)
        if failure == "cancel":
            task.cancel()
        return await asyncio.gather(task, return_exceptions=True)
    out = asyncio.run(scenario())[0]
    assert isinstance(out, RuntimeError if failure == "raise" else asyncio.CancelledError)
    assert ledger_of(orch, V[1], "forced_land")[-1].status == "DELIVERY_UNKNOWN"
    assert orch.command_ledger.owners[V[1]] == Owner.EMERGENCY        # it may be landing: nobody else commands it
    assert asyncio.run(orch._dispatch(V[1], "hold", Owner.SCHEDULER)) is False


def test_scheduler_cannot_command_a_vehicle_under_emergency_landing(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    assert asyncio.run(orch._dispatch(V[0], "land_if_open_ground", Owner.EMERGENCY)) is True
    for op, owner in (("hold", Owner.SCHEDULER), ("return_to_spawn", Owner.SCHEDULER), ("hold", Owner.MISSION)):
        assert asyncio.run(orch._dispatch(V[0], op, owner)) is False
    assert "ownership" in ledger_of(orch, V[0], "hold")[-1].detail
    assert not calls_of(fleet(cf)[V[0]], "return_to_spawn")


def test_stuck_pad_emergency_rechecks_each_link_at_dispatch(cf, tmp_path):
    """Two stuck vehicles: the first one's emergency command takes time, and the second one's link dies meanwhile."""
    orch = init(tmp_path, n=4)
    fly_all(orch, cf)
    f = fleet(cf)
    v2 = f[V[2]]
    v2.state.local_x_m, v2.state.local_y_m = -356.0, -12.0          # between the pads of V0 and V1
    orch._hop_emergency_landing[V[2]] = "FORCED_LAND"

    async def slow_land_v0():
        f[V[0]].calls.append(("land_if_open_ground",))
        ClimbFake.ages[2] = {"heartbeat": 9.0}       # V1 (sysid 2) stopped talking while V0 was being commanded
        f[V[0]].state.armed, f[V[0]].state.relative_altitude_m = False, 0.0
        return True
    f[V[0]].land_if_open_ground = slow_land_v0
    orch.recovery_link_wait_s = 0.2
    asyncio.run(orch._recover_fleet_staggered(V[:4]))
    assert calls_of(f[V[0]], "land_if_open_ground")
    assert not calls_of(f[V[1]], "land_if_open_ground")                # NOT sent on the stale link
    rec = ledger_of(orch, V[1], "land_if_open_ground")[-1]
    assert rec.status == "COMMAND_FAILED" and "not fresh" in rec.detail
    assert any("PAD_BLOCKED_NOT_COMMANDABLE" in r for r in orch.landing_scheduler.operator_interventions[V[1]])
    assert not calls_of(f[V[2]], "land_if_open_ground") and not calls_of(f[V[2]], "return_to_spawn")


def test_released_vehicle_whose_return_cannot_be_dispatched_is_requeued_not_blocked(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    f = fleet(cf)
    orig = orch._recover_vehicle
    state = {"n": 0}

    async def flaky(u_id, drone):
        state["n"] += 1
        if u_id == V[0] and state["n"] == 1:
            ClimbFake.ages[1] = {"position": 9.0}       # stale exactly at dispatch
            out = await orig(u_id, drone)
            ClimbFake.ages.pop(1)                         # and back for the next try
            return out
        return await orig(u_id, drone)
    orch._recover_vehicle = flaky
    asyncio.run(orch._recover_fleet_staggered(V[:2]))
    decisions = [d["decision"] for d in orch.landing_scheduler.decisions if d["uav"] == V[0]]
    assert "RELEASE_WITHDRAWN" in decisions
    assert orch.landing_scheduler.recs[V[0]].state == RecoveryState.LANDED
    assert len(calls_of(f[V[0]], "return_to_spawn")) == 1          # one real dispatch, none on the stale link


# =============================================================================== 3. concurrent climb interruption

def _slow_abort(monkeypatch):
    monkeypatch.setattr(ClimbFake, "_request_abort", lambda self: None)   # abort requested but not honoured
    monkeypatch.setattr(orch_mod, "ABORT_GRACE_S", 0.0)


@pytest.mark.parametrize("n", (2, 4, 6))
def test_concurrent_interruption_takes_one_grace_period_not_n(cf, tmp_path, monkeypatch, n):
    _slow_abort(monkeypatch)
    orch = multi_orch(tmp_path, n)
    orch.climb_abort_extra_s = 0.4
    cf.inject[(1, 4)] = lambda f: setattr(orch, "_deadline_epoch_s", time.time() - 1.0)
    asyncio.run(takeoff_then_shutdown(orch))
    ints = orch.safety_timeline["climb_interruptions"]
    assert {e["uav"] for e in ints} == set(V[:n]) and len(ints) == n          # one request per vehicle
    assert {e["climb_task"] for e in ints} == {"CANCELLED"}
    ends = [e["epoch_s"] for e in ints]
    assert max(ends) - min(ends) < 0.3                                        # all finished together
    for u, f in fleet(cf).items():
        assert len(calls_of(f, "hold")) == 2                  # interruption hold + recovery-queue hold, nothing else
        assert len(calls_of(f, "return_to_spawn")) == 1       # no duplicate recovery task
        held = [c[1] for c in f.calls if c[0] == "hold"][0]
        assert 0 < held < orch.altitude_plan.altitude(u)     # stopped part-way, over its own pad
    assert cf.max_concurrent_recoveries == 1                   # the landing scheduler is unchanged
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


@pytest.mark.parametrize("n", (4, 6))
def test_sequential_baseline_takes_n_grace_periods(cf, tmp_path, monkeypatch, n):
    """The comparison: the step B way (one vehicle after another) with the same fakes."""
    _slow_abort(monkeypatch)
    orch = multi_orch(tmp_path, n)
    orch.climb_abort_extra_s = 0.2
    asyncio.run(orch.initialize())

    async def run(sequential):
        tasks = {u: asyncio.create_task(orch.drones[u].takeoff(orch.altitude_plan.altitude(u))) for u in V[:n]}
        for u in V[:n]:
            orch.climb_status[u] = "CLIMBING"
        await asyncio.sleep(0.25)
        t0 = time.monotonic()
        if sequential:
            for u in V[:n]:
                await orch._interrupt_climb(u, tasks[u], "TEST", "", True)
        else:
            await orch._interrupt_climbs([(u, tasks[u], "TEST", "", True, None) for u in V[:n]])
        return time.monotonic() - t0
    seq = asyncio.run(run(True))
    orch.climb_status.clear()
    con = asyncio.run(run(False))
    assert seq >= 0.2 * n * 0.9 and con < 0.2 * 2.5 and con < seq / 2


def test_duplicate_interruption_requests_give_one_command(cf, tmp_path):
    orch = init(tmp_path)

    async def scenario():
        u = V[0]
        orch.climb_status[u] = "CLIMBING"
        await orch.drones[u].takeoff(5.0)
        orig_hold = orch.drones[u].hold

        async def slow_hold():                     # the hold takes time, so the other requests arrive meanwhile
            await asyncio.sleep(0.05)
            return await orig_hold()
        orch.drones[u].hold = slow_hold
        return await asyncio.gather(orch._interrupt_climb(u, None, "A", "", True),
                                    orch._interrupt_climb(u, None, "B", "", True),
                                    orch._interrupt_climbs([(u, None, "C", "", True, None)] * 3))
    first, second, _ = asyncio.run(scenario())
    assert first == "INTERRUPTED_HELD" and second == "INTERRUPTING"
    assert len(calls_of(fleet(cf)[V[0]], "hold")) == 1
    assert len(orch.safety_timeline["climb_interruptions"]) == 1
    assert len(orch.safety_timeline["duplicate_interruptions"]) >= 1


@pytest.mark.parametrize("n", (2, 4, 6))
def test_simultaneous_failures_on_every_vehicle(cf, tmp_path, n):
    """Every vehicle faults in the SAME tick (step B raised ValueError on asyncio.wait(set()) here)."""
    orch = multi_orch(tmp_path, n)
    for s in range(1, n + 1):
        cf.inject[(s, 4)] = (lambda f: setattr(f.state, "battery_percentage", 15.0))
    asyncio.run(takeoff_then_shutdown(orch))
    ints = interrupts(orch)
    assert set(ints) == set(V[:n]) and all(e["reason"] == "BATTERY_RTH_REQUESTED" for e in ints.values())
    assert {e["outcome"] for e in ints.values()} == {"INTERRUPTED_HELD"}
    for f in fleet(cf).values():
        assert len(calls_of(f, "return_to_spawn")) == 1          # exactly one recovery each
    assert cf.max_concurrent_recoveries == 1
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


@pytest.mark.parametrize("n", (2, 4, 6))
def test_simultaneous_gps_loss_on_every_vehicle_never_starts_a_transit(cf, tmp_path, n):
    orch = multi_orch(tmp_path, n)
    for s in range(1, n + 1):
        cf.inject[(s, 4)] = (lambda f: setattr(f.state, "gps_fix_type", "FIX_1"))
    asyncio.run(takeoff_then_shutdown(orch))
    ints = interrupts(orch)
    assert set(ints) == set(V[:n]) and all(e["reason"] == "GPS_DEGRADED" for e in ints.values())
    for f in fleet(cf).values():
        assert not calls_of(f, "return_to_spawn")                 # no transit on an unconfirmed position
        assert len(calls_of(f, "land_if_open_ground")) <= 1
    assert orch.safety_timeline["recovery_status"] != "CONFIRMED_LANDED_DISARMED"


def test_interruption_that_raises_ends_in_delivery_unknown_not_climbing(cf, tmp_path):
    orch = init(tmp_path)

    async def scenario():
        u = V[0]
        orch.climb_status[u] = "CLIMBING"
        await orch.drones[u].takeoff(5.0)

        async def boom():
            raise RuntimeError("write failed")
        orch.drones[u].hold = boom
        with pytest.raises(RuntimeError):
            await orch._interrupt_climbs([(u, None, "T", "", True, None)])
    asyncio.run(scenario())
    assert orch.climb_status[V[0]] == "INTERRUPTED_DELIVERY_UNKNOWN"
    assert ledger_of(orch, V[0], "hold")[-1].status == "DELIVERY_UNKNOWN"


# =============================================================================== 4. GPS supervisor clock

def inputs(**kw):
    base = dict(wall_s=0.0, sim_s=0.0, airborne=True, armed=True, mode="GUIDED", link_age_wall_s=0.5, gps_fix=6,
                gps_age_wall_s=0.5, battery_pct=80.0, battery_age_wall_s=0.5, rts_active=False,
                distance_to_target_m=None, heartbeat_age_wall_s=0.5)
    base.update(kw)
    return FailsafeInputs(**base)


def test_gps_loss_during_climb_keeps_its_hold_timer_across_a_clock_rewind():
    s = FailsafeSupervisor()
    s.evaluate(inputs(sim_s=10.0))
    assert s.evaluate(inputs(sim_s=20.0, gps_fix=1)).action == FailsafeAction.HOLD_POSITION      # lost at 20
    s.evaluate(inputs(sim_s=40.0, gps_fix=1))                                                   # 20 s elapsed
    s.evaluate(inputs(sim_s=0.5, gps_fix=1))      # a second clock instance restarting at 0 (the step B defect)
    assert "GPS_HOLD_EXPIRED" not in s.events_seen
    s.evaluate(inputs(sim_s=10.6, gps_fix=1))     # 20 + 10.1 = 30.1 s of loss: expiry fires on time, not 30 s late
    assert "GPS_HOLD_EXPIRED" in s.events_seen and s.clock_discontinuities == 1


def test_without_the_guard_a_rewind_would_extend_the_hold(monkeypatch):
    """Fault injection inside the test: the same scenario with the guard disabled shows the defect."""
    s = FailsafeSupervisor()
    monkeypatch.setattr(s, "_guard_clock", lambda i: None)
    s.evaluate(inputs(sim_s=20.0, gps_fix=1))
    s.evaluate(inputs(sim_s=40.0, gps_fix=1))
    s.evaluate(inputs(sim_s=10.6, gps_fix=1))
    assert "GPS_HOLD_EXPIRED" not in s.events_seen


def test_gps_recovery_during_climb_is_not_restarted_or_shortened_by_a_rewind():
    s = FailsafeSupervisor()
    s.evaluate(inputs(sim_s=0.0, gps_fix=1))
    assert s.evaluate(inputs(sim_s=3.0)).action == FailsafeAction.SUSPEND_GUIDANCE      # good since 3
    assert s.evaluate(inputs(sim_s=6.0)).action == FailsafeAction.SUSPEND_GUIDANCE      # 3 s good
    assert s.evaluate(inputs(sim_s=1.0)).action == FailsafeAction.SUSPEND_GUIDANCE      # rewind: still 3 s good
    d = s.evaluate(inputs(sim_s=3.1))                                                    # 5.1 s good
    assert d.action == FailsafeAction.CONTINUE and "GPS_RECOVERED" in s.events_seen


def test_gps_loss_immediately_after_takeoff_and_during_hold():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(sim_s=0.0, airborne=False, armed=True)).action == FailsafeAction.CONTINUE
    assert s.evaluate(inputs(sim_s=0.4, gps_fix=0)).action == FailsafeAction.HOLD_POSITION     # first airborne tick
    assert s.evaluate(inputs(sim_s=10.0, gps_fix=0)).action == FailsafeAction.SUSPEND_GUIDANCE  # one hold only
    s.evaluate(inputs(sim_s=30.4, gps_fix=0))
    assert "GPS_HOLD_EXPIRED" in s.events_seen


def test_repeated_gps_degradation_restarts_cleanly_each_time():
    s = FailsafeSupervisor()
    holds = 0
    t = 0.0
    for _ in range(3):
        holds += s.evaluate(inputs(sim_s=t, gps_fix=1)).action == FailsafeAction.HOLD_POSITION
        s.evaluate(inputs(sim_s=t + 1.0))
        assert s.evaluate(inputs(sim_s=t + 6.5)).action == FailsafeAction.CONTINUE
        t += 10.0
    assert holds == 3 and "GPS_HOLD_EXPIRED" not in s.events_seen


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_non_finite_supervisor_time_is_not_a_discontinuity(bad):
    s = FailsafeSupervisor()
    s.evaluate(inputs(sim_s=5.0))
    s.evaluate(inputs(sim_s=bad))
    s.evaluate(inputs(sim_s=6.0))
    assert s.clock_discontinuities == 0


def test_one_supervisor_clock_from_takeoff_through_the_hop(cf, tmp_path):
    orch = hop_orch(tmp_path, fast())
    seen = []
    orig = orch._supervisor_sim_s

    def spy():
        v = orig()
        seen.append((id(orch._supervisor_clock), v))
        return v
    orch._supervisor_sim_s = spy
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    assert len({c for c, _ in seen}) == 1                       # one instance for climb, hop and recovery
    values = [v for _, v in seen]
    assert values == sorted(values)                             # never runs backwards
    assert all(sup.clock_discontinuities == 0 for sup in orch.failsafe_supervisors.values())


# =============================================================================== 5. emergency vs scheduled landing

def sched_for(n):
    fleet_ids = ids(n)
    plan = AltitudePlan(CFG, fleet_ids, 100.0)
    return fleet_ids, plan, LandingScheduler(fleet_ids, plan, CFG)


@pytest.mark.parametrize("n", (2, 4, 6))
def test_scheduled_descent_pauses_when_its_path_crosses_an_emergency_descent(n):
    fleet_ids, plan, s = sched_for(n)
    first = s.order[0]
    pad = s.recs[first].identity.pad
    em = s.order[-1]
    # the emergency vehicle is descending 2 m from the first vehicle's transit/descent path
    pos = airborne(fleet_ids, plan, {first: (pad[0] + 40.0, pad[1], plan.altitude(first)),
                                     em: (pad[0] + 20.0, pad[1] + 2.0, plan.altitude(em))})
    s.declare_emergency(em, (pad[0] + 20.0, pad[1] + 2.0), "FORCED_LAND")
    fresh = {u: True for u in pos}
    released = s.next_release(pos, fresh=fresh)
    assert released != first
    assert first in s.paused and "PAUSED_FOR_EMERGENCY" in s.paused[first]
    if released is not None:                      # another vehicle may go only with verified separation
        assert not s.emergency_conflict(released, pos, fresh)[0]


@pytest.mark.parametrize("n", (2, 4, 6))
def test_simultaneous_descent_only_with_verified_separation(n):
    fleet_ids, plan, s = sched_for(n)
    em = s.order[-1]
    pos = airborne(fleet_ids, plan, {em: (-300.0, 60.0, 15.0)})        # far from every path
    s.declare_emergency(em, (-300.0, 60.0), "FORCED_LAND")
    fresh = {u: True for u in pos}
    assert s.next_release(pos, fresh=fresh) == s.order[0]
    stale = dict(fresh, **{em: False})                                  # same geometry, emergency position stale
    _, _, s2 = sched_for(n)
    s2.declare_emergency(em, (-300.0, 60.0), "FORCED_LAND")
    assert s2.next_release(pos, fresh=stale) is None                    # separation unverified: nobody descends
    assert all("not fresh" in why for why in s2.paused.values()) and s2.paused


@pytest.mark.parametrize("n", (2, 4, 6))
def test_paused_vehicle_resumes_once_the_emergency_is_on_the_ground(n):
    fleet_ids, plan, s = sched_for(n)
    first = s.order[0]
    pad = s.recs[first].identity.pad
    em = s.order[-1]
    pos = airborne(fleet_ids, plan, {first: (pad[0] + 40.0, pad[1], plan.altitude(first)),
                                     em: (pad[0] + 20.0, pad[1] + 1.0, plan.altitude(em) - 2.0)})
    s.declare_emergency(em, (pad[0] + 20.0, pad[1] + 1.0), "FORCED_LAND")
    fresh = {u: True for u in pos}
    while (r := s.next_release(pos, fresh=fresh)) is not None:       # whoever is separated may land meanwhile
        assert r != first
        s.mark_landed(r, disarmed=True)
        pos[r] = (pos[r][0], pos[r][1], 0.0)
    assert first in s.paused and s.recs[first].state == RecoveryState.QUEUED
    pos[em] = (pad[0] + 20.0, pad[1] + 1.0, 0.0)                         # the emergency is on the ground
    assert s.next_release(pos, fresh=fresh) == first
    assert first not in s.paused


def emergency_orch(cf, tmp_path, n, wait_s):
    orch = init(tmp_path, n)
    fly_all(orch, cf)
    f = fleet(cf)
    em = V[n - 1]
    pad0 = (f[V[0]].vehicle.spawn_enu[0], f[V[0]].vehicle.spawn_enu[1])
    f[V[0]].state.local_x_m = pad0[0] + 40.0                            # at the hop target, must transit back
    f[em].state.local_x_m, f[em].state.local_y_m = pad0[0] + 20.0, pad0[1] + 1.0
    f[em].state.relative_altitude_m = orch.altitude_plan.altitude(em)     # descending through V0's transit layer
    orch._hop_emergency_landing[em] = "FORCED_LAND"
    orch.emergency_wait_wall_s = wait_s
    return orch, f, em


@pytest.mark.parametrize("n", (2, 4, 6))
def test_unresolved_emergency_conflict_times_out_into_operator_never_into_release(cf, tmp_path, n):
    orch, f, em = emergency_orch(cf, tmp_path, n, 0.3)
    asyncio.run(orch._recover_fleet_staggered(V[:n]))
    s = orch.landing_scheduler
    assert s.recs[V[0]].state == RecoveryState.BLOCKED and s.recs[V[0]].reason == "EMERGENCY_CONFLICT_UNRESOLVED"
    assert not calls_of(f[V[0]], "return_to_spawn")                       # the timeout authorised nothing
    assert any("EMERGENCY_CONFLICT_UNRESOLVED" in r for r in s.operator_interventions[V[0]])
    assert not calls_of(f[em], "return_to_spawn") and not calls_of(f[em], "hold")   # emergency never re-commanded
    for u in V[1:n - 1]:
        assert len(calls_of(f[u], "return_to_spawn")) == 1                 # the others still recover
    asyncio.run(orch._confirm_fleet_recovery(0.1))
    assert orch._termination_reason in ("RECOVERY_UNCONFIRMED", "RECOVERY_OPERATOR_INTERVENTION")
    assert orch.safety_timeline["recovery_status"] != "CONFIRMED_LANDED_DISARMED"


def test_emergency_that_lands_lets_the_paused_vehicle_recover(cf, tmp_path):
    orch, f, em = emergency_orch(cf, tmp_path, 2, 30.0)

    async def scenario():
        async def land_later():
            await asyncio.sleep(0.6)
            f[em].state.relative_altitude_m, f[em].state.armed = 0.0, False
        await asyncio.gather(orch._recover_fleet_staggered(V[:2]), land_later())
    asyncio.run(scenario())
    s = orch.landing_scheduler
    assert s.recs[V[0]].state == RecoveryState.LANDED
    assert any(d["decision"] == "NOT_RELEASED" and "PAUSED_FOR_EMERGENCY" in d["detail"]
               for d in s.decisions if d["uav"] == V[0])
    assert len(calls_of(f[V[0]], "return_to_spawn")) == 1


def test_emergency_starting_during_a_scheduled_descent_is_flagged_and_nothing_conflicting_is_sent(cf, tmp_path):
    orch = init(tmp_path)
    fly_all(orch, cf)
    f = fleet(cf)
    pad0 = f[V[0]].vehicle.spawn_enu

    async def long_return():
        f[V[0]].calls.append(("return_to_spawn",))
        orch.landing_scheduler.declare_emergency(V[1], (pad0[0], pad0[1] + 1.0), "FORCED_LAND")
        f[V[1]].state.local_x_m, f[V[1]].state.local_y_m = pad0[0], pad0[1] + 1.0
        await asyncio.sleep(1.2)
        f[V[0]].state.armed, f[V[0]].state.relative_altitude_m = False, 0.0
        return True
    f[V[0]].return_to_spawn = long_return
    asyncio.run(orch._recover_fleet_staggered(V[:2]))
    s = orch.landing_scheduler
    assert any(d["decision"] == "EMERGENCY_CONFLICT_DURING_DESCENT" for d in s.decisions if d["uav"] == V[0])
    assert any("EMERGENCY_CONFLICT_DURING_DESCENT" in r for r in s.operator_interventions[V[0]])
    assert [c[0] for c in f[V[0]].calls if c[0] in ("hold", "land", "forced_land")].count("land") == 0
    assert not calls_of(f[V[1]], "return_to_spawn")


def test_recovery_timeout_does_not_authorise_a_conflicting_descent(cf, tmp_path):
    """V0 times out mid-recovery (BLOCKED, still airborne); V1's path through V0's column is NOT released."""
    cfg_orch = init(tmp_path)
    fly_all(cfg_orch, cf)
    f = fleet(cf)
    cfg_orch.fleet_safety_cfg.recovery_timeout_wall_s = 0.2
    cfg_orch.recovery_link_wait_s = 0.2

    async def stuck_return():
        f[V[0]].calls.append(("return_to_spawn",))
        f[V[0]].state.local_x_m, f[V[0]].state.local_y_m = f[V[1]].vehicle.spawn_enu[0], f[V[1]].vehicle.spawn_enu[1]
        f[V[0]].state.relative_altitude_m = 10.0                    # stopped inside V1's descent column
        await asyncio.sleep(10)
    f[V[0]].return_to_spawn = stuck_return

    f[V[1]].state.local_x_m, f[V[1]].state.local_y_m = f[V[1]].vehicle.spawn_enu[0], f[V[1]].vehicle.spawn_enu[1]
    asyncio.run(asyncio.wait_for(cfg_orch._recover_fleet_staggered(V[:2]), timeout=5.0))
    s = cfg_orch.landing_scheduler
    assert s.recs[V[0]].reason == "RECOVERY_TIMEOUT"
    assert not calls_of(f[V[1]], "return_to_spawn")                  # never released into V0's position
    assert not calls_of(f[V[1]], "land_if_open_ground")              # nor landed in place on top of it
    assert any("PAD_BLOCKED_DESCENT_NOT_SEPARATED" in r for r in s.operator_interventions[V[1]])


# =============================================================================== 6. MAVLink identity at the interface

def _msg(sysid, comp, mtype, **fields):
    return SimpleNamespace(get_srcSystem=lambda: sysid, get_srcComponent=lambda: comp, get_type=lambda: mtype, **fields)


@pytest.mark.parametrize("comp", [0, 154, 191])
def test_heartbeat_from_another_component_of_the_same_sysid_does_not_refresh_link_health(comp):
    from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1)
    msgs = [_msg(1, comp, "HEARTBEAT"), _msg(1, comp, "COMMAND_ACK", command=400, result=0)]
    iface._conn = SimpleNamespace(recv_match=lambda blocking=False: msgs.pop(0) if msgs else None,
                                  flightmode="LAND", motors_armed=lambda: True, mav=None)
    iface._connected = True
    iface.poll_telemetry(timeout_s=0.05)
    assert iface.rx_age_s("heartbeat") is None                     # no autopilot heartbeat seen
    assert iface.telemetry.flight_mode != "LAND" and iface.telemetry.armed is not True
    assert iface.isolation_diagnostics()["foreign_detail"]
    msgs[:] = [_msg(1, 1, "HEARTBEAT")]
    iface.poll_telemetry(timeout_s=0.05)
    assert iface.rx_age_s("heartbeat") is not None and iface.telemetry.flight_mode == "LAND"


# =============================================================================== 7. mission-process crash (mocked)

def test_mission_process_crash_mid_hop_sends_nothing_afterwards_and_leaves_vehicles_airborne(cf, tmp_path):
    """
    A crash of the mission process = the orchestrator task disappears. With the mocks the only observable property is
    that no command follows the crash, and that the vehicles are left as they were (here: airborne). What the real
    autopilot then does is a parameter question (report §6): with the official parameters, nothing reacts.
    """
    orch = hop_orch(tmp_path, fast())

    async def scenario():
        task = asyncio.create_task(orch.run(max_duration_s=600.0))
        while orch._mission_phase not in ("HOLD", "LEG", "DWELL"):
            await asyncio.sleep(0.02)
        counts = {u: len(f.calls) for u, f in fleet(cf).items()}
        task.cancel()                                             # the process is gone: no finally-recovery
        await asyncio.gather(task, return_exceptions=True)
        return counts
    before = asyncio.run(scenario())
    for u, f in fleet(cf).items():
        after = [c[0] for c in f.calls[before[u]:]]
        assert not set(after) & {"return_to_spawn", "forced_land", "land_if_open_ground", "land"}
    assert all(f.state.armed for f in fleet(cf).values())       # left airborne: only the autopilot remains
    assert orch.safety_timeline.get("recovery_status") is None   # and nothing claims a recovery


def test_official_parameters_give_no_autopilot_fallback_for_link_or_battery():
    """Read-only audit of the RECORDED boot dump of a prior live session with the official parm (2D-FIX session A)."""
    if not BOOT_DUMP.exists():
        pytest.skip("boot dump evidence not present")
    params = {}
    for line in BOOT_DUMP.read_text().splitlines():
        parts = line.split()
        if len(parts) >= 2 and not line.startswith("#"):
            try:
                params[parts[0]] = float(parts[1])
            except ValueError:
                pass
    audit = audit_failsafes(params, companion_sysid=None)
    assert audit.link_loss == "NO_AUTOPILOT_FALLBACK"              # FS_GCS_ENABLE 0
    assert audit.battery == "NO_AUTOPILOT_FALLBACK"                # BATT_FS_LOW_ACT 0, BATT_FS_CRT_ACT 0
    assert audit.dead_reckoning == "UNREACHABLE_SIM_AHRS"          # FS_DR_ENABLE 2 with AHRS_EKF_TYPE 10
    assert params["FS_EKF_ACTION"] == 1 and params["FS_THR_ENABLE"] == 1 and params["MAV_GCS_SYSID"] == 255


# =============================================================================== 8. step B thin coverage, widened

@pytest.mark.parametrize("n", (4, 6))
@pytest.mark.parametrize("fault,reason,outcome,commanded", [
    (lambda f: setattr(f.state, "relative_altitude_m", 60.0), "ALTITUDE_OVERSHOOT", "INTERRUPTED_HELD", True),
    (lambda f: setattr(f.state, "flight_mode", "LOITER"), "OPERATOR_TAKEOVER", "INTERRUPTED_OPERATOR", False),
    (lambda f: setattr(f.state, "armed", False), "UNEXPECTED_DISARM", "INTERRUPTED_NO_COMMAND", False),
])
def test_climb_checks_on_a_middle_vehicle_of_a_larger_fleet(cf, tmp_path, n, fault, reason, outcome, commanded):
    orch = multi_orch(tmp_path, n)
    cf.inject[(3, 5)] = fault
    asyncio.run(orch.initialize())
    asyncio.run(orch.takeoff_fleet())
    e = interrupts(orch)[V[2]]
    assert (e["reason"], e["outcome"]) == (reason, outcome)
    assert bool(calls_of(fleet(cf)[V[2]], "hold")) is commanded
    for u in V[:n]:
        if u != V[2]:
            assert interrupts(orch)[u]["outcome"] == "INTERRUPTED_HELD"


@pytest.mark.parametrize("n", (2, 4, 6))
def test_repeated_interrupt_requests_for_every_vehicle_are_idempotent(cf, tmp_path, n):
    orch = init(tmp_path, n)

    async def scenario():
        for u in V[:n]:
            orch.climb_status[u] = "CLIMBING"
            await orch.drones[u].takeoff(5.0)
        for _ in range(3):
            await orch._interrupt_climbs([(u, None, "T", "", True, None) for u in V[:n]])
    asyncio.run(scenario())
    for f in fleet(cf).values():
        assert len(calls_of(f, "hold")) == 1
    assert len(orch.safety_timeline["climb_interruptions"]) == n


@pytest.mark.parametrize("n", (4, 6))
def test_supervisor_forced_landing_is_not_replaced_by_a_hold_in_a_larger_fleet(cf, tmp_path, n):
    def fault(f):
        f.state.battery_percentage = 5.0
        ClimbFake.ages[int(f.vehicle.sysid)] = {"gps": 60.0}
    orch = multi_orch(tmp_path, n)
    cf.inject[(n, 4)] = fault
    asyncio.run(takeoff_then_shutdown(orch))
    f = fleet(cf)[V[n - 1]]
    e = interrupts(orch)[V[n - 1]]
    assert e["outcome"] == "INTERRUPTED_FAILSAFE_LANDING"
    assert calls_of(f, "forced_land") and not calls_of(f, "hold") and not calls_of(f, "return_to_spawn")
    assert ledger_of(orch, V[n - 1], "forced_land")[-1].owner == "EMERGENCY"


@pytest.mark.parametrize("age", [{"position": 30.0}, {"heartbeat": 30.0}, {"position": None}])
def test_land_and_isolate_needs_a_fresh_link_for_each_kind_of_staleness(cf, tmp_path, age):
    orch = init(tmp_path)
    ClimbFake.ages[1] = age
    asyncio.run(orch._land_and_isolate(V[0], "CLIMB_TIMEOUT"))
    assert not calls_of(fleet(cf)[V[0]], "land")
    assert ledger_of(orch, V[0], "land")[-1].status == "COMMAND_FAILED"


def test_land_and_isolate_lands_with_a_fresh_link_and_records_it(cf, tmp_path):
    orch = init(tmp_path)
    asyncio.run(orch._land_and_isolate(V[1], "CLIMB_TIMEOUT"))
    assert calls_of(fleet(cf)[V[1]], "land")
    assert ledger_of(orch, V[1], "land")[-1].status == "COMMAND_ACKNOWLEDGED"


def test_release_wait_supervision_catches_an_overshoot_after_the_climb(cf, tmp_path):
    orch = init(tmp_path)

    async def scenario():
        orig = orch._takeoff_safety_tick
        n = {"k": 0}

        async def tick(tasks):
            if not tasks:
                n["k"] += 1
                if n["k"] == 1:
                    fleet(cf)[V[0]].state.relative_altitude_m = 60.0
                    fleet(cf)[V[1]].state.relative_altitude_m = 10.0      # keeps the release waiting
            await orig(tasks)
        orch._takeoff_safety_tick = tick
        await orch.takeoff_fleet()
    asyncio.run(scenario())
    assert interrupts(orch)[V[0]]["reason"] == "ALTITUDE_OVERSHOOT"
    assert interrupts(orch)[V[0]]["climb_task"] == "NOT_RUNNING"
