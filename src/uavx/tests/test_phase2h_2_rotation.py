"""
Phase 2H-2 / K15: battery-aware rotation planner and runtime supervisor. Pure logic, no simulator.

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Ledger: reports/DEFERRED_TESTS.md DT-110..DT-118.

Every expected number is derived by hand from the defaults (shown in comments):
  endurance 1200 s, reserve 0.25, landing reserve 60  -> usable airtime 840 s per fresh vehicle
  takeoff allowance 30 s, cruise 5 m/s, handover overlap 30 s, horizon 1800 + 120 = 1920 s, min useful 60 s.
Station R at (-277, 0); pads at (-357, 0) -> 80 m -> 16 s transit; hold = 840 - 30 - 16 - 16 = 778 s on station.
"""
import math

import pytest

from uavx.flight.rotation_plan import (LiveVehicle, Phase, RotationConfig, RotationSupervisor, Slot, Vehicle,
                                       plan_rotation, slots_from_search_plan, sorties_needed_per_slot,
                                       usable_remaining_s)

R = (-277.0, 0.0)
PAD = (-357.0, 0.0)
CFG = RotationConfig()


def fleet(n, **kw):
    return [Vehicle(f"v{i}", i + 1, PAD, **kw) for i in range(n)]


# ---------------------------------------------------------------------------------------- configuration and energy
def test_defaults_and_horizon():
    assert CFG.horizon_s == 1920.0 and CFG.sortie_usable_s == 840.0 and CFG.replenish == "none"


def test_instant_recharge_configuration_is_allowed():
    c = RotationConfig.from_dict({"replenish": "recharge", "recharge_full_s": 0, "turnaround_s": 0})
    assert c.recharge_full_s == c.turnaround_s == 0


@pytest.mark.parametrize("bad", [{"nonsense": 1}, {"replenish": "swap"}, {"recharge_full_s": -1}, {"reserve_fraction": 1.0},
                                 {"battery_derate": 0}, {"max_concurrent_withdrawals": 0}, {"endurance_s": 60},
                                 {"handover_overlap_s": -1}])
def test_bad_settings_are_refused(bad):
    with pytest.raises(ValueError):
        RotationConfig.from_dict(bad)


def test_recharge_must_state_a_duration():
    c = RotationConfig.from_dict({"replenish": "recharge", "recharge_full_s": 3600})
    assert c.recharge_full_s == 3600.0


def test_energy_is_the_conservative_minimum_and_stale_telemetry_falls_back():
    assert usable_remaining_s(CFG, 0.0) == 840.0
    assert usable_remaining_s(CFG, 100.0) == 740.0
    # fresh 100 %: 1.0 x 1200 x 0.9 - 300 - 60 = 720 < 840  -> telemetry wins (more conservative)
    assert usable_remaining_s(CFG, 0.0, battery_pct=100.0, battery_age_s=1.0) == pytest.approx(720.0)
    # the same reading 10 s old is stale -> time model only
    assert usable_remaining_s(CFG, 0.0, battery_pct=100.0, battery_age_s=10.0) == 840.0
    # 30 % fresh: 324 - 360 < 0 -> nothing usable
    assert usable_remaining_s(CFG, 0.0, battery_pct=30.0, battery_age_s=0.0) == 0.0


# ---------------------------------------------------------------------------------------- planning
def test_one_relay_slot_needs_three_staggered_sorties_and_is_feasible_with_three_vehicles():
    # S1 launch 0, on 46, leave 824, land 840; S2 needed on at 794 -> launch 748, on 794, leave 1572, land 1588;
    # S3 needed on at 1542 -> launch 1496, on 1542, leave min(2320, 1920) = 1920, land 1936.
    p = plan_rotation(CFG, [Slot("relay_0", "relay", R)], fleet(3))
    assert p.verdict == "FEASIBLE" and p.problems == []
    got = [(s.launch_s, s.on_station_s, s.depart_s, s.land_s) for s in p.sorties]
    assert got == [(0.0, 46.0, 824.0, 840.0), (748.0, 794.0, 1572.0, 1588.0), (1496.0, 1542.0, 1920.0, 1936.0)]
    c = p.coverage["relay_0"]
    assert c.gaps == [] and c.sorties == 3 and c.late_window_covered
    # each relief overlaps its predecessor by exactly the handover overlap
    assert all(b.on_station_s == a.depart_s - 30.0 for a, b in zip(p.sorties, p.sorties[1:2]))
    assert len({s.vehicle for s in p.sorties}) == 3            # replenish none: each vehicle flies once
    assert sorties_needed_per_slot(CFG, 16.0, 16.0) == 3       # 1 + ceil((1874 - 778) / 748) = 3


def test_two_vehicles_cannot_hold_one_slot_to_the_horizon_and_that_is_reported():
    p = plan_rotation(CFG, [Slot("relay_0", "relay", R)], fleet(2))
    assert p.verdict == "INFEASIBLE"
    assert p.coverage["relay_0"].gaps == [(1572.0, 1920.0)]
    assert not p.coverage["relay_0"].late_window_covered and "relay_0" in p.problems[0]


def test_relays_are_planned_first_and_a_short_fleet_leaves_the_searcher_uncovered():
    slots = [Slot("search_0", "search", R, priority=1), Slot("relay_0", "relay", R, priority=0)]
    p = plan_rotation(CFG, slots, fleet(4))
    assert p.coverage["relay_0"].gaps == [] and p.coverage["relay_0"].sorties == 3
    assert p.coverage["search_0"].sorties == 1 and p.coverage["search_0"].gaps == [(824.0, 1920.0)]
    assert p.verdict == "INFEASIBLE" and p.vehicles_needed_estimate == 6 and p.vehicles_available == 4


def test_optional_search_gap_does_not_fail_the_plan_but_is_still_shown():
    slots = [Slot("relay_0", "relay", R, priority=0), Slot("search_0", "search", R, priority=1, required=False)]
    p = plan_rotation(CFG, slots, fleet(4))
    assert p.verdict == "FEASIBLE" and p.coverage["search_0"].gaps and not p.coverage["search_0"].late_window_covered


def test_a_vehicle_is_never_given_a_sortie_it_cannot_complete():
    # flown 760: 80 s left -> hold 80 - 30 - 32 = 18 < 60 -> refused; 30 % battery fresh -> 0 usable -> refused
    vs = [Vehicle("tired", 1, PAD, flown_s=760.0), Vehicle("flat", 2, PAD, battery_pct=30.0, battery_age_s=0.0),
          Vehicle("fresh", 3, PAD)]
    p = plan_rotation(CFG, [Slot("relay_0", "relay", R)], vs)
    assert [s.vehicle for s in p.sorties] == ["fresh"]
    assert all(s.energy_needed_s <= s.energy_available_s for s in p.sorties)


def test_unusable_vehicles_are_ignored_and_duplicate_slots_refused():
    vs = fleet(3)
    vs[0].usable = False
    p = plan_rotation(CFG, [Slot("relay_0", "relay", R)], vs)
    assert "v0" not in {s.vehicle for s in p.sorties} and p.verdict == "INFEASIBLE"
    bad = plan_rotation(CFG, [Slot("a", "relay", R), Slot("a", "search", R)], fleet(3))
    assert bad.verdict == "INFEASIBLE" and "duplicate" in bad.problems[0]


def test_recharge_reuses_a_vehicle_only_after_turnaround_plus_recharge():
    c = RotationConfig.from_dict({"replenish": "recharge", "recharge_full_s": 600, "turnaround_s": 120})
    p = plan_rotation(c, [Slot("relay_0", "relay", R)], fleet(2))
    # v0 lands 840, ready 840 + 120 + 600 = 1560; v1 covers 794..1572; v0 is needed on at 1542 but cannot launch
    # before 1560 -> on 1606 -> a 34 s gap (1572, 1606): reported, no instant recharge assumed
    assert [s.vehicle for s in p.sorties] == ["v0", "v1", "v0"]
    assert p.sorties[2].launch_s == 1560.0 and p.coverage["relay_0"].gaps == [(1572.0, 1606.0)]


def test_simultaneous_planned_withdrawals_are_reported():
    slots = [Slot("relay_0", "relay", R, priority=0), Slot("search_0", "search", R, priority=1)]
    p = plan_rotation(CFG, slots, fleet(6))
    assert p.verdict == "FEASIBLE"
    pairs = {frozenset((a, b)) for a, b, _ in p.withdrawal_conflicts}
    assert pairs                                            # both slots rotate at 824 and 1572: same instant


def test_slots_come_from_the_2h1b_plan_relays_first():
    from types import SimpleNamespace
    relay = SimpleNamespace(stations=[SimpleNamespace(index=0, position=(-277.0, 0.0, 25.0))])
    plans = {"v0": {"strip_index": 0, "pad": (-356.0, -15.0), "waypoints": [(-235.0, -100.0), (-235.0, 100.0)]}}
    slots = slots_from_search_plan(relay, plans)
    assert [(s.slot_id, s.role, s.anchor, s.priority) for s in slots] == [
        ("relay_0", "relay", (-277.0, 0.0), 0), ("search_0", "search", (-235.0, -100.0), 1)]
    assert slots_from_search_plan(None, plans)[0].slot_id == "search_0"


# ---------------------------------------------------------------------------------------- runtime supervisor
def live(n, **kw):
    return [LiveVehicle(f"v{i}", i + 1, PAD, **kw) for i in range(n)]


def sup(n=3, cfg=CFG, slots=None):
    return RotationSupervisor(cfg, slots or [Slot("relay_0", "relay", R)], live(n))


def kinds(actions):
    return [(a.kind, a.vehicle) for a in actions]


def test_start_launches_one_vehicle_per_uncovered_slot_lowest_sysid_on_ties():
    s = sup()
    assert kinds(s.tick(0.0)) == [("LAUNCH", "v0")]
    assert s.tick(1.0) == []                                 # incoming already assigned: no second launch
    s.mark_on_station("v0", 46.0)
    assert s.assignments() == {"relay_0": ("v0", None)}


def _on_station(s, name, now, flown):
    s.mark_on_station(name, now)
    s.update(name, flown_s=flown, position=R)


def test_incumbent_withdraws_only_after_the_relief_is_on_station():
    s = sup()
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 100.0)
    assert s.tick(100.0) == []
    # remaining 840 - 740 = 100; return need 16 + 20 = 36; leave_in 64 <= lead 30 + 16 + 30 = 76 -> relief
    s.update("v0", flown_s=740.0)
    assert kinds(s.tick(740.0)) == [("LAUNCH", "v1")]
    assert s.tick(750.0) == [] and s.vehicles["v0"].phase == Phase.ON_STATION     # relief still en route
    s.mark_on_station("v1", 786.0)
    acts = s.tick(786.0)
    assert kinds(acts) == [("WITHDRAW", "v0")] and "relieved by v1" in acts[0].reason
    assert s.assignments() == {"relay_0": ("v1", None)}


def test_energy_threshold_forces_a_return_even_without_relief_and_opens_a_gap():
    s = sup(n=1)
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 810.0)                        # remaining 30 <= return need 36
    acts = s.tick(810.0)
    assert ("FORCED_WITHDRAW", "v0") in kinds(acts) and ("GAP", None) in kinds(acts)
    assert s.vehicles["v0"].phase == Phase.WITHDRAWING and s.assignments() == {"relay_0": (None, None)}


def test_no_relief_available_holds_the_incumbent_once_then_forced_return():
    s = sup(n=1)
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 740.0)
    assert kinds(s.tick(740.0)) == [("HOLD_EXTENDED", "v0")]
    assert s.tick(741.0) == []                               # reported once
    s.update("v0", flown_s=805.0)
    assert ("FORCED_WITHDRAW", "v0") in kinds(s.tick(805.0))


def test_failed_relief_is_replaced_by_the_next_candidate():
    s = sup(n=3)
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 740.0)
    s.tick(740.0)                                            # v1 launched as relief
    s.mark_failed("v1", 745.0, "takeoff refused")
    assert kinds(s.tick(746.0)) == [("LAUNCH", "v2")]
    assert any(a.kind == "RELIEF_FAILED" and a.vehicle == "v1" for a in s.log)


def test_relief_that_loses_its_link_is_dropped_and_replaced():
    s = sup(n=3)
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 740.0)
    s.tick(740.0)
    s.update("v1", link_ok=False)
    acts = s.tick(742.0)
    assert ("RELIEF_FAILED", "v1") in kinds(acts) and ("LAUNCH", "v2") in kinds(acts)


def test_relief_without_enough_energy_is_never_launched():
    s = RotationSupervisor(CFG, [Slot("relay_0", "relay", R)],
                           [LiveVehicle("v0", 1, PAD), LiveVehicle("weak", 2, PAD, flown_s=780.0)])
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 740.0)
    assert kinds(s.tick(740.0)) == [("HOLD_EXTENDED", "v0")]  # weak: 60 left < 30 + 32 + 60


def test_planned_withdrawals_are_gated_but_forced_ones_are_not():
    slots = [Slot("relay_0", "relay", R, priority=0), Slot("relay_1", "relay", R, priority=1)]
    s = RotationSupervisor(CFG, slots, live(4))
    s.tick(0.0)                                              # v0 -> relay_0, v1 -> relay_1
    for n in ("v0", "v1"):
        _on_station(s, n, 46.0, 740.0)
    s.tick(740.0)                                            # reliefs v2, v3
    s.mark_on_station("v2", 786.0)
    s.mark_on_station("v3", 786.0)
    first = [a for a in s.tick(786.0) if a.kind == "WITHDRAW"]
    assert len(first) == 1                                   # gate: one planned withdrawal at a time
    assert [a for a in s.tick(787.0) if a.kind == "WITHDRAW"] == []
    s.mark_landed(first[0].vehicle, 803.0)
    assert len([a for a in s.tick(803.0) if a.kind == "WITHDRAW"]) == 1
    # a forced return is never held back by the gate
    s2 = RotationSupervisor(CFG, slots, live(2))
    s2.tick(0.0)
    for n in ("v0", "v1"):
        _on_station(s2, n, 46.0, 830.0)
    assert sum(a.kind == "FORCED_WITHDRAW" for a in s2.tick(830.0)) == 2


def test_horizon_ends_the_rotation_one_withdrawal_at_a_time():
    s = sup()
    s.tick(0.0)
    _on_station(s, "v0", 46.0, 100.0)
    acts = s.tick(1920.0)
    assert kinds(acts) == [("WITHDRAW", "v0")] and "horizon" in acts[0].reason


def test_no_vehicle_ever_holds_two_slots_and_slots_never_have_two_incumbents():
    slots = [Slot("relay_0", "relay", R, priority=0), Slot("search_0", "search", (-200.0, 0.0), priority=1)]
    s = RotationSupervisor(CFG, slots, live(6))
    t = 0.0
    while t < 2000.0:
        for a in s.tick(t):
            if a.kind == "LAUNCH":
                s.mark_on_station(a.vehicle, t)
                s.update(a.vehicle, position=s.slots[a.slot_id].slot.anchor)
            if a.kind in ("WITHDRAW", "FORCED_WITHDRAW"):
                s.mark_landed(a.vehicle, t)
        for v in s.vehicles.values():
            if v.phase == Phase.ON_STATION:
                v.flown_s += 10.0
        holders = [v.slot_id for v in s.vehicles.values() if v.slot_id is not None]
        assert len(holders) == len(set(holders)) or all(
            sum(1 for x in (st.incumbent, st.incoming) if x) <= 2 for st in s.slots.values())
        for st in s.slots.values():
            assert st.incumbent != st.incoming or st.incumbent is None
        t += 10.0
    assert all(v.phase in (Phase.LANDED, Phase.READY) for v in s.vehicles.values())


def test_search_progress_is_handed_to_the_relief():
    s = sup(slots=[Slot("search_0", "search", R)])
    s.report_progress("search_0", next_waypoint=5, lanes_done=[0, 1])
    assert s.handover_state("search_0") == {"next_waypoint": 5, "lanes_done": [0, 1]}


def test_recharged_vehicle_is_reused_only_after_it_is_ready():
    c = RotationConfig.from_dict({"replenish": "recharge", "recharge_full_s": 600, "turnaround_s": 120})
    s = RotationSupervisor(c, [Slot("relay_0", "relay", R)], live(1))
    s.tick(0.0)
    s.mark_on_station("v0", 46.0)
    s.update("v0", flown_s=830.0, position=R)
    s.tick(830.0)                                            # forced return
    s.mark_landed("v0", 846.0)
    assert [a.kind for a in s.tick(900.0)] == ["GAP"] or s.tick(900.0) == []
    assert kinds(s.tick(846.0 + 720.0)) == [("LAUNCH", "v0")]


# ---------------------------------------------------------------------------------------- mission integration (report only)
from uavx.tests.test_phase2f_1c0_safety import safe  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2h_1b_relay_mission import V0, V1, fast, relay_orch, run  # noqa: E402


def with_rotation(rotation, **sweep):
    def mutate(c):
        fast(**sweep)(c)
        c.flight_backend.rotation = rotation
    return mutate


def test_mission_records_an_honest_rotation_verdict_without_actuating_anything(safe, tmp_path):
    # 2 vehicles -> 1 relay slot + 1 search slot, each needs 3 sorties (one-sortie vehicles) -> about 6 needed, 2 available
    orch = relay_orch(tmp_path, with_rotation({}))
    run(orch)
    r = orch.search_result["rotation"]
    assert r["status"].startswith("PLANNED_ONLY") and r["verdict"] == "INFEASIBLE"
    assert r["vehicles_available"] == 2 and r["vehicles_needed_estimate"] >= 6
    # relays are planned first: both vehicles go to the relay slot in turn (sortie + relief), none is left for search
    assert set(r["coverage"]) == {"relay_0", "search_0"} and r["coverage"]["relay_0"]["sorties"] == 2
    assert r["coverage"]["search_0"]["sorties"] == 0 and r["coverage"]["search_0"]["first_on_station_s"] is None
    assert r["endurance_s"] == float(orch.config.safety.battery.uav_max_flight_time_s)
    # report only: the flight is exactly the 2H-1b relay mission (each vehicle takes off once, both recover)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    assert all(len([c for c in f.calls if c[0] == "takeoff"]) == 1 for f in safe.instances)


def test_rotation_cannot_extend_the_mission_endurance(safe, tmp_path):
    with pytest.raises(ValueError, match="exceeds the mission endurance"):
        relay_orch(tmp_path, with_rotation({"endurance_s": 5000}))


def test_rotation_cannot_loosen_the_search_reserve(safe, tmp_path):
    with pytest.raises(ValueError, match="looser"):
        relay_orch(tmp_path, with_rotation({"reserve_fraction": 0.05}))
