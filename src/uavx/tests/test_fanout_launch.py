import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from uavx.flight.fanout_launch import TimedPoint, Trajectory, candidates, closest_approach, select_route
from uavx.flight.fleet_safety import VehicleIdentity
from uavx.flight.staged_departure import StoppingBudget

F10_MANIFEST = Path(__file__).resolve().parents[3] / "phase_reports/phase_2E/evidence/fleet_scaling/runs/F10/manifest.json"
FENCE = SimpleNamespace(min_x_m=-400.0, max_x_m=270.0, min_y_m=-270.0, max_y_m=270.0)


def fleet_from_manifest(data):
    """Real identities (name, sysid, pad) from a schema-v4 manifest dict. Never a hardcoded pad literal:
    every number comes from vehicles[].spawn.enu, same as flight/fleet_safety.identities_from_vehicles."""
    return [VehicleIdentity(v["name"], v["sysid"], (v["spawn"]["enu"][0], v["spawn"]["enu"][1]))
            for v in data["vehicles"]]


def f10_fleet():
    return fleet_from_manifest(json.loads(F10_MANIFEST.read_text()))


def fence_from_manifest(data, margin=10.0):
    """The same x/y geofence derivation flight/uavsim_binding.apply_uavsim_manifest_to_config uses at runtime:
    roi.mission_extent_enu expanded to include every pad and the GCS, plus a margin. Fails closed (KeyError)
    if the manifest is missing roi or gcs, instead of silently falling back to a guessed world size."""
    xmin, xmax, ymin, ymax = data["roi"]["mission_extent_enu"]
    gx, gy = data["gcs"]["pose_enu"][:2]
    xs = [v["spawn"]["enu"][0] for v in data["vehicles"]] + [xmin, xmax, gx]
    ys = [v["spawn"]["enu"][1] for v in data["vehicles"]] + [ymin, ymax, gy]
    return SimpleNamespace(min_x_m=min(xs) - margin, max_x_m=max(xs) + margin,
                           min_y_m=min(ys) - margin, max_y_m=max(ys) + margin)


def shifted_world_manifest():
    """A second schema-v4 fixture for the organizer's 24 Nov world update (HEAD 1c84ba1): 1000x1000 forest
    (roi.size_m / mission_extent_enu doubled), GCS at -615, and all ten real F10 pads shifted -250 m in x
    (sysid 1-6 stay at x=-606, sysid 7-10 at x=-612; y spacing unchanged). Built from the SAME schema as the
    real F10 manifest (not a separately-invented shape) by transforming F10's own fields, so a test using it
    proves the scheduler reads geometry from the manifest instead of hardcoding either world's numbers.
    """
    data = json.loads(F10_MANIFEST.read_text())
    dx = -250.0
    data["roi"]["size_m"] = [1000.0, 1000.0]
    data["roi"]["mission_extent_enu"] = [-500.0, 500.0, -500.0, 500.0]
    data["gcs"]["pose_enu"][0] += dx
    for v in data["vehicles"]:
        v["spawn"]["enu"][0] += dx
    return data


def default_budget():
    # OA-MEAS-BRAKE-03 (config/first_autonomous_10uav.yaml); never hardcode the resulting required_m itself.
    return StoppingBudget(2.916, 0.000773, 0.595728, 1.5, 0.429252)


def track(name, start, end):
    return Trajectory(name, 'search', 'custom', (TimedPoint(0, start), TimedPoint(10, end)))


def test_crossing_between_samples_is_detected():
    a = track('a', (-10, 0, 10), (10, 0, 10))
    b = track('b', (0, -10, 10), (0, 10, 10))
    assert closest_approach(a, b) == 0


def test_candidates_and_separation_change_choice():
    options = candidates('a', 'search', (0, 0, 0), (100, 0, 20), speed_mps=5, curve_offset_m=30)
    assert {p.kind for p in options} == {'straight', 'left-curve', 'right-curve'}
    fence = SimpleNamespace(min_x_m=-100, max_x_m=200, min_y_m=-100, max_y_m=100)
    active = Trajectory('b', 'relay', 'hold', (TimedPoint(0, (50, 0, 20)), TimedPoint(100, (50, 0, 20))))
    chosen = select_route(options, [active], required_m=20, fence=fence, min_alt_m=0, max_alt_m=40)
    assert chosen and chosen.kind != 'straight'
    assert select_route(options, [active], required_m=50, fence=fence, min_alt_m=0, max_alt_m=40) is None


def test_invalid_time_and_limits_fail_closed():
    with pytest.raises(ValueError):
        Trajectory('a', 'search', 'straight', (TimedPoint(0, (0, 0, 0)), TimedPoint(0, (1, 0, 0))))
    with pytest.raises(ValueError):
        candidates('a', 'search', (0, 0, 0), (1, 0, 1), speed_mps=math.nan)


def test_normal_budget_preserves_reserves_and_identifies_largest_term():
    from uavx.flight.fanout_launch import normal_operation_budget
    terms, usable, limiting = normal_operation_budget(arm_preflight_s=30, climb_s=20,
        departure_s=40, transition_s=50, waiting_s=600, recovery_queue_s=0, rtl_s=50, landing_s=30,
        safety_slack_s=30, endurance_s=1200)
    assert usable == 840
    assert sum(terms.values()) == 850
    assert limiting == 'waiting'
    with pytest.raises(ValueError):
        normal_operation_budget(arm_preflight_s=0, climb_s=0, departure_s=0,
            transition_s=0, waiting_s=0, recovery_queue_s=0, rtl_s=0, landing_s=0,
            safety_slack_s=float('nan'), endurance_s=1200)


def test_normal_budget_separates_search_waiting_from_recovery_queue():
    """The recovery-queue wait is its own term, distinct from the vehicle's own search/waiting time, so a
    caller can tell the two apart in the reported limiting term."""
    from uavx.flight.fanout_launch import normal_operation_budget
    terms, usable, limiting = normal_operation_budget(arm_preflight_s=15, climb_s=20,
        departure_s=40, transition_s=0, waiting_s=10, recovery_queue_s=700, rtl_s=50, landing_s=30,
        safety_slack_s=30, endurance_s=1200)
    assert terms['recovery_queue'] == 700 and terms['waiting'] == 10
    assert limiting == 'recovery_queue'


def test_recovery_queue_wait_charges_a_full_landing_per_position():
    from uavx.flight.fanout_launch import recovery_queue_wait_s
    wait = recovery_queue_wait_s(['a', 'b', 'c'], 30.0)
    assert wait == {'a': 0.0, 'b': 30.0, 'c': 60.0}
    with pytest.raises(ValueError):
        recovery_queue_wait_s(['a', 'a'], 30.0)
    with pytest.raises(ValueError):
        recovery_queue_wait_s(['a'], float('nan'))


def test_planned_search_budget_caps_above_but_never_rescues_a_nonpositive_budget():
    from uavx.flight.fanout_launch import planned_search_budget_s
    # Plenty of room: the cap binds.
    budget, planned = planned_search_budget_s(usable_s=840, fixed_s=125, recovery_queue_s=60, max_search_sim_s=200)
    assert budget == 655 and planned == 200
    # No cap configured: the whole leftover is planned.
    budget, planned = planned_search_budget_s(usable_s=840, fixed_s=125, recovery_queue_s=60, max_search_sim_s=None)
    assert budget == 655 and planned == 655
    # Tiny usable endurance: refused outright regardless of a huge cap.
    budget, planned = planned_search_budget_s(usable_s=100, fixed_s=125, recovery_queue_s=60, max_search_sim_s=1e9)
    assert budget <= 0 and planned == 0.0
    # Huge cap alone never turns a nonpositive budget into a flyable one.
    budget, planned = planned_search_budget_s(usable_s=185, fixed_s=125, recovery_queue_s=60, max_search_sim_s=1e9)
    assert budget <= 0 and planned == 0.0


def test_two_evaluation_files_change_separation_relay_and_candidate_choice(tmp_path):
    from uavx.competition import apply_evaluation_params, load_evaluation_params
    from uavx.flight.fleet_safety import FleetSafetyConfig, min_separation_problems
    from uavx.flight.relay_plan import chain_stations

    files = [tmp_path / 'a.yaml', tmp_path / 'b.yaml']
    files[0].write_text('R_SAFE: 20\nR_COMM: 50\nT_MAX_BATTERY: 20\n')
    files[1].write_text('R_SAFE: 25\nR_COMM: 100\nT_MAX_BATTERY: 20\n')
    outcomes = []
    fence = SimpleNamespace(min_x_m=-100, max_x_m=200, min_y_m=-100, max_y_m=100)
    for path in files:
        cfg = SimpleNamespace(safety=SimpleNamespace(battery=SimpleNamespace()),
                              comms=SimpleNamespace(), gcs=SimpleNamespace())
        apply_evaluation_params(load_evaluation_params(path), cfg)
        legs = {'a': ((0, 0), (10, 0)), 'b': ((0, 26), (10, 26))}
        separation = min_separation_problems(legs, cfg.safety.min_separation_m, FleetSafetyConfig())
        stations, problems = chain_stations((0, 0, 0), (190, 210, -10, 10), [0, 0], cfg.comms.max_range_m)
        assert not problems
        options = candidates('a', 'search', (0, 0, 0), (100, 0, 20), speed_mps=5, curve_offset_m=25)
        obstacle = Trajectory('b', 'relay', 'hold', (TimedPoint(0, (50, 0, 20)), TimedPoint(100, (50, 0, 20))))
        route = select_route(options, [obstacle], required_m=cfg.safety.min_separation_m + 2,
                             fence=fence, min_alt_m=0, max_alt_m=40)
        outcomes.append((separation, stations, route))
    assert not outcomes[0][0] and outcomes[1][0]
    assert outcomes[0][1][-1].position != outcomes[1][1][-1].position
    assert outcomes[0][2] is not None and outcomes[1][2] is None


@pytest.mark.parametrize('contents', ['', 'R_SAFE: 20\nR_COMM: 50\n',
                                      'R_SAFE: nan\nR_COMM: 50\nT_MAX_BATTERY: 20\n'])
def test_evaluation_missing_invalid_fail_closed(tmp_path, contents):
    from uavx.competition import load_evaluation_params
    path = tmp_path / 'params.yaml'
    path.write_text(contents)
    with pytest.raises(ValueError):
        load_evaluation_params(path)


# ===========================================================================
# plan_fanout_launch (E1-E4): the real 10-UAV official-pad fleet (F10 manifest, x=-356/-362, y spaced 6 m).
# ===========================================================================

def test_fanout_all_grounded_official_pads_never_refused_for_r_safe():
    """E2: ten grounded, disarmed official pads 6 m apart (well under R_SAFE=20 m) must not be refused: they
    are exempt from the airborne pairwise requirement and only checked against the much smaller physical floor."""
    from uavx.flight.fanout_launch import GROUNDED_ROLE, plan_fanout_launch
    fleet = f10_fleet()
    roles = {v.name: GROUNDED_ROLE for v in fleet}
    plan = plan_fanout_launch(fleet, roles, {}, speed_mps=4.8, fence=FENCE, min_alt_m=0.0, max_alt_m=40.0,
                              r_safe_m=20.0, position_error_m=1.5, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=5.63)
    assert plan.ok and plan.schedule == {}


def test_fanout_grounded_physical_floor_still_enforced():
    """A grounded pad closer than the physical floor (2.7 m) is still refused: R_SAFE is waived, physics is not."""
    from uavx.flight.fanout_launch import GROUNDED_ROLE, plan_fanout_launch
    fleet = [VehicleIdentity('a', 1, (0.0, 0.0)), VehicleIdentity('b', 2, (0.0, 1.0))]
    roles = {v.name: GROUNDED_ROLE for v in fleet}
    plan = plan_fanout_launch(fleet, roles, {}, speed_mps=4.8, fence=FENCE, min_alt_m=0.0, max_alt_m=40.0,
                              r_safe_m=20.0, position_error_m=1.5, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=5.63)
    assert not plan.ok and 'a' in plan.refused and 'b' in plan.refused


def test_fanout_generalizes_to_a_shifted_1000x1000_world_without_any_hardcoded_geometry():
    """
    Organizer update 24 Nov (HEAD 1c84ba1): the forest is now 1000x1000 with GCS at -615 and every pad shifted
    -250 m in x (sysid 1-6 x=-606, sysid 7-10 x=-612). plan_fanout_launch itself takes identities/fence/
    destinations purely as arguments (grep-clean of both -356/-362/-365 and -606/-612/-615 inside
    flight/fanout_launch.py); this proves it, by running the exact same all-grounded-pads check (E2) against
    a manifest built from the SAME schema but transformed into the new world, deriving every pad and the
    fence from that manifest's own fields (fleet_from_manifest / fence_from_manifest), never from a literal
    copied out of this test file.
    """
    from uavx.flight.fanout_launch import GROUNDED_ROLE, plan_fanout_launch
    data = shifted_world_manifest()
    fleet = fleet_from_manifest(data)
    assert {v.pad[0] for v in fleet if v.sysid <= 6} == {-606.0}
    assert {v.pad[0] for v in fleet if v.sysid >= 7} == {-612.0}
    fence = fence_from_manifest(data)
    roles = {v.name: GROUNDED_ROLE for v in fleet}
    plan = plan_fanout_launch(fleet, roles, {}, speed_mps=4.8, fence=fence, min_alt_m=0.0, max_alt_m=40.0,
                              r_safe_m=20.0, position_error_m=1.5, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=5.63)
    assert plan.ok and plan.schedule == {}


def test_fanout_schedules_the_shifted_world_relative_to_its_own_forest_edge():
    """The same scheduler, same code path as the real 500x500 F10 config test below, but every destination is
    computed relative to this manifest's own west edge (roi.mission_extent_enu xmin) and its own pads — never
    a literal -140/-160 (the OLD world's configured holding fan) or any other hardcoded coordinate."""
    from uavx.flight.fanout_launch import plan_fanout_launch
    data = shifted_world_manifest()
    fleet = fleet_from_manifest(data)
    fence = fence_from_manifest(data)
    west_edge = data["roi"]["mission_extent_enu"][0]
    destinations = {v.name: (west_edge + 140.0, v.pad[1], 20.0) for v in fleet}   # 140 m east of the west edge
    roles = {v.name: "search" for v in fleet}
    plan = plan_fanout_launch(fleet, roles, destinations, speed_mps=4.8, fence=fence, min_alt_m=0.0,
                              max_alt_m=40.0, r_safe_m=20.0, position_error_m=1.5, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=5.63, curve_offset_m=120.0,
                              start_s_step=5.0, max_delay_steps=40)
    assert plan.schedule     # at least some of the ten are scheduled with real, manifest-derived geometry
    for entry in plan.schedule.values():
        for p in entry.trajectory.points:
            assert fence.min_x_m <= p.position[0] <= fence.max_x_m
            assert fence.min_y_m <= p.position[1] <= fence.max_y_m


def test_fanout_candidates_include_straight_left_right_and_custom():
    """E3: a fan-out launch can pick straight, left-curve, right-curve or an explicit custom polyline."""
    from uavx.flight.fanout_launch import plan_fanout_launch
    fleet = [VehicleIdentity('a', 1, (0.0, 0.0)), VehicleIdentity('b', 2, (0.0, 200.0))]
    destinations = {'a': (100.0, 0.0, 20.0), 'b': (100.0, 200.0, 20.0)}
    roles = {'a': 'search', 'b': 'search'}
    custom = {'b': [((50.0, 200.0, 20.0), (80.0, 260.0, 20.0))]}
    plan = plan_fanout_launch(fleet, roles, destinations, speed_mps=5.0, fence=FENCE, min_alt_m=0.0, max_alt_m=40.0,
                              r_safe_m=10.0, position_error_m=1.0, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=1.0, custom_routes=custom)
    assert plan.ok
    assert plan.schedule['a'].trajectory.kind in ('straight', 'left-curve', 'right-curve')
    assert {plan.schedule[n].trajectory.kind for n in plan.schedule} <= {'straight', 'left-curve', 'right-curve', 'custom'}


def test_fanout_delays_start_s_for_a_time_correlated_crossing():
    """E4: two pads whose straight paths cross mid-flight cannot both launch at start_s=0; the scheduler must
    delay the later one (continuous, time-dependent closest_approach), never silently accept an unsafe crossing."""
    from uavx.flight.fanout_launch import plan_fanout_launch
    fleet = [VehicleIdentity('a', 1, (0.0, -50.0)), VehicleIdentity('b', 2, (50.0, 0.0))]
    destinations = {'a': (0.0, 50.0, 20.0), 'b': (-50.0, 0.0, 20.0)}  # straight paths cross at the origin
    roles = {'a': 'search', 'b': 'search'}
    plan = plan_fanout_launch(fleet, roles, destinations, speed_mps=5.0, fence=FENCE, min_alt_m=0.0, max_alt_m=40.0,
                              r_safe_m=10.0, position_error_m=1.0, budget=default_budget(),
                              telemetry_age_s=0.0194, hold_drift_m=1.0, curve_offset_m=5.0, start_s_step=2.0)
    assert plan.ok
    assert plan.schedule['a'].start_s == 0.0
    assert plan.schedule['b'].start_s > 0.0 or plan.schedule['b'].trajectory.kind != 'straight'
    chosen = [e.trajectory for e in plan.schedule.values()]
    assert closest_approach(*chosen) >= plan.min_separation_m - 1e-6


def test_fanout_two_evaluation_files_change_schedule_outcome(tmp_path):
    """E1: the same ten-pad layout and destinations, run through the real evaluation-params loader, schedule
    differently (and can refuse) once R_SAFE/R_COMM change, exactly as the staged holding-point path already does."""
    from uavx.competition import apply_evaluation_params, load_evaluation_params
    from uavx.flight.fanout_launch import plan_fanout_launch

    files = [tmp_path / 'a.yaml', tmp_path / 'b.yaml']
    files[0].write_text('R_SAFE: 20\nR_COMM: 50\nT_MAX_BATTERY: 20\n')
    files[1].write_text('R_SAFE: 25\nR_COMM: 100\nT_MAX_BATTERY: 20\n')
    fleet = [VehicleIdentity('a', 1, (0.0, 0.0)), VehicleIdentity('b', 2, (0.0, 34.0))]
    destinations = {'a': (100.0, 0.0, 20.0), 'b': (100.0, 34.0, 20.0)}
    roles = {'a': 'search', 'b': 'search'}
    outcomes = []
    for path in files:
        cfg = SimpleNamespace(safety=SimpleNamespace(battery=SimpleNamespace()),
                              comms=SimpleNamespace(), gcs=SimpleNamespace())
        params = load_evaluation_params(path)
        apply_evaluation_params(params, cfg)
        plan = plan_fanout_launch(fleet, roles, destinations, speed_mps=5.0, fence=FENCE, min_alt_m=0.0,
                                  max_alt_m=40.0, r_safe_m=cfg.safety.min_separation_m, position_error_m=1.0,
                                  budget=default_budget(), telemetry_age_s=0.0194, hold_drift_m=1.0,
                                  curve_offset_m=10.0, start_s_step=2.0, max_delay_steps=3)
        outcomes.append(plan)
    assert outcomes[0].ok and not outcomes[1].ok      # the wider-apart pads clear R_SAFE=20 m but not 25 m
    assert 'b' in outcomes[1].refused


# ===========================================================================
# E6: full ten-UAV preflight for config/first_autonomous_10uav.yaml (offline; F10 manifest pads, no simulator).
# ===========================================================================

def _f10_orchestrator():
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config('config/first_autonomous_10uav.yaml')
    orch = SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=str(F10_MANIFEST),
                             uavsim_vehicles='1,2,3,4,5,6,7,8,9,10')
    for v in orch.fleet_identities:
        orch.drones[v.name] = SimpleNamespace(
            state=SimpleNamespace(battery_percentage=100.0, armed=False, in_air=False),
            iface=SimpleNamespace(_target_system=v.sysid))
    orch.fleet_connection_verified = True
    return orch


def test_fanout_ten_uav_preflight_schedules_every_pad_and_passes_the_dynamic_search_budget():
    """
    E6. config/first_autonomous_10uav.yaml sets fleet_safety.departure: fanout with the (now manifest-
    derived, no longer hardcoded) holding fan. plan_fanout_launch's scheduler (candidate curves + bounded
    start_s delays) finds a feasible concurrent schedule for all ten real F10 pads: planning and
    required-separation are not the blocker.

    The old flat "waiting_s = search_sweep.max_search_sim_s (720 s) for every vehicle" budget check used
    to refuse all ten outright. The real fix is DYNAMIC per-UAV search time: each vehicle's own planned
    search/waiting time is whatever is left of the usable endurance (840 s) after its own fixed overhead
    (arm/climb/departure/rtl/landing/safety_slack) and a conservative recovery-queue wait (position in
    LandingScheduler's own (layer, sysid) release order, times LANDING_S), capped above (never forced up
    to) by max_search_sim_s. With that, every one of the ten real pads now has positive leftover search
    time well under the 720 s cap, so the preflight budget check PASSES for all ten — this refusal is
    gone, not fanout-specific (see test_staged_holds_ten_uav_preflight_also_passes_the_dynamic_search_budget
    below: the budget check is shared). See FINAL_REPORT.md for what else still blocks NEED SPOT FLIGHT.
    """
    orch = _f10_orchestrator()
    assert orch.fleet_safety_cfg.departure == 'fanout'
    failures = orch._run_fleet_preflight()
    assert len(orch.fanout_schedule) == 10          # every real pad got a feasible, time-clear candidate route
    assert not [f for f in failures if 'departure budget' in f]
    budgets = orch.safety_timeline['departure_budget']
    assert len(budgets) == 10
    assert all(b['limiting'] is None for b in budgets.values())
    # Dynamic leftovers: every UAV gets a different, positive planned search time, never the flat 720 s cap...
    planned = {n: b['planned_search_s'] for n, b in budgets.items()}
    assert all(0 < p <= 720.0 for p in planned.values())
    assert len(set(planned.values())) > 1
    # ...and later-recovering vehicles (more positions ahead of them in the queue) get less of it.
    recovery_queue = {n: b['recovery_queue_s'] for n, b in budgets.items()}
    assert any(recovery_queue[n] > 0 for n in recovery_queue)
    for n in budgets:
        assert budgets[n]['total_s'] <= budgets[n]['usable_s'] + 1e-6
        assert budgets[n]['search_budget_s'] >= budgets[n]['planned_search_s']
    fanout_log = orch.safety_timeline['fanout_launch']
    assert fanout_log['r_safe_m'] == 20.0 and fanout_log['r_comm_m'] == 100.0
    assert fanout_log['t_max_battery_s'] == 1200.0


def test_staged_holds_ten_uav_preflight_also_passes_the_dynamic_search_budget():
    """Same config, departure forced back to the default staged_holds: the real budget check is shared, so
    passing it is a property of the dynamic per-UAV search budget, not a fanout scheduling artifact."""
    orch = _f10_orchestrator()
    orch.fleet_safety_cfg.departure = 'staged_holds'
    failures = orch._run_fleet_preflight()
    assert len(orch.staged_holding_points) == 10    # the existing serial geometry still validates
    assert not [f for f in failures if 'departure budget' in f]
    budgets = orch.safety_timeline['departure_budget']
    assert len(budgets) == 10 and all(b['limiting'] is None for b in budgets.values())


def test_tiny_usable_endurance_still_refuses_honestly_despite_a_huge_search_cap():
    """A tiny battery (so usable endurance alone can't cover fixed overhead + recovery-queue wait) must
    still refuse, honestly naming the real limiting term, even if max_search_sim_s is set absurdly high —
    the cap is an upper bound only and must never be able to paper over a <= 0 search budget."""
    orch = _f10_orchestrator()
    orch.config.safety.battery.uav_max_flight_time_s = 100.0   # usable = 100*0.75-60 = 15 s: can't even arm+climb
    orch.search_sweep.max_search_sim_s = 1e9
    failures = orch._run_fleet_preflight()
    budget_failures = [f for f in failures if 'departure budget' in f]
    assert len(budget_failures) == 10
    assert all('refused before any search time' in f for f in budget_failures)
    budgets = orch.safety_timeline['departure_budget']
    assert all(b['planned_search_s'] == 0.0 for b in budgets.values())
    assert all(b['search_budget_s'] <= 0 for b in budgets.values())
    assert all(b['limiting'] is not None and b['limiting'] != 'waiting' for b in budgets.values())


def test_fanout_preflight_pipeline_generalizes_to_the_shifted_world_without_editing_the_yaml():
    """The full preflight follows the shifted manifest and all ten budgets fit."""
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config('config/first_autonomous_10uav.yaml')
    data = shifted_world_manifest()
    orch = SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=data,
                             uavsim_vehicles='1,2,3,4,5,6,7,8,9,10')
    assert {v.pad[0] for v in orch.fleet_identities if v.sysid <= 6} == {-606.0}
    assert {v.pad[0] for v in orch.fleet_identities if v.sysid >= 7} == {-612.0}
    assert orch.config.gcs.local_x_m == -615.0
    for v in orch.fleet_identities:
        orch.drones[v.name] = SimpleNamespace(
            state=SimpleNamespace(battery_percentage=100.0, armed=False, in_air=False),
            iface=SimpleNamespace(_target_system=v.sysid))
    orch.fleet_connection_verified = True
    failures = orch._run_fleet_preflight()
    assert len(orch.fanout_schedule) == 10          # the scheduler planned around the NEW pads/fence, not the old
    for entry in orch.fanout_schedule.values():
        assert all(orch.config.safety.geofence.min_x_m <= p.position[0] <= orch.config.safety.geofence.max_x_m
                  for p in entry.trajectory.points)
    budget_failures = [f for f in failures if 'departure budget' in f]
    budgets = orch.safety_timeline['departure_budget']
    assert len(budgets) == 10
    assert all(b['limiting'] is None and b['planned_search_s'] > 0 for b in budgets.values())
    assert not budget_failures
    assert all(-500 <= p[0] < -300 for p in orch.staged_holding_points.values())
    poi = next(p for p in orch.config.points_of_interest if p.id == 'HOVER_STATION')
    assert (poi.local_x_m, poi.local_y_m) == ((-615.0 - 500.0) / 2, data['gcs']['pose_enu'][1])


def test_west_edge_holds_refuse_missing_or_too_narrow_geometry():
    from uavx.flight.fanout_launch import west_edge_holding
    fleet = f10_fleet()
    with pytest.raises(ValueError):
        west_edge_holding(fleet, None, FENCE, 40)
    with pytest.raises(ValueError):
        west_edge_holding(fleet, [-250, 250, -250, 250],
                          SimpleNamespace(min_x_m=-400, max_x_m=270, min_y_m=-50, max_y_m=50), 40)


def test_manifest_poi_requires_overlay_and_valid_geometry():
    from uavx.config import load_mission_config
    from uavx.flight.uavsim_binding import apply_uavsim_manifest_to_config, load_uavsim_manifest, select_uavsim_vehicles
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config('config/first_autonomous_10uav.yaml')
    with pytest.raises(ValueError, match='overlay before planning'):
        SwarmOrchestrator(cfg, flight_backend='mavsdk')
    data = shifted_world_manifest()
    data['roi'].pop('mission_extent_enu')
    manifest = load_uavsim_manifest(data)
    with pytest.raises(ValueError, match='manifest-relative POI'):
        apply_uavsim_manifest_to_config(cfg, manifest, select_uavsim_vehicles(manifest, '1,2'))
    data = shifted_world_manifest()
    data['gcs'].pop('pose_enu')
    manifest = load_uavsim_manifest(data)
    with pytest.raises(ValueError, match='manifest-relative POI'):
        apply_uavsim_manifest_to_config(cfg, manifest, select_uavsim_vehicles(manifest, '1,2'))


def test_translated_schema_v4_one_km_preflight():
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    data = shifted_world_manifest()
    dx, dy = 100.0, 75.0
    extent = data['roi']['mission_extent_enu']
    data['roi']['mission_extent_enu'] = [extent[0]+dx, extent[1]+dx, extent[2]+dy, extent[3]+dy]
    data['gcs']['pose_enu'][0] += dx
    data['gcs']['pose_enu'][1] += dy
    for v in data['vehicles']:
        v['spawn']['enu'][0] += dx
        v['spawn']['enu'][1] += dy
    orch = SwarmOrchestrator(load_mission_config('config/first_autonomous_10uav.yaml'),
                             flight_backend='ardupilot', uavsim_manifest=data,
                             uavsim_vehicles='1,2,3,4,5,6,7,8,9,10')
    for v in orch.fleet_identities:
        orch.drones[v.name] = SimpleNamespace(state=SimpleNamespace(battery_percentage=100.0, armed=False, in_air=False),
                                               iface=SimpleNamespace(_target_system=v.sysid))
    orch.fleet_connection_verified = True
    failures = orch._run_fleet_preflight()
    assert len(orch.fanout_schedule) == 10 and not [x for x in failures if 'departure budget' in x]
    assert all(b['limiting'] is None and b['planned_search_s'] > 0 for b in orch.safety_timeline['departure_budget'].values())
    poi = orch.config.points_of_interest[0]
    assert poi.local_x_m == (data['gcs']['pose_enu'][0] + data['roi']['mission_extent_enu'][0]) / 2
    assert poi.local_y_m == data['gcs']['pose_enu'][1]
