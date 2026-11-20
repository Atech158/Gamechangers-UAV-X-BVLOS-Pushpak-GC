"""
Phase 2F-1s: SINGLE-UAV flight on the hardened fleet path (explicit selection of one vehicle). MOCKED ONLY.

The real SwarmOrchestrator flies the real config/uavsim_1uav_short_hop.yaml against fake backends: takeoff to the
approved 20 m layer, hold, ONE 40 m leg, dwell, return-to-spawn, landing, strict confirmation. These tests show the
control logic only; they are not a validation on a simulated or real aircraft.
"""
import asyncio
import json
import os
import time
from dataclasses import asdict

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.fleet_safety import ShortHop
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import (SafeFake, all_called, assert_recovered_and_confirmed, at_phase,  # noqa: F401
                                                expire_deadline, fast, safe)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401  (fixtures)

SOLO_YAML = "config/uavsim_1uav_short_hop.yaml"
V0 = "ardupilot_iris_gimbal_0"


def solo_orch(tmp_path, mutate_cfg=None, manifest_n=1, **kw):
    cfg = load_mission_config(SOLO_YAML)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if mutate_cfg:
        mutate_cfg(cfg)
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=manifest_n), **kw)


def run(orch):
    return asyncio.run(orch.run(max_duration_s=600.0))


def test_solo_yaml_is_the_approved_two_uav_config_with_only_selection_and_name_changed():
    one = [l for l in open(SOLO_YAML).read().splitlines() if not l.startswith("#")]
    two = [l for l in open("config/uavsim_2uav_short_hop.yaml").read().splitlines() if not l.startswith("#")]
    diff = [(a, b) for a, b in zip(one, two) if a != b]
    assert len(one) == len(two) and len(diff) == 2
    assert {d[0].split(":")[0].strip() for d in diff} == {"name", "uavsim_vehicles"}


def test_explicit_fleet_of_one_uses_the_hardened_path(safe, tmp_path):
    orch = solo_orch(tmp_path, fast())
    assert [u.id for u in orch.config.fleet] == [V0]
    assert orch.altitude_plan is not None and orch.altitude_plan.altitudes == {V0: 20.0}    # approved base layer
    assert isinstance(orch.short_hop, ShortHop) and orch.short_hop.leg_east_m == 40.0
    assert orch._fleet_diagnostics() is not None
    assert orch.safety_timeline["deadline_source"].startswith("PROCESS_START+720")


def test_no_selection_keeps_the_legacy_single_uav_path(safe, tmp_path):
    orch = solo_orch(tmp_path, uavsim_vehicles="")
    assert orch.altitude_plan is None and orch.short_hop is None and orch._fleet_diagnostics() is None


def test_complete_single_uav_mission_takeoff_hover_one_waypoint_return_land_confirm(safe, tmp_path):
    orch = solo_orch(tmp_path, fast())
    summary = run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    (f,) = safe.instances                                            # exactly one vehicle connected and commanded
    assert int(f.vehicle.sysid) == 1 and f.uav_id == V0
    assert calls_of(f, "takeoff") == [("takeoff", 20.0)]
    (goto,) = calls_of(f, "goto_location")                           # exactly one waypoint
    x, y = gps_to_local_xy(goto[1], goto[2])
    assert (round(x, 3), round(y, 3), goto[3]) == (-316.0, -15.0, 20.0)   # own pad + 40 m east, own layer
    assert calls_of(f, "return_to_spawn") == [("return_to_spawn",)]
    assert not f.state.armed and f.state.relative_altitude_m <= 0.5
    diag = summary.fleet_diagnostics
    assert diag["short_hop"]["phase"] == "DONE" and diag["short_hop"]["legs"][V0]["outcome"] == "ARRIVED"
    assert diag["recovery"][V0]["state"] == "LANDED"
    tl = diag["safety_timeline"]
    assert tl["recovery_status"] == "CONFIRMED_LANDED_DISARMED" and tl["airborne_after_recovery"] == []
    assert tl["recovery_supervisor"]["status"] == "COMPLETED"
    json.dumps(asdict(summary), default=str)


def test_second_manifest_vehicle_is_never_connected_or_commanded(safe, tmp_path):
    orch = solo_orch(tmp_path, fast(), manifest_n=2)                 # a 2-vehicle manifest, fleet of one
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    assert [f.uav_id for f in safe.instances] == [V0]
    assert [p.name for p in orch.parked_identities] == ["ardupilot_iris_gimbal_1"]   # protected, never commanded


def test_command_ledger_has_only_own_sysid_and_no_unexpected_command_kinds(safe, tmp_path):
    orch = solo_orch(tmp_path, fast())
    run(orch)
    (f,) = safe.instances
    kinds = {c[0] for c in f.calls}
    assert not kinds & {"land", "arm", "set_mode", "goto_local"}, kinds
    ledger = orch.safety_timeline["commands"]
    assert ledger and all(e["uav"] == V0 for e in ledger)          # every gated command went to vehicle 1 only


def test_deadline_expired_before_takeoff_never_arms(safe, tmp_path):
    orch = solo_orch(tmp_path, fast(), deadline_epoch_s=time.time() - 5)
    run(orch)
    (f,) = safe.instances
    assert orch._termination_reason == "WALL_CLOCK_DEADLINE"
    assert not calls_of(f, "takeoff") and not calls_of(f, "goto_location")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


@pytest.mark.parametrize("phase", ["HOLD", "LEG", "DWELL"])
def test_deadline_in_flight_stops_progression_and_recovers(safe, tmp_path, phase):
    if phase == "LEG":
        HopFake.frozen_sysids = {1}
    orch = solo_orch(tmp_path, fast())
    fired = at_phase(orch, phase, expire_deadline, all_called("goto_location") if phase == "LEG" else None)
    run(orch)
    assert fired and orch._termination_reason == "WALL_CLOCK_DEADLINE"
    assert orch.safety_timeline["deadline_activated"]["phase"] == phase
    assert_recovered_and_confirmed(orch, safe, both=False)
    (f,) = safe.instances
    assert len(calls_of(f, "goto_location")) <= 1                   # no new waypoint after the stop
    assert calls_of(f, "return_to_spawn") == [("return_to_spawn",)]


def test_leg_timeout_holds_and_still_recovers(safe, tmp_path):
    HopFake.frozen_sysids = {1}
    def mutate(c):
        fast()(c)
        c.flight_backend.short_hop.update(leg_timeout_wall_s=0.3)
    orch = solo_orch(tmp_path, mutate)
    run(orch)
    (f,) = safe.instances
    assert orch.short_hop_result["legs"][V0]["outcome"] == "LEG_TIMEOUT"
    assert "hold" in f.names() and calls_of(f, "return_to_spawn")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_hung_recovery_is_never_a_success(safe, tmp_path):
    SafeFake.rts_hang = {1}
    orch = solo_orch(tmp_path, fast(extra_safety={"recovery_timeout_wall_s": 0.5}))
    orch.recovery_stall_wall_s = 0.5
    run(orch)
    tl = orch.safety_timeline
    assert tl["recovery_status"] != "CONFIRMED_LANDED_DISARMED"
    assert orch._termination_reason in ("RECOVERY_UNCONFIRMED", "RECOVERY_OPERATOR_INTERVENTION")


def test_liveness_record_is_written_for_a_fleet_of_one(safe, tmp_path):
    orch = solo_orch(tmp_path, fast())
    run(orch)
    rec = json.load(open(os.path.join(str(tmp_path / "run"), "mission_liveness.json")))
    assert rec["final"] is True and set(rec["vehicles"]) == {V0} and rec["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
