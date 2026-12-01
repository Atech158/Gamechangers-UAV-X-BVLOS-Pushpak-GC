"""
Phase 2H-4: multi-wave mission campaign, cross-wave duplicate suppression, summary adapter. Pure logic and real
perception fixtures; no simulator.

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Ledger: reports/DEFERRED_TESTS.md DT-130..DT-136.

Hand-derived constants: usable per charge = 1200 x 0.75 - 60 = 840 s; min sortie 300 s. Wave 0 has no known start
time, so its vehicles are charged a full 840 s; later waves are charged min(sim span, 840).
"""
import asyncio

import pytest

from uavx.mission_campaign import (CampaignConfig, MissionCampaign, WaveRequest, WaveResult, choose_wave, evaluate,
                                   wave_result_from_summary)
from uavx.tests.test_phase2e_camera_pipeline import fly_over, make_pipeline, pose_at  # real ArUco rendering + detector

SAFE = "CONFIRMED_LANDED_DISARMED"
FLEET4 = [(f"v{i}", i + 1) for i in range(4)]


def fake_runner(script):
    """script: list of (delivered, sim_end, recovery, termination, outcomes) per wave; records the requests."""
    seen = []

    async def run_wave(req: WaveRequest) -> WaveResult:
        seen.append(req)
        delivered, end, recovery, term, outcomes = script[req.index]
        return WaveResult(term, recovery, list(delivered), list(delivered), end, {}, dict(outcomes))
    return run_wave, seen


def run(c):
    return asyncio.run(c.run())


async def no_sleep(_s):
    return None


# ------------------------------------------------------------------------------------------- configuration
@pytest.mark.parametrize("bad", [{"nonsense": 1}, {"marker_ids": [1, 1]}, {"marker_ids": []}, {"max_waves": 0},
                                 {"max_campaign_sim_s": 1000}, {"reserve_fraction": 1.0}, {"endurance_s": 300},
                                 {"wait_poll_wall_s": 0}, {"wait_poll_wall_s": float("nan")}])
def test_bad_campaign_settings_are_refused(bad):
    with pytest.raises(ValueError):
        CampaignConfig.from_dict(bad)


def test_defaults_follow_the_confirmed_rules():
    c = CampaignConfig()
    assert c.last_poi_spawn_s == 1800.0 and c.marker_ids == tuple(range(10))
    assert c.usable_per_charge_s == 840.0 and c.recharge_enabled


# ------------------------------------------------------------------------------------------- campaign behaviour
def test_instant_recharge_allows_a_later_wave_to_reuse_vehicles():
    cfg = CampaignConfig.from_dict({"turnaround_s": 0, "recharge_full_s": 0})
    run_wave, seen = fake_runner([([0, 1, 2], 900.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([3, 4, 5, 6, 7], 1800.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([8, 9], 2700.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, FLEET4, run_wave))
    assert [r.vehicles for r in seen] == [["v0", "v1"], ["v2", "v3"], ["v0", "v1"]]
    assert rec["verdict"] == "COMPLETE"


def test_instant_recharge_requires_confirmed_landing():
    from uavx.mission_campaign import CampaignState, CampaignVehicle, WaveRequest, WaveResult, apply_wave
    cfg = CampaignConfig.from_dict({"turnaround_s": 0, "recharge_full_s": 0, "wave_size": 1})
    state = CampaignState({"v": CampaignVehicle("v", 1)})
    request = WaveRequest(0, ["v"], [], 0)
    state.in_flight = ["v"]
    assert choose_wave(cfg, state) == []
    result = WaveResult("SEARCH_COMPLETE", SAFE, [], [], 100, {"v": 80})
    state.in_flight = []
    apply_wave(cfg, state, request, result)
    assert state.vehicles["v"].ready_at_sim_s == 100
    assert choose_wave(cfg, state) == ["v"]
    assert state.vehicles["v"].flown_since_charge_s == 0


def test_with_realistic_recharge_the_first_wave_flies_again_and_the_campaign_completes():
    # recharge 600 + turnaround 120: v0, v1 ready at 900 + 720 = 1620 <= 1800 -> wave 2 = v0, v1 (v2, v3 ready 2520)
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    run_wave, seen = fake_runner([([0, 1, 2], 900.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([3, 4, 5, 6, 7], 1800.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([8, 9], 2700.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, FLEET4, run_wave))
    assert [r.vehicles for r in seen] == [["v0", "v1"], ["v2", "v3"], ["v0", "v1"]]
    assert seen[2].known_reported_marker_ids == [0, 1, 2, 3, 4, 5, 6, 7]
    assert rec["verdict"] == "COMPLETE" and rec["missing_marker_ids"] == []


def test_all_markers_before_spawning_ends_is_not_complete():
    # every marker delivered by 1500 s, but spawning only ends at 1800 s -> one more wave is flown
    run_wave, seen = fake_runner([(list(range(10)), 1500.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([], 2400.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(CampaignConfig(), FLEET4, run_wave))
    assert len(seen) == 2 and rec["verdict"] == "COMPLETE"


def test_unconfirmed_recovery_stops_every_further_launch():
    run_wave, seen = fake_runner([([0], 900.0, "BLOCKED", "RECOVERY_UNCONFIRMED", {})])
    rec = run(MissionCampaign(CampaignConfig(), FLEET4, run_wave))
    assert len(seen) == 1 and rec["verdict"] == "STOPPED_UNSAFE"


def test_missing_recovery_status_is_treated_as_unsafe():
    run_wave, seen = fake_runner([([0], 900.0, None, "SEARCH_COMPLETE", {})])
    assert run(MissionCampaign(CampaignConfig(), FLEET4, run_wave))["verdict"] == "STOPPED_UNSAFE"


def test_a_wave_that_raises_stops_the_campaign():
    async def boom(req):
        raise RuntimeError("connect failed")
    rec = run(MissionCampaign(CampaignConfig(), FLEET4, boom))
    assert rec["verdict"] == "STOPPED_UNSAFE" and "connect failed" in rec["detail"]


def test_operator_stop_ends_the_campaign_after_a_safe_recovery():
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "OPERATOR_SIGINT", {})])
    rec = run(MissionCampaign(CampaignConfig(), FLEET4, run_wave))
    assert len(seen) == 1 and rec["verdict"] == "STOPPED"


def test_max_waves_is_a_budget_not_a_success():
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(CampaignConfig.from_dict({"max_waves": 1}), FLEET4, run_wave))
    assert len(seen) == 1 and rec["verdict"] == "BUDGET_EXHAUSTED"


def test_isolated_vehicle_never_flies_again():
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600, "wave_size": 1})
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {"v0": "ISOLATED"}),
                                  ([1], 1800.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([], 2700.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([], 3600.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, [("v0", 1), ("v1", 2)], run_wave))
    assert all("v0" not in r.vehicles for r in seen[1:])
    assert rec["vehicles"]["v0"]["retired"].startswith("wave 0")


def test_waits_for_recharge_on_the_sim_clock_then_flies():
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    times = iter([1000.0, 1700.0])

    async def sim_now():
        return next(times)
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {}),
                                  ([1], 2600.0, SAFE, "OPERATOR_SIGINT", {})])
    rec = run(MissionCampaign(cfg, [("v0", 1), ("v1", 2)], run_wave, sim_now=sim_now, sleep=no_sleep))
    assert len(seen) == 2 and seen[1].sim_now_s == 1700.0 and rec["verdict"] == "STOPPED"


def test_without_a_sim_clock_a_needed_wait_is_reported_as_exhaustion():
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, [("v0", 1), ("v1", 2)], run_wave))
    assert len(seen) == 1 and rec["verdict"] == "FLEET_EXHAUSTED"
    assert "no simulation clock supplied" in rec["detail"]


@pytest.mark.parametrize("sample", [float("inf"), float("nan"), "bad"])
def test_invalid_clock_cannot_authorize_another_wave(sample):
    async def sim_now():
        return sample
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, [("v0", 1), ("v1", 2)], run_wave, sim_now=sim_now, sleep=no_sleep))
    assert len(seen) == 1 and rec["verdict"] == "FLEET_EXHAUSTED"
    assert rec["sim_now_s"] == 900.0


def test_missing_clock_samples_stop_wait_without_inventing_time():
    calls = []
    async def sim_now():
        calls.append(1)
        return None
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    run_wave, seen = fake_runner([([0], 900.0, SAFE, "SEARCH_COMPLETE", {})])
    rec = run(MissionCampaign(cfg, [("v0", 1), ("v1", 2)], run_wave, sim_now=sim_now, sleep=no_sleep))
    assert len(seen) == 1 and rec["verdict"] == "FLEET_EXHAUSTED"
    assert rec["sim_now_s"] == 900.0 and len(calls) == 25


def test_choose_wave_prefers_energy_then_fewest_sorties_then_sysid():
    from uavx.mission_campaign import CampaignState, CampaignVehicle
    st = CampaignState({"a": CampaignVehicle("a", 3, flown_since_charge_s=100.0),
                        "b": CampaignVehicle("b", 2), "c": CampaignVehicle("c", 1)})
    assert choose_wave(CampaignConfig(), st) == ["c", "b"]
    assert evaluate(CampaignConfig(), st)[0] == "CONTINUE"


def test_campaign_record_is_written(tmp_path):
    run_wave, _ = fake_runner([([0], 900.0, SAFE, "OPERATOR_SIGINT", {})])
    p = tmp_path / "campaign_record.json"
    run(MissionCampaign(CampaignConfig(), FLEET4, run_wave, record_path=p))
    import json
    assert json.loads(p.read_text())["verdict"] == "STOPPED"


def test_duplicate_fleet_entries_are_refused():
    with pytest.raises(ValueError):
        MissionCampaign(CampaignConfig(), [("v0", 1), ("v0", 2)], fake_runner([])[0])


# ------------------------------------------------------------------------------------------- summary adapter
def test_summary_adapter_counts_only_gcs_held_markers_and_takes_the_latest_clock():
    summary = {"termination_reason": "SEARCH_COMPLETE",
               "fleet_diagnostics": {"safety_timeline": {"recovery_status": SAFE},
                                     "autopilot_time_boot_end_s": {"v0": 950.0, "v1": 948.0},
                                     "vehicles": {"v0": {"outcome": "ACTIVE"}, "v1": {"outcome": "ISOLATED"}}},
               "detection_to_gcs": {"clock_now_s": 960.0, "targets": {"targets": [
                   {"marker_id": 1, "reporting_state": "GCS_CONFIRMED"}, {"marker_id": 2, "reporting_state": "LATE"},
                   {"marker_id": 3, "reporting_state": "REPORT_SENT"}, {"marker_id": 4, "reporting_state": "DETECTED"}]}}}
    r = wave_result_from_summary(summary, ["v0", "v1"])
    assert r.delivered_marker_ids == [1, 2] and r.detected_marker_ids == [1, 2, 3, 4]
    assert r.sim_end_s == 960.0 and r.recovery_status == SAFE and r.vehicle_outcomes == {"v1": "ISOLATED"}


def test_summary_adapter_without_recovery_or_clock_is_conservative():
    r = wave_result_from_summary({"termination_reason": "X", "fleet_diagnostics": None}, ["v0"])
    assert r.recovery_status is None and r.sim_end_s is None and r.delivered_marker_ids == []


# ------------------------------------------------------------------------------------------- cross-wave duplicates
def test_a_marker_already_delivered_is_not_detected_again_but_a_new_one_is():
    from uavx.perception.camera_pipeline import CameraPipeline
    base, poses, clock = make_pipeline()
    pipeline = CameraPipeline(base.detector, poses, clock, confirm_frames=2, known_reported_marker_ids=[2])
    results = fly_over(pipeline, poses, clock, pose_at(), [(2, -295.0, 12.0), (5, -305.0, 4.0)], frames=4)
    detected = [d.marker_id for r in results for d in r.detections]
    assert detected == [5]
    assert pipeline.suppressed_known_sightings >= 1 and pipeline.stats()["known_reported_marker_ids"] == [2]


# ------------------------------------------------------------------------------------------- clarifications (DT-136)
def test_clarification_findings_flag_a_stale_50m_file_only():
    from uavx.competition import EvaluationParams, clarification_findings
    assert len(clarification_findings(EvaluationParams(20.0, 50.0, 1200.0))) == 1
    assert clarification_findings(EvaluationParams(20.0, 100.0, 1200.0)) == []


# ------------------------------------------------------------------------------------------- real orchestrator (DT-135)
from uavx.tests.test_phase2f_1c0_safety import safe  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: E402,F401  (fixtures)


def test_two_waves_through_the_real_orchestrator_carry_delivered_markers(safe, tmp_path):
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2h_1b_relay_mission import fast
    built = []

    async def run_wave(req):
        cfg = load_mission_config("config/uavsim_2uav_campaign.yaml")
        cfg.logging.output_dir = str(tmp_path / f"metrics_{req.index}")
        fast()(cfg)
        cfg.flight_backend.uavsim_vehicles = ",".join(req.vehicles)
        orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True,
                                 custom_log_dir=str(tmp_path / f"wave_{req.index}"),
                                 uavsim_manifest=fleet_manifest(n=4),
                                 known_reported_marker_ids=req.known_reported_marker_ids)
        built.append(orch)
        summary = await orch.run(max_duration_s=600.0)
        res = wave_result_from_summary(summary, req.vehicles)
        if req.index == 0:
            res.delivered_marker_ids = [3]          # no camera in mocked runs: inject one delivered marker
        return res

    fleet = [(f"ardupilot_iris_gimbal_{i}", i + 1) for i in range(4)]
    rec = run(MissionCampaign(CampaignConfig.from_dict({"max_waves": 2}), fleet, run_wave))
    assert len(built) == 2 and built[1].known_reported_marker_ids == [3]
    names = [n for n, _ in fleet]
    assert [w["vehicles"] for w in rec["waves"]] == [names[:2], names[2:]]    # wave 0 spends v0, v1 -> wave 1 v2, v3
    assert all(w["recovery"] == SAFE for w in rec["waves"]) and rec["verdict"] == "BUDGET_EXHAUSTED"
    for orch in built:
        assert orch.safety_timeline["recovery_status"] == SAFE
        diag = orch._fleet_diagnostics()
        assert set(diag["autopilot_time_boot_end_s"]) == {v.name for v in orch.uavsim_vehicles}
