"""
P1.8 acceptance mapping: "Correct persistence, safe energy state and late POI result delivered."

Existing coverage in test_phase2h_4_campaign.py already proves two of the three clauses directly:
  - safe energy state (never flies past its charge, grounded once exhausted):
      test_without_recharge_four_vehicles_run_out_and_that_is_reported, test_isolated_vehicle_never_flies_again,
      test_defaults_follow_the_confirmed_rules (usable_per_charge_s bakes in the reserve/landing margin)
  - no early termination while POIs can still spawn (t < last_poi_spawn_s):
      test_all_markers_before_spawning_ends_is_not_complete

What was missing (ported from dev/p1-7-8@9a4af29, test-only, adapted to this branch's mission_campaign.py API):
  1. "Correct persistence" was only tested one-way: test_campaign_record_is_written proves a record is *written*,
     but nothing ever called mission_campaign.resume_campaign() to prove a campaign can actually be *rebuilt* from
     that record after a restart (the real meaning of "persistence" for a multi-wave campaign) -- including the
     refusal path for an unsafe prior record.
  2. No test proved a POI that only becomes deliverable *after* t=1800s (a "late POI") is still captured and that
     the campaign holds off declaring COMPLETE until that delivery happens, rather than completing at the 1800s
     mark itself.
This file adds both, reusing the fixtures already used by test_phase2h_4_campaign.py.
"""
import asyncio
import json

import pytest

from uavx.mission_campaign import CampaignConfig, CampaignResumeError, MissionCampaign, WaveResult, resume_campaign

SAFE = "CONFIRMED_LANDED_DISARMED"
FLEET4 = [(f"v{i}", i + 1) for i in range(4)]


def fake_runner(script):
    seen = []

    async def run_wave(req):
        seen.append(req)
        delivered, end, recovery, term, outcomes = script[req.index]
        return WaveResult(term, recovery, list(delivered), list(delivered), end, {}, dict(outcomes))
    return run_wave, seen


def run(c):
    return asyncio.run(c.run())


# ------------------------------------------------------------------------------------------- persistence / resume
def test_resume_after_restart_continues_with_known_delivered_markers(tmp_path):
    record_path = tmp_path / "campaign_record.json"
    run_wave1, _ = fake_runner([([0, 1, 2], 900.0, SAFE, "OPERATOR_SIGINT", {})])
    rec1 = run(MissionCampaign(CampaignConfig(), FLEET4, run_wave1, record_path=record_path))
    assert rec1["verdict"] == "STOPPED" and json.loads(record_path.read_text())["delivered_marker_ids"] == [0, 1, 2]

    # the resumed campaign continues wave numbering at index 1 (one wave already recorded), so script[0] is unused
    run_wave2, seen2 = fake_runner([None, (list(range(3, 10)), 1800.0, SAFE, "SEARCH_COMPLETE", {})])
    resumed = resume_campaign(record_path, CampaignConfig(), FLEET4, run_wave2)
    assert resumed.state.delivered == [0, 1, 2] and resumed.state.sim_now_s == 900.0

    rec2 = run(resumed)
    assert seen2[0].known_reported_marker_ids == [0, 1, 2]           # restart does not forget prior waves
    assert seen2[0].index == 1
    assert rec2["verdict"] == "COMPLETE" and rec2["missing_marker_ids"] == []


def test_resume_refuses_a_record_that_ended_unsafe(tmp_path):
    record_path = tmp_path / "campaign_record.json"
    run_wave, _ = fake_runner([([0], 900.0, "BLOCKED", "RECOVERY_UNCONFIRMED", {})])
    run(MissionCampaign(CampaignConfig(), FLEET4, run_wave, record_path=record_path))
    with pytest.raises(CampaignResumeError):
        resume_campaign(record_path, CampaignConfig(), FLEET4, fake_runner([])[0])


# ------------------------------------------------------------------------------------------- late POI, no early stop
def test_late_poi_near_1800s_is_delivered_and_campaign_waits_for_it():
    # marker 9 is the "late POI": it is still missing when wave 0 ends well before 1800s, and is only delivered
    # by a wave that runs past the 1800s spawn cutoff. The campaign must keep flying waves until it is captured,
    # not stop (early or at exactly 1800s) while it is still missing.
    cfg = CampaignConfig.from_dict({"recharge_full_s": 600})
    run_wave, seen = fake_runner([
        (list(range(9)), 900.0, SAFE, "SEARCH_COMPLETE", {}),          # 0..8 delivered well before 1800s
        ([], 1700.0, SAFE, "SEARCH_COMPLETE", {}),                     # marker 9 not yet spawned/reachable
        ([9], 2100.0, SAFE, "SEARCH_COMPLETE", {}),                    # delivered only after the 1800s cutoff
    ])
    rec = run(MissionCampaign(cfg, FLEET4, run_wave))
    assert len(seen) == 3                                             # did not stop early at wave 1 (sim_now < 1800)
    assert rec["verdict"] == "COMPLETE" and rec["missing_marker_ids"] == []
    assert rec["waves"][-1]["sim_end_s"] >= cfg.last_poi_spawn_s       # the delivering wave actually ran past 1800s
