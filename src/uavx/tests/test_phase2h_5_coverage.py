"""
Phase 2H-5: persistent coverage across mission waves. Pure logic, mocked orchestrator, real-perception e2e.

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Ledger: reports/DEFERRED_TESTS.md DT-140..DT-149.

Hand-derived geometry (area x[-250, -130] y[-100, 100], layer 20 m, pad (-356, -15)):
  lane spacing 37.4 m -> 4 lanes at x = -235, -205, -175, -145; imaged half-width = 46.73 / 2 = 23.4 m.
  25 m grid: column centres -237.5, -212.5, -187.5, -162.5, -137.5 (i = 0..4); rows j = 0..7, centres -87.5..87.5.
  lane -235 -> i0, i1; -205 -> i1, i2; -175 -> i2, i3; -145 -> i3, i4 (centre within 23.4 m).
  30 m grid (starvation test): centres -235, -205, -175, -145 exactly -> one column per lane, no overlap.
"""
import asyncio
import json
import math

import pytest

from uavx.coverage_history import CoverageHistory, CoverageHistoryError


from uavx.flight.search_sweep import SearchSweep, footprint_m
from uavx.mission_campaign import (CampaignConfig, CampaignResumeError, MissionCampaign, WaveRequest, WaveResult,
                                   resume_campaign)

AREA = (-250.0, -130.0, -100.0, 100.0)
PAD = (-356.0, -15.0)
HW20 = min(footprint_m(20.0)) / 2.0
SAFE = "CONFIRMED_LANDED_DISARMED"


def test_horizontal_segment_history_only_credits_observed_cells():
    h = CoverageHistory((0, 100, 0, 100), 10)
    assert h.credit_segment((0, 25), (100, 25), 6, 10) == 10
    assert h.segment_last_seen((100, 25), (0, 25), 6) == 10
    assert h.segment_last_seen((0, 75), (100, 75), 6) is None
    with pytest.raises(CoverageHistoryError):
        h.credit_segment((0, 0), (100, 100), 6, 20)


def run(c):
    return asyncio.run(c.run())


# ---------------------------------------------------------------------------------------------- history unit (DT-140)
def test_credit_only_moves_forward_and_stalest_cell_decides():
    h = CoverageHistory(AREA, 25.0)
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) is None            # never observed
    assert h.credit_lane(-235.0, -100.0, 100.0, HW20, 500.0) == 16           # 2 columns x 8 rows
    h.credit_lane(-235.0, -100.0, 100.0, HW20, 400.0)                       # older: does not move time back
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) == 500.0
    h.credit_lane(-205.0, -100.0, 100.0, HW20, 100.0)                       # shares column i1 (500), owns i2 (100)
    assert h.lane_last_seen(-205.0, -100.0, 100.0, HW20) == 100.0           # i1 500, i2 100 -> stalest = 100
    assert h.credit_lane(-235.0, -100.0, 100.0, HW20, float("nan")) == 0 and h.rejected_lanes == 1


def test_unresolved_detection_makes_its_neighbourhood_top_priority_until_reobserved():
    h = CoverageHistory(AREA, 25.0)
    h.credit_lane(-235.0, -100.0, 100.0, HW20, 500.0)
    h.mark_unresolved((-237.0, 0.0), 600.0)
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) is None             # flagged -> treated as never seen
    h.credit_lane(-235.0, -100.0, 100.0, HW20, 550.0)                       # observed BEFORE the flag: still flagged
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) is None
    h.credit_lane(-235.0, -100.0, 100.0, HW20, 700.0)                       # re-observed after the flag
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) == 700.0


def test_history_roundtrip_and_stats():
    h = CoverageHistory(AREA, 25.0)
    h.credit_lane(-175.0, -100.0, 100.0, HW20, 300.0)
    h.mark_unresolved((-140.0, 50.0), 310.0)
    h2 = CoverageHistory.from_dict(json.loads(json.dumps(h.to_dict())), expect_extent=AREA, now_upper_bound_s=400.0)
    assert h2.to_dict() == h.to_dict()
    st = h2.stats(1000.0)
    assert st["cells_observed"] == 16 and st["oldest_observation_age_s"] == 700.0 and st["cells_unresolved"] > 0


@pytest.mark.parametrize("mutate", [
    lambda d: d.update(schema_version=99),
    lambda d: d.update(extent=[0, 10, 0, 10]),                               # differs from the mission's area
    lambda d: d["last"].append([50, 0, 1.0]),                                # outside the grid
    lambda d: d["last"].append([0, 0, float("inf")]),                        # non-finite
    lambda d: d["last"].append([0, 0, 99999.0]),                             # in the future
    lambda d: d.pop("cell_m"),                                               # missing field
    lambda d: d.update(last="garbage"),
])
def test_corrupt_or_stale_history_is_rejected(mutate):
    h = CoverageHistory(AREA, 25.0)
    h.credit_lane(-175.0, -100.0, 100.0, HW20, 300.0)
    d = h.to_dict()
    mutate(d)
    with pytest.raises(CoverageHistoryError):
        CoverageHistory.from_dict(d, expect_extent=AREA, now_upper_bound_s=400.0)


# ---------------------------------------------------------------------------------------------- lane ordering (DT-141)
def test_no_history_gives_exactly_the_original_boustrophedon():
    s = SearchSweep()
    assert s.lanes(AREA, 20.0, PAD, lambda *a: None) == s.lanes(AREA, 20.0, PAD)


def test_lanes_are_flown_never_observed_first_then_oldest():
    h = CoverageHistory(AREA, 25.0)
    for x, t in ((-235.0, 500.0), (-205.0, 100.0), (-175.0, 300.0)):
        h.credit_lane(x, -100.0, 100.0, HW20, t)
    seen = lambda x, y0, y1, alt: h.lane_last_seen(x, y0, y1, min(footprint_m(alt)) / 2.0)
    wps = SearchSweep().lanes(AREA, 20.0, PAD, seen)
    # stalest: -145 (None), -205 (300: i2), -175 (300, later index), -235 (500); entries nearest the current position
    assert wps == [(-145.0, -100.0), (-145.0, 100.0), (-205.0, 100.0), (-205.0, -100.0),
                   (-175.0, -100.0), (-175.0, 100.0), (-235.0, 100.0), (-235.0, -100.0)]


def test_no_lane_starves_when_each_wave_flies_only_one_lane():
    h = CoverageHistory(AREA, 30.0)                                          # one grid column per lane
    seen = lambda x, y0, y1, alt: h.lane_last_seen(x, y0, y1, HW20)
    flown = []
    for wave in range(8):
        first = SearchSweep().lanes(AREA, 20.0, PAD, seen)[0][0]
        flown.append(first)
        h.credit_lane(first, -100.0, 100.0, HW20, 100.0 * (wave + 1))
    assert flown == [-235.0, -205.0, -175.0, -145.0] * 2                     # round robin: every lane revisited


# ---------------------------------------------------------------------------------------------- orchestrator (DT-142)
from uavx.tests.test_phase2f_1c0_safety import safe  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2g_1_search_sweep import fast, goto_xy, search_orch  # noqa: E402
from uavx.tests.test_phase2f_1b2_short_hop import calls_of  # noqa: E402


def test_orchestrator_flies_lanes_in_staleness_order_from_history(safe, tmp_path):
    h = CoverageHistory(AREA, 25.0)
    for x, t in ((-235.0, 500.0), (-205.0, 100.0), (-175.0, 300.0)):
        h.credit_lane(x, -100.0, 100.0, HW20, t)
    orch = search_orch(tmp_path, fast(), coverage_history=h.to_dict())
    asyncio.run(orch.run(max_duration_s=600.0))
    (f,) = safe.instances
    assert orch.search_result["lane_order"] == "STALENESS"
    assert [x for x, _, _ in goto_xy(f)][::2] == [-145.0, -205.0, -175.0, -235.0]
    assert orch.search_result["coverage_history_in"]["cells_observed"] > 0


def test_corrupt_history_rejects_the_plan_before_any_movement(safe, tmp_path):
    bad = CoverageHistory((0.0, 10.0, 0.0, 10.0), 5.0).to_dict()             # another area
    orch = search_orch(tmp_path, fast(), coverage_history=bad)
    asyncio.run(orch.run(max_duration_s=600.0))
    (f,) = safe.instances
    assert orch._termination_reason == "SEARCH_PLAN_REJECTED"
    assert any("coverage history rejected" in p for p in orch.search_result["plan_problems"])
    assert not calls_of(f, "goto_location")
    assert orch.safety_timeline["recovery_status"] == SAFE


def test_without_a_camera_pipeline_nothing_is_credited_as_observed(safe, tmp_path):
    orch = search_orch(tmp_path, fast())                                     # fast() disables the camera pipeline
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SEARCH_COMPLETE"                     # flown ...
    assert orch.search_result["coverage_credit"] == "NONE_NO_CAMERA_PIPELINE"
    assert orch.search_result["observed_lanes"] == []                        # ... but never credited


# ---------------------------------------------------------------------------------------------- real frames (DT-143)
from uavx.tests.test_phase2g_3_camera_e2e import kin, mission  # noqa: E402,F401  (fixture + helper)


def test_an_imaged_lane_is_credited_with_absolute_times(kin, tmp_path):
    orch, summary, bridge, rep = mission(tmp_path)
    lanes = orch.search_result["observed_lanes"]
    assert orch.search_result["coverage_credit"] == "CAMERA_IMAGING_RULE"
    assert len(lanes) >= 1 and lanes[0]["uav"] == "ardupilot_iris_gimbal_0"
    assert lanes[0]["t_start_abs"] is not None and lanes[0]["t_start_abs"] <= lanes[0]["t_end_abs"]
    assert summary.fleet_diagnostics["search"]["observed_lanes"] == lanes


def test_a_lane_flown_blind_is_never_credited(kin, tmp_path):
    orch, summary, bridge, rep = mission(tmp_path, stop_after_sim=100.0 + 15.0)
    assert orch.search_result["legs"]["ardupilot_iris_gimbal_0"]["lanes_not_imaged"] == [(0, 0)]
    assert orch.search_result["observed_lanes"] == []


# ---------------------------------------------------------------------------------------------- campaign (DT-144..149)
FLEET6 = [(f"v{i}", i + 1) for i in range(6)]


def lane(uav, x, t0, t1, alt=20.0):
    return {"uav": uav, "x": x, "y0": -100.0, "y1": 100.0, "alt": alt, "t_start_abs": t0, "t_end_abs": t1}


def scripted(script):
    """script[index] = dict(delivered, end, recovery, term, lanes, unresolved, raise_)."""
    seen = []

    async def run_wave(req):
        seen.append(req)
        w = script[req.index]
        if w.get("raise_"):
            raise w["raise_"]
        return WaveResult(w.get("term", "SEARCH_COMPLETE"), w.get("recovery", SAFE), list(w.get("delivered", [])),
                          list(w.get("delivered", [])), w["end"], {}, {}, observed_lanes=w.get("lanes", []),
                          unresolved=w.get("unresolved", []))
    return run_wave, seen


def test_second_wave_receives_the_first_waves_observations(tmp_path):
    run_wave, seen = scripted([dict(end=1000.0, lanes=[lane("v0", -235.0, 200.0, 240.0)]),
                               dict(end=1900.0, term="OPERATOR_SIGINT")])
    run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    h = CoverageHistory.from_dict(seen[1].coverage_history, expect_extent=AREA)
    assert seen[0].coverage_history["last"] == []                            # first wave: no history yet
    assert h.lane_last_seen(-235.0, -100.0, 100.0, HW20) == 200.0            # credited with the lane START time


def test_second_wave_receives_horizontal_lane_history():
    horizontal = {"uav": "v0", "x": -250.0, "x1": -130.0, "y0": -12.5, "y1": -12.5,
                  "alt": 20.0, "t_start_abs": 200.0, "t_end_abs": 240.0}
    run_wave, seen = scripted([dict(end=1000.0, lanes=[horizontal]),
                               dict(end=1900.0, term="OPERATOR_SIGINT")])
    rec = run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    history = CoverageHistory.from_dict(seen[1].coverage_history, expect_extent=AREA)
    assert rec["waves"][0]["coverage_lanes_merged"] == 1
    assert history.segment_last_seen((-250.0, -12.5), (-130.0, -12.5), HW20) == 200.0
    assert history.segment_last_seen((-250.0, 87.5), (-130.0, 87.5), HW20) is None


def test_invalid_observations_are_not_credited():
    run_wave, seen = scripted([dict(end=1000.0), dict(end=1900.0, term="OPERATOR_SIGINT", lanes=[
        lane("v2", -235.0, 1100.0, 1140.0),            # valid (wave 1 vehicles are v2, v3)
        lane("v9", -205.0, 1100.0, 1140.0),            # not in this wave
        lane("v2", -175.0, 1200.0, 1100.0),            # end before start
        lane("v2", -145.0, 900.0, 950.0),              # before the wave's window (1000 - 5)
        lane("v3", -145.0, 1800.0, 2000.0),            # after the wave's end (1900 + 5)
        {"uav": "v2", "x": -145.0}])])                 # incomplete record
    rec = run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    w = rec["waves"][1]
    assert w["coverage_lanes_merged"] == 1 and w["coverage_lanes_rejected"] == 5


def test_clock_regression_stops_the_campaign_without_merging():
    run_wave, seen = scripted([dict(end=2000.0), dict(end=1500.0, lanes=[lane("v2", -235.0, 1500.0, 1510.0)])])
    rec = run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    assert rec["verdict"] == "STOPPED_INCONSISTENT" and len(seen) == 2
    assert rec["waves"][1]["coverage_lanes_merged"] == 0 and rec["coverage"]["last"] == []


def test_unresolved_detection_is_kept_until_delivered_and_never_suppressed():
    run_wave, seen = scripted([
        dict(end=1000.0, delivered=[0], unresolved=[{"marker_id": 4, "position": [-200.0, 0.0], "detected_at_s": 900}]),
        dict(end=1900.0, delivered=[4]),
        dict(end=2800.0, term="OPERATOR_SIGINT")])
    c = MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA)
    rec = run(c)
    assert seen[1].known_reported_marker_ids == [0]                          # 4 NOT suppressed: may be reported
    assert CoverageHistory.from_dict(seen[1].coverage_history).unresolved    # its cells flagged for re-observation
    assert seen[2].known_reported_marker_ids == [0, 4] and rec["unresolved"] == {}


def test_campaign_continues_past_minute_30_until_every_marker_is_delivered():
    run_wave, seen = scripted([dict(end=1000.0, delivered=list(range(8))), dict(end=2000.0),
                               dict(end=2900.0, delivered=[8, 9])])
    rec = run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    assert len(seen) == 3 and seen[2].sim_now_s == 2000.0 and rec["verdict"] == "COMPLETE"


def test_failure_to_reconnect_to_a_landed_vehicle_stops_further_launches():
    run_wave, seen = scripted([dict(end=1000.0), dict(end=0.0, raise_=ConnectionError("no heartbeat from v2"))])
    rec = run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, search_extent=AREA))
    assert rec["verdict"] == "STOPPED_UNSAFE" and "no heartbeat" in rec["detail"] and len(seen) == 2


# ---------------------------------------------------------------------------------------------- restart recovery
def _record_after_operator_stop(tmp_path):
    p = tmp_path / "campaign_record.json"
    run_wave, _ = scripted([dict(end=1000.0, delivered=[1], lanes=[lane("v0", -235.0, 200.0, 240.0)],
                                 term="OPERATOR_SIGINT")])
    run(MissionCampaign(CampaignConfig(), FLEET6, run_wave, record_path=p, search_extent=AREA))
    return p


def test_resume_restores_state_and_continues_the_wave_numbering(tmp_path):
    p = _record_after_operator_stop(tmp_path)
    run_wave, seen = scripted({1: dict(end=1900.0, term="OPERATOR_SIGINT")})
    c = resume_campaign(p, CampaignConfig(), FLEET6, run_wave, search_extent=AREA)
    assert c.state.delivered == [1] and c.state.sim_now_s == 1000.0
    run(c)
    assert seen[0].index == 1 and seen[0].known_reported_marker_ids == [1]
    assert CoverageHistory.from_dict(seen[0].coverage_history).lane_last_seen(-235.0, -100.0, 100.0, HW20) == 200.0
    assert seen[0].vehicles == ["v2", "v3"]                                  # v0, v1 spent in wave 0


@pytest.mark.parametrize("mutate,why", [
    (lambda r: r.update(verdict="STOPPED_UNSAFE"), "operator review"),
    (lambda r: r["waves"][-1].update(recovery="BLOCKED"), "did not recover safely"),
    (lambda r: r.update(schema=1), "schema"),
    (lambda r: r["vehicles"].pop("v5"), "fleet differs"),
    (lambda r: r.update(delivered_marker_ids=[42]), "not in"),
    (lambda r: r["coverage"].update(cell_m=-1), "coverage history invalid"),
    (lambda r: r.update(search_extent=[0, 1, 0, 1]), "extent differs"),
])
def test_resume_is_refused_for_unsafe_or_corrupt_records(tmp_path, mutate, why):
    p = _record_after_operator_stop(tmp_path)
    rec = json.loads(p.read_text())
    mutate(rec)
    p.write_text(json.dumps(rec))
    with pytest.raises(CampaignResumeError, match=why):
        resume_campaign(p, CampaignConfig(), FLEET6, scripted({})[0], search_extent=AREA)


def test_unreadable_record_is_refused(tmp_path):
    p = tmp_path / "campaign_record.json"
    p.write_text("{not json")
    with pytest.raises(CampaignResumeError, match="unreadable"):
        resume_campaign(p, CampaignConfig(), FLEET6, scripted({})[0], search_extent=AREA)
