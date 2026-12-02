"""
P1.5-1UAV-DETECTOR-05 fix: object classes verify and report independent of any ArUco marker.

`src/uavx/tests/fixtures/p15_detector_05_reporting_events.jsonl` is a trimmed replay of the actual flown
DETECTOR-05 run (~/grokbot_runs/pipeline/logs/p15_detector_05/evidence/mission/reporting/reporting_events.jsonl):
every ObjectDetection event with at least one box, plus every TargetDetection (ArUco) event, with unrelated fields
(pose, gimbal, wall clock, model identity) dropped. It reproduces the defect as flown: M001 located all 5 classes,
but only signal_fire ever became VERIFIED (via a nearby ArUco marker), and only the 8 marker detections ever reached
`detection_to_gcs`.

These tests drive `DetectionReportingService`'s candidate/report methods directly (no real camera pipeline, relay
routing, or object-detector process), replaying the fixture's classes, confidences, ground positions and markers in
their original chronological order.
"""
from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from uavx.competition import OFFICIAL_LIMITS
from uavx.perception.candidates import CandidateTracker, object_marker_id
from uavx.reporting.service import DetectionReportingService
from uavx.reporting_contract import ClockSource, GcsReceipt, ReportStatus, SimStamp, TargetDetection, evaluate_report

FIXTURE = Path(__file__).with_name("fixtures") / "p15_detector_05_reporting_events.jsonl"
EXTENT = (-700.0, 600.0, -600.0, 600.0)
IMG = np.zeros((4, 4, 3), dtype=np.uint8)
OBJECT_CLASSES = {"tent", "supply_crate", "wreckage", "survivor", "signal_fire"}


class _StubWorker:
    """Replaces the real sidecar-backed ObjectDetectionWorker: these tests drive candidates/reporting directly and
    never call drain()/submit(), so only the methods DetectionReportingService.close() needs are provided."""

    def summary(self) -> dict:
        return {"health": "STUB"}

    def shutdown(self) -> None:
        pass


def make_service(tmp_path: Path, **kwargs: Any) -> DetectionReportingService:
    relay = type("Relay", (), {"gcs_id": "GCS_0"})()
    return DetectionReportingService(relay, lambda: {}, (0.0, 0.0, 0.0), tmp_path, EXTENT,
                                     object_worker=_StubWorker(), **kwargs)


def replay(svc: DetectionReportingService, fixture: Path = FIXTURE) -> None:
    """Feeds the fixture through the same per-observation steps `_drain_objects`/`_handle_detection` perform."""
    for line in fixture.read_text().splitlines():
        e = json.loads(line)
        if e["event"] == "ObjectDetection":
            if svc.object_report_enabled:
                svc.candidates.merge_same_class()
            svc._cache_object_frame(e["observation_id"], IMG)
            for b in e["boxes"]:
                c = svc.candidates.add(tuple(b["ground_enu"]), e["stamp_s"], e["uav_id"], b["class"], b["confidence"])
                if c is not None:
                    svc._consider_object_report(c, e["uav_id"], e["frame_seq"], e["stamp_s"], e["camera_topic"],
                                                e["observation_id"])
        elif e["event"] == "TargetDetection":
            detection = TargetDetection(
                e["detection_id"], e["observation_id"], e["uav_id"], e["marker_id"],
                SimStamp(e["detected_at"]["seconds"], ClockSource.WORLD_SIM, e["uav_id"]),
                tuple(e["estimated_enu"]), e["confidence"])
            frame = SimpleNamespace(seq=int(e["detection_id"].rsplit("_", 1)[-1]), stamp_s=e["detected_at"]["seconds"],
                                    topic="/ardupilot_iris_gimbal_0/gimbal_cam/image_raw")
            svc._handle_detection(detection, IMG, frame)


def object_packets(svc: DetectionReportingService):
    return [p for p in svc.link.all_packets if p.detection.marker_id < 0]


def marker_packets(svc: DetectionReportingService):
    return [p for p in svc.link.all_packets if p.detection.marker_id >= 0]


# ------------------------------------------------------------------ the flag OFF: unchanged defect baseline
def test_flag_off_reproduces_the_known_defect_byte_for_byte(tmp_path):
    """Default (object_report_enabled=False, the code default): behaviour is exactly the flown defect."""
    svc = make_service(tmp_path)
    assert svc.object_report_enabled is False
    replay(svc)
    summary = svc.candidates.summary()
    assert summary["total"] == 6 and summary["verified"] == 1          # CAND_0005/0006 never merged or object-verified
    assert len(object_packets(svc)) == 0
    gcs = svc.gcs.summary(svc.link.all_packets, svc.clock.now())
    assert gcs["reports_created"] == 8                                 # only the 8 ArUco markers, as flown


# ------------------------------------------------------------------ the flag ON: the fix
def test_flag_on_all_five_classes_verified_and_reported_once_each(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True)
    replay(svc)
    summary = svc.candidates.summary()
    assert summary["total"] == 5 and summary["verified"] == 5          # CAND_0005/0006 merged into one site
    packets = object_packets(svc)
    assert len(packets) == 5
    classes_reported = [p.detection.details["object_class"] for p in packets]
    assert sorted(classes_reported) == sorted(OBJECT_CLASSES)          # one report per class, no duplicates
    assert len(set(p.detection.detection_id for p in packets)) == 5     # exactly once each
    gcs = svc.gcs.summary(svc.link.all_packets, svc.clock.now())
    assert gcs["reports_created"] == 13                                # 8 markers + 5 object sites


def test_flag_on_leaves_aruco_marker_reports_unchanged(tmp_path):
    off, on = make_service(tmp_path / "off"), make_service(tmp_path / "on", object_report_enabled=True)
    replay(off)
    replay(on)
    before = {p.detection.marker_id: (p.detection.estimated_enu, p.detection.confidence, p.detection.detection_id)
             for p in marker_packets(off)}
    after = {p.detection.marker_id: (p.detection.estimated_enu, p.detection.confidence, p.detection.detection_id)
            for p in marker_packets(on)}
    assert before == after and len(before) == 8


def test_aruco_marker_attaches_to_an_already_object_verified_candidate_instead_of_duplicating(tmp_path):
    """signal_fire (CAND_0005/0006 merged) crosses the object threshold before its ArUco marker (id 4) is
    confirmed in the fixture: the marker must attach to that candidate, not create a second VERIFIED site."""
    svc = make_service(tmp_path, object_report_enabled=True)
    replay(svc)
    fire = [c for c in svc.candidates.items if max(c.classes, key=c.classes.get) == "signal_fire"][0]
    assert fire.state == "VERIFIED" and fire.verified_by.startswith("DET_OBJ_")
    assert 4 in fire.marker_ids                                        # the ArUco id was attached, additively
    fire_reports = [p for p in object_packets(svc) if p.detection.details["object_class"] == "signal_fire"]
    assert len(fire_reports) == 1                                      # no duplicate object report for this site


def test_object_report_uses_the_same_contract_fields_and_10s_clock(tmp_path):
    """The report pipeline, fields and 10 s clock are exactly reporting_contract.py's: no invented fields."""
    svc = make_service(tmp_path, object_report_enabled=True)
    replay(svc)
    p = object_packets(svc)[0]
    d = p.detection
    assert isinstance(d.marker_id, int) and d.marker_id < 0            # synthetic, disjoint from ArUco ids (0-49)
    assert d.detected_at.clock == ClockSource.WORLD_SIM
    assert d.observation_id and d.uav_id and 0.0 <= d.confidence <= 1.0
    assert p.evidence.detection_id == d.detection_id and p.evidence.sha256

    on_time = GcsReceipt(p.packet_id, d.detection_id, SimStamp(d.detected_at.seconds + 5.0, ClockSource.WORLD_SIM, "GCS_0"),
                         evidence_received=True, evidence_sha256=p.evidence.sha256)
    timing = evaluate_report(d, [on_time], p.evidence, OFFICIAL_LIMITS.reporting_deadline_s)
    assert timing.status == ReportStatus.WITHIN_DEADLINE and timing.latency_s == pytest.approx(5.0)

    late = GcsReceipt(p.packet_id, d.detection_id, SimStamp(d.detected_at.seconds + 20.0, ClockSource.WORLD_SIM, "GCS_0"),
                      evidence_received=True, evidence_sha256=p.evidence.sha256)
    timing_late = evaluate_report(d, [late], p.evidence, OFFICIAL_LIMITS.reporting_deadline_s)
    assert timing_late.status == ReportStatus.LATE


def test_close_writes_a_summary_with_the_new_candidates_and_objects_sections(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True)
    replay(svc)
    svc.close()
    summary = json.loads((tmp_path / "reporting_summary.json").read_text())
    assert summary["candidates"]["verified"] == 5
    assert summary["detection_to_gcs"]["reports_created"] == 13


# ------------------------------------------------------------------ gating: low observations, mixed class, idempotence
def test_low_observation_candidate_is_not_reported(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True, object_report_min_observations=3)
    c = svc.candidates.add((0.0, 0.0), 1.0, "u1", "tent", 0.9)
    svc.candidates.add((0.0, 0.0), 2.0, "u1", "tent", 0.9)              # only 2 distinct-frame observations
    svc._cache_object_frame("obs2", IMG)
    svc._consider_object_report(c, "u1", 2, 2.0, "/cam", "obs2")
    assert c.state == "CANDIDATE" and len(object_packets(svc)) == 0


def test_mixed_class_candidate_below_class_share_is_not_reported(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True, object_report_min_observations=3,
                       object_report_min_class_share=0.6)
    c = None
    # Confidences chosen so the confidence-weighted majority never clears 60%, however many frames arrive:
    # at every step the leading class's share stays near 50-55%.
    for i, (cls, conf) in enumerate([("tent", 0.5), ("wreckage", 0.6), ("tent", 0.5), ("wreckage", 0.6),
                                     ("tent", 0.5), ("wreckage", 0.6)]):
        c = svc.candidates.add((0.0, 0.0), float(i), "u1", cls, conf)
        svc._cache_object_frame(f"obs{i}", IMG)
        svc._consider_object_report(c, "u1", i, float(i), "/cam", f"obs{i}")
    assert c.state == "CANDIDATE" and len(object_packets(svc)) == 0     # share never reaches 60%


def test_mean_confidence_floor_blocks_a_low_confidence_majority(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True, object_report_min_observations=3,
                       object_report_min_mean_confidence=0.5)
    c = None
    for i in range(3):
        c = svc.candidates.add((0.0, 0.0), float(i), "u1", "tent", 0.2)  # well under the 0.5 floor
        svc._cache_object_frame(f"obslow{i}", IMG)
        svc._consider_object_report(c, "u1", i, float(i), "/cam", f"obslow{i}")
    assert c.state == "CANDIDATE" and len(object_packets(svc)) == 0


def test_idempotent_further_observations_after_verification_do_not_duplicate(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True, object_report_min_observations=3)
    c = None
    for i in range(3):
        c = svc.candidates.add((50.0, 50.0), float(i), "u1", "survivor", 0.9)
        svc._cache_object_frame(f"obs{i}", IMG)
        svc._consider_object_report(c, "u1", i, float(i), "/cam", f"obs{i}")
    assert len(object_packets(svc)) == 1
    for i in range(3, 6):                                               # more qualifying frames keep arriving
        c = svc.candidates.add((50.0, 50.0), float(i), "u1", "survivor", 0.9)
        svc._cache_object_frame(f"obs{i}", IMG)
        svc._consider_object_report(c, "u1", i, float(i), "/cam", f"obs{i}")
    assert len(object_packets(svc)) == 1                                # still exactly one report for this candidate


def test_registry_is_a_second_idempotency_net_against_a_repeated_detection_id(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True)
    detection = TargetDetection("DET_OBJ_CAND_0001_u1_0000001", "obsA", "u1", object_marker_id("CAND_0001"),
                                SimStamp(10.0, ClockSource.WORLD_SIM, "u1"), (1.0, 2.0), 0.8,
                                details={"object_class": "tent", "candidate_id": "CAND_0001"})
    svc._handle_object_detection(detection, IMG)
    svc._handle_object_detection(detection, IMG)                        # replayed; registry.add_detection is idempotent
    assert len(object_packets(svc)) == 1


# ------------------------------------------------------------------ CandidateTracker unit behaviour
def test_duplicate_candidates_for_the_same_site_are_merged():
    """The exact DETECTOR-05 CAND_0005/0006 coordinates: 8.9 m apart (outside the 7.5 m merge radius, inside the
    official 15 m minimum site separation), same majority class."""
    t = CandidateTracker()
    a = t.add((-475.39, 307.24), 1080.0, "u1", "signal_fire", 0.763)
    b = t.add((-474.59, 316.09), 1081.0, "u1", "signal_fire", 0.829)
    assert a is not b and len(t.items) == 2
    merged = t.merge_same_class()
    assert merged == 1 and len(t.items) == 1
    survivor = t.items[0]
    assert survivor.classes["signal_fire"] == pytest.approx(0.763 + 0.829)
    assert survivor.class_obs["signal_fire"] == 2


def test_merge_never_folds_two_real_sites_far_apart():
    t = CandidateTracker()
    t.add((0.0, 0.0), 1.0, "u1", "tent", 0.8)
    t.add((200.0, 0.0), 2.0, "u1", "tent", 0.8)                         # a different, real tent site 200 m away
    assert t.merge_same_class() == 0 and len(t.items) == 2


def test_merge_never_folds_different_classes_even_when_close():
    # 10 m apart: outside the 7.5 m merge radius (so `add()` keeps them as two candidates), inside the 15 m
    # same-site radius `merge_same_class` considers -- the only thing that must stop the merge is the class.
    t = CandidateTracker()
    t.add((0.0, 0.0), 1.0, "u1", "tent", 0.8)
    t.add((10.0, 0.0), 2.0, "u1", "wreckage", 0.8)
    assert len(t.items) == 2
    assert t.merge_same_class() == 0 and len(t.items) == 2


def test_merge_keeps_a_verified_candidate_as_the_surviving_record():
    t = CandidateTracker()
    verified = t.add((0.0, 0.0), 1.0, "u1", "tent", 0.8)
    t.verify_object(verified, "DET_OBJ_X")
    t.add((10.0, 0.0), 2.0, "u1", "tent", 0.8)                          # a late straggler sighting of the same site
    assert len(t.items) == 2
    merged = t.merge_same_class()
    assert merged == 1 and len(t.items) == 1
    assert t.items[0].state == "VERIFIED" and t.items[0].verified_by == "DET_OBJ_X"


def test_object_marker_id_is_negative_deterministic_and_disjoint_from_aruco_ids():
    assert object_marker_id("CAND_0005") == -5
    assert object_marker_id("CAND_0005") == object_marker_id("CAND_0005")
    assert object_marker_id("CAND_0042") < 0 < 50                       # ArUco 4x4_50 ids are always 0-49


def test_detector_06_replay_reports_each_class_once(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True)
    replay(svc, FIXTURE.with_name('p15_detector_06_reporting_events.jsonl'))
    packets = object_packets(svc)
    assert sorted(p.detection.details['object_class'] for p in packets) == sorted(OBJECT_CLASSES)
    assert len({p.detection.details['candidate_id'] for p in packets}) == 5
    fire = next(c for c in svc.candidates.items if c.classes and max(c.classes, key=c.classes.get) == 'signal_fire')
    assert 4 in fire.marker_ids
    assert fire.verified_by.startswith('DET_M4_')


def test_candidate_ids_never_reused_after_merge():
    tracker = CandidateTracker()
    a = tracker.add((0, 0), 1, 'u1', 'tent', 0.8)
    b = tracker.add((10, 0), 2, 'u1', 'tent', 0.8)
    assert tracker.merge_same_class() == 1
    c = tracker.add((100, 0), 3, 'u1', 'wreckage', 0.8)
    assert len({a.candidate_id, b.candidate_id, c.candidate_id}) == 3
    assert tracker.items[0] is a


def test_marker_first_preserves_object_threshold_and_deduplicates(tmp_path):
    svc = make_service(tmp_path, object_report_enabled=True)
    c = svc.candidates.add((0, 0), 1, 'u1', 'tent', 0.8)
    detection = TargetDetection('DET_M4_u1_0000002', 'marker', 'u1', 4,
                                SimStamp(2, ClockSource.WORLD_SIM, 'u1'), (0, 0), 0.9)
    svc._handle_detection(detection, IMG, SimpleNamespace(seq=2, stamp_s=2, topic='/cam'))
    assert c.state == 'VERIFIED' and not object_packets(svc)
    for i in range(2, 5):
        svc.candidates.add((0, 0), i, 'u1', 'tent', 0.8)
        svc._cache_object_frame(f'obs{i}', IMG)
        svc._consider_object_report(c, 'u1', i, i, '/cam', f'obs{i}')
        assert len(object_packets(svc)) == (0 if i == 2 else 1)
    assert c.verified_by == detection.detection_id
    assert len(marker_packets(svc)) == 1


@pytest.mark.parametrize('service_type', [DetectionReportingService, pytest.param(
    __import__('uavx.perception.mission_reporting', fromlist=['MissionReportingService']).MissionReportingService,
    id='mission')])
def test_skipped_object_frame_is_not_copied(service_type):
    from unittest.mock import Mock
    svc = service_type.__new__(service_type)
    svc.object_worker = SimpleNamespace(submit=Mock(side_effect=[False, True]))
    svc.object_report_enabled = True
    svc._cache_object_frame = Mock()
    svc.observation_gate = None
    svc.diag = None
    svc.camera_topics = {'u': '/u'}
    svc.object_errors = 0
    result = SimpleNamespace(observation=SimpleNamespace(observation_id='obs'), frame_bgr=IMG)
    frame = SimpleNamespace(uav_id='u', seq=1, stamp_s=1., width=4, height=4)
    svc._submit_objects(result, frame, None)
    svc._cache_object_frame.assert_not_called()
    svc._submit_objects(result, frame, None)
    svc._cache_object_frame.assert_called_once_with('obs', IMG)
