"""
Phase 1.2 perception: ArUco field-of-view defaults and the off-loop five-class detector. Synthetic frames only.
The real weights are not used here.
"""
import asyncio
import hashlib
import json
import math
import os
import sys
import time

import numpy as np
import pytest

from uavx.config import PerceptionConfig, load_mission_config
from uavx.perception import aruco_detector as ad
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CAMERA_HFOV_RAD, NADIR_Q, PoseSample, project_pixel_to_ground
from uavx.perception.objects import (
    CLASS_NAMES, FrameRef, MockObjectDetector, ObjectDetectionWorker, ObjectDetectorError, SidecarObjectDetector, parse_boxes, with_ground)
from uavx.tests.test_phase1_1_first_flight import ONE

W, H = 640, 480


# ------------------------------------------------------------------------------------------------ field of view
def test_defaults_are_the_official_camera_everywhere():
    d, p = ArUcoDetector(), PerceptionConfig()
    assert math.isclose(d.hfov_deg, math.degrees(CAMERA_HFOV_RAD)) and math.isclose(p.hfov_deg, d.hfov_deg)
    assert math.isclose(p.vfov_deg, d.vfov_deg, abs_tol=1e-4)
    assert math.isclose(math.tan(math.radians(d.vfov_deg / 2)), math.tan(1.0) * 0.75)            # square pixels
    cfg = load_mission_config(ONE).perception                                    # file sets no FOV
    assert (cfg.hfov_deg, cfg.vfov_deg) == (p.hfov_deg, p.vfov_deg)


@pytest.mark.parametrize("u,v", [(320, 240), (0, 240), (640, 240), (320, 0), (100, 400), (600, 50)])
@pytest.mark.parametrize("yaw", [0.0])
def test_default_projection_agrees_with_the_camera_pipeline(u, v, yaw):
    """Vehicle facing north, camera straight down: both projections must give the same ground point."""
    pose = PoseSample(0.0, -300.0, 10.0, 20.0, yaw, NADIR_Q)
    a = ArUcoDetector()._project_pixel_to_ground(u, v, W, H, (-300.0, 10.0, 20.0), yaw, -90.0, 0.0)
    b = project_pixel_to_ground(u, v, W, H, pose)
    assert math.dist(a[:2], b) < 1e-6


def test_an_explicit_field_of_view_still_wins():
    d = ArUcoDetector(hfov_deg=60.0, vfov_deg=45.0)
    assert (d.hfov_deg, d.vfov_deg) == (60.0, 45.0)


# ------------------------------------------------------------------------------------------------ worker
IMG = np.zeros((H, W, 3), np.uint8)
BOX = [(2, 0.9, (300.0, 220.0, 340.0, 260.0))]


def ref(seq=1, uav="u1", pose=None):
    return FrameRef(f"OBS_{uav}_{seq}", uav, seq, float(seq), W, H, pose)


def wait(cond, s=5.0):
    end = time.monotonic() + s
    while time.monotonic() < end and not cond():
        time.sleep(0.01)
    assert cond()


def test_newest_frame_wins_and_submit_never_blocks():
    d = MockObjectDetector({9: BOX}, delay_s=0.2)
    w = ObjectDetectionWorker(d)
    wait(lambda: w.health == "READY")
    t0 = time.monotonic()
    for k in range(10):
        assert w.submit(IMG, ref(k))
    assert time.monotonic() - t0 < 0.05
    wait(lambda: ("u1", 9) in d.calls)
    time.sleep(0.4)
    assert d.calls[-1] == ("u1", 9) and w.stats.replaced >= 8 and len(d.calls) <= 2
    assert [r.status for r in w.drain()][-1] == "OK"
    w.shutdown()
    wait(lambda: d.closed)


def test_every_vehicle_gets_its_turn():
    d = MockObjectDetector(delay_s=0.05)
    w = ObjectDetectionWorker(d)
    for k in range(3):
        for u in ("a", "b", "c"):
            w.submit(IMG, ref(k, u))
    wait(lambda: {u for u, _ in d.calls} == {"a", "b", "c"})
    w.shutdown()


def test_repeated_errors_switch_the_detector_off():
    d = MockObjectDetector(fail=True)
    w = ObjectDetectionWorker(d, max_consecutive_errors=3)
    for k in range(3):
        w.submit(IMG, ref(k))
        wait(lambda: len(d.calls) == k + 1)
    wait(lambda: w.health == "FAILED" and d.closed)
    assert w.submit(IMG, ref(9)) is False and w.summary()["results"] == {"ERROR": 3}


def test_initialization_failure_is_contained():
    class Bad(MockObjectDetector):
        def initialize(self):
            raise ObjectDetectorError("CHECKSUM_MISMATCH")
    w = ObjectDetectionWorker(Bad())
    wait(lambda: w.health == "FAILED")
    assert "CHECKSUM" in w.failure and w.submit(IMG, ref()) is False


@pytest.mark.parametrize("img", [None, IMG[:, :, 0], IMG[:100], IMG.astype(np.float32)])
def test_unusable_frames_are_refused(img):
    w = ObjectDetectionWorker(MockObjectDetector())
    wait(lambda: w.health == "READY")
    assert w.submit(img, ref()) is False and w.stats.refused == 1
    w.shutdown()


def test_frame_stride():
    w = ObjectDetectionWorker(MockObjectDetector(), frame_stride=3)
    wait(lambda: w.health == "READY")
    assert [w.submit(IMG, ref(k)) for k in range(6)] == [True, False, False, True, False, False]
    w.shutdown()


@pytest.mark.parametrize("raw", [[(5, 0.5, (0, 0, 1, 1))], [(True, 0.5, (0, 0, 1, 1))], [(1, 1.5, (0, 0, 1, 1))],
                                 [(1, 0.5, (5, 0, 1, 1))], [(1, 0.5, (0, 0, 9999, 1))], [(1, float("nan"), (0, 0, 1, 1))],
                                 [(1, 0.5, (0, 0, 1))], [(1.5, 0.5, (0, 0, 1, 1))], [1], 7])
def test_malformed_answers_are_rejected(raw):
    with pytest.raises((ValueError, TypeError)):
        parse_boxes(raw, W, H)


def test_ground_position_needs_a_pose():
    class R(MockObjectDetector):
        pass
    for pose, want in ((PoseSample(0.0, -300.0, 10.0, 20.0, 0.0, NADIR_Q), (-300.0, 10.0)), (None, None)):
        r = with_ground(R({1: BOX}).detect(IMG, ref(1, pose=pose)), project_pixel_to_ground)
        got = r.boxes[0].ground_enu
        assert got == want if want is None else math.dist(got, want) < 0.05
        json.dumps(r.event())


def test_the_event_loop_is_not_blocked_by_a_slow_model():
    async def go():
        w = ObjectDetectionWorker(MockObjectDetector(delay_s=0.5))
        wait(lambda: w.health == "READY")
        worst, last = 0.0, time.monotonic()
        for k in range(40):
            w.submit(IMG, ref(k))
            w.drain()
            await asyncio.sleep(0.02)
            now = time.monotonic()
            worst, last = max(worst, now - last), now
        t0 = time.monotonic()
        w.shutdown()
        return worst, time.monotonic() - t0
    worst, closing = asyncio.run(go())
    assert worst < 0.25 and closing < 0.1                    # the 0.5 s safety tick keeps its time


# ------------------------------------------------------------------------------------------------ sidecar protocol
FAKE = r'''
import json,sys,time,os
mode=open(os.path.join(os.path.dirname(os.path.abspath(__file__)),"mode")).read()
names={"0":"survivor","1":"wreckage","2":"tent","3":"supply_crate","4":"signal_fire"}
if mode=="names": names["4"]="fire"
if mode=="silent": time.sleep(60)
if mode=="dead": sys.exit(1)
print(json.dumps({"names":names}),flush=True)
i=sys.stdin.buffer
while True:
    l=i.readline()
    if not l: break
    h=json.loads(l)
    if mode=="noread": time.sleep(60)
    i.read(h["w"]*h["h"]*3)
    if mode=="hang": time.sleep(60)
    if mode=="die": sys.exit(2)
    if mode=="junk": print("loading..."); sys.stdout.flush(); continue
    if mode=="wrong": h["id"]="other"
    print(json.dumps({"id":h["id"],"boxes":[[2,0.9,[300,220,340,260]]]}),flush=True)
'''


@pytest.fixture
def sidecar(tmp_path):
    made = []

    def build(mode="ok", allow=None, **kw):
        (tmp_path / "s.py").write_text(FAKE)
        (tmp_path / "mode").write_text(mode)
        (tmp_path / "w.pt").write_bytes(b"weights")
        d = SidecarObjectDetector(sys.executable, str(tmp_path / "w.pt"), allow or [hashlib.sha256(b"weights").hexdigest()],
                                  script=str(tmp_path / "s.py"), timeout_s=0.7, start_timeout_s=3.0, **kw)
        made.append(d)
        return d
    yield build
    for d in made:
        d.shutdown()


def test_sidecar_round_trip_and_orphan_free_exit(sidecar):
    d = sidecar()
    assert d.initialize()["names"] == CLASS_NAMES
    pid = d._proc.pid
    for k in range(3):
        r = d.detect(IMG, ref(k))
        assert r.status == "OK" and r.boxes[0].class_name == "tent"
    d.shutdown()
    wait(lambda: not os.path.exists(f"/proc/{pid}"))


def test_survivor_confidence_floor_preserves_scores_and_other_class_thresholds():
    from scripts.object_detector_sidecar import retain_boxes
    boxes = [[0, 0.014, [1, 1, 5, 5]], [0, 0.009, [1, 1, 5, 5]],
             [2, 0.2, [1, 1, 5, 5]], [2, 0.3, [1, 1, 5, 5]]]
    assert retain_boxes(boxes, 0.25, 0.01) == [boxes[0], boxes[3]]
    assert retain_boxes(boxes, 0.25, 0.25) == [boxes[3]]


@pytest.mark.parametrize("mode,code", [("names", "CLASS_MAP_MISMATCH"), ("silent", "BACKEND_UNAVAILABLE"), ("dead", "BACKEND_UNAVAILABLE")])
def test_sidecar_start_failures(sidecar, mode, code):
    d = sidecar(mode)
    with pytest.raises(ObjectDetectorError) as e:
        d.initialize()
    assert e.value.code == code and d._proc is None


def test_wrong_or_missing_weights_are_never_loaded(sidecar):
    with pytest.raises(ObjectDetectorError, match="CHECKSUM"):
        sidecar(allow=["0" * 64]).initialize()
    d = sidecar()
    d.weights += "x"
    with pytest.raises(ObjectDetectorError, match="NOT_FOUND"):
        d.initialize()


@pytest.mark.parametrize("mode,status", [("hang", "TIMEOUT"), ("noread", "TIMEOUT"), ("die", "ERROR"), ("junk", "ERROR"), ("wrong", "ERROR")])
def test_sidecar_faults_are_bounded_and_end_the_process(sidecar, mode, status):
    d = sidecar(mode)
    d.initialize()
    t0 = time.monotonic()
    assert d.detect(IMG, ref()).status == status and time.monotonic() - t0 < 3.0
    with pytest.raises(ObjectDetectorError):
        d.detect(IMG, ref())


def test_interrupt_from_another_thread_leaves_the_pipes_to_the_worker(sidecar):
    d = sidecar("hang")
    d.timeout_s = 20.0
    w = ObjectDetectionWorker(d)
    wait(lambda: w.health == "READY")
    w.submit(IMG, ref())
    time.sleep(0.2)
    t0 = time.monotonic()
    w.shutdown()
    assert time.monotonic() - t0 < 0.1
    w._thread.join(5.0)
    assert not w._thread.is_alive() and d._proc is None


# ------------------------------------------------------------------------------------------------ service and configuration
def test_off_by_default_and_in_the_flight_files():
    assert PerceptionConfig().object_detection_enabled is False
    for f in (ONE, "config/first_flight_2uav.yaml"):
        assert load_mission_config(f).perception.object_detection_enabled is False


def service(tmp_path, worker, ceiling=None):
    from uavx.relay.relay_manager import RelayManager
    from uavx.reporting.service import DetectionReportingService
    import inspect
    relay = type("R", (), {"gcs_id": "GCS_0"})()
    assert inspect.isclass(RelayManager)
    return DetectionReportingService(relay, lambda: {}, (0.0, 0.0, 0.0), tmp_path, (-400, 10, -100, 100), object_worker=worker,
                                     verify_max_alt_m=ceiling)


def frame(seq, stamp):
    from uavx.perception.camera_pipeline import RawCameraFrame
    return RawCameraFrame("u1", "/u1/cam", seq, stamp, W, H, "bgr8", W * 3, IMG.tobytes())


@pytest.mark.parametrize("bad", [False, True])
def test_service_logs_objects_and_survives_a_broken_worker(tmp_path, bad):
    w = ObjectDetectionWorker(MockObjectDetector({1: BOX}))
    wait(lambda: w.health == "READY")
    s = service(tmp_path, w)
    if bad:
        w.submit = w.drain = lambda *a: 1 / 0
    s.process_frame(frame(1, 1.0))
    if not bad:
        wait(lambda: w.stats.results.get("OK") == 1)
    s.tick()
    summary = s.summary()["objects"]
    assert summary["errors"] == (2 if bad else 0) and summary["boxes_by_class"] == ({} if bad else {"tent": 1})
    s.close()
    events = [json.loads(x) for x in (tmp_path / "reporting_events.jsonl").read_text().splitlines()]
    assert ("ObjectDetection" in {e["event"] for e in events}) is (not bad)
    assert s.pipeline.frames_in == 1 and s.object_worker.health == "STOPPED"


def test_without_a_worker_the_summary_is_unchanged(tmp_path):
    s = service(tmp_path, None)
    s.process_frame(frame(1, 1.0))
    s.tick()
    assert "objects" not in s.summary()
    s.close()


# ------------------------------------------------------------------------------------------------ candidates and the clock
def marker_frames(tmp_path, worker=None, ceiling=16.0):
    """A real service fed rendered marker frames (the Phase 2E renderer) at a chosen height."""
    from uavx.tests import test_phase2e_camera_pipeline as tp
    s = service(tmp_path, worker, ceiling)
    state = {"t": 100.0, "seq": 0}

    def feed(z, n=1):
        for _ in range(n):
            state["t"] += 0.1
            state["seq"] += 1
            pose = tp.pose_at(z=z, t=state["t"])
            s.update_pose(tp.UAV, pose)
            s.process_frame(tp.frame_of(tp.render(pose, [(4, pose.x, pose.y)]), state["seq"], state["t"]))
        return s
    return s, feed, state


def submitted(s):
    return [p for p in s.link.all_packets]


@pytest.mark.parametrize("altitude,confirmed", [(15.0, True), (15.06, True), (20.0, False)])
def test_p1_6_verification_altitude_allows_search_noise(tmp_path, altitude, confirmed):
    cfg = load_mission_config("config/p1_6_aruco_confirm.yaml")
    s, feed, _ = marker_frames(tmp_path, ceiling=cfg.perception.verify_max_alt_m)
    try:
        feed(altitude, 3)
        assert bool(submitted(s)) is confirmed
        assert (s.pipeline.high_altitude_sightings > 0) is not confirmed
    finally:
        s.close()


def test_high_altitude_sightings_never_report_or_start_the_clock(tmp_path):
    s, feed, _ = marker_frames(tmp_path)
    feed(22.0, 6)
    assert s.pipeline.high_altitude_sightings >= 4 and submitted(s) == []
    assert len(s.candidates.items) == 1 and s.candidates.items[0].marker_ids and s.candidates.items[0].state == "CANDIDATE"
    s.close()


def test_the_clock_starts_at_the_low_altitude_confirmation(tmp_path):
    s, feed, state = marker_frames(tmp_path)
    feed(22.0, 6)
    high_end = state["t"]
    feed(12.0, 3)
    (packet,) = submitted(s)
    assert packet.detection.detected_at.seconds > high_end + 0.15          # two LOW frames, none of the high ones counted
    assert packet.detection.details["sightings"] == 2 and packet.detection.details["uav_enu"][2] <= 16.0
    assert s.candidates.items[0].state == "VERIFIED" and s.candidates.items[0].verified_by == packet.detection.detection_id
    s.close()


def test_one_low_frame_is_not_a_confirmation_after_many_high_ones(tmp_path):
    s, feed, _ = marker_frames(tmp_path)
    feed(22.0, 5)
    feed(12.0, 1)
    feed(22.0, 1)
    feed(12.0, 1)
    assert submitted(s) == []
    s.close()


def test_exactly_at_the_ceiling_confirms(tmp_path):
    s, feed, _ = marker_frames(tmp_path, ceiling=16.0)
    feed(16.0, 3)
    assert len(submitted(s)) == 1
    s.close()


def test_without_the_ceiling_reporting_is_unchanged(tmp_path):
    s, feed, _ = marker_frames(tmp_path, ceiling=None)
    feed(22.0, 3)
    assert len(submitted(s)) == 1 and s.candidates is None and "candidates" not in s.summary()
    s.close()


def test_object_boxes_alone_never_report(tmp_path):
    from uavx.tests import test_phase2e_camera_pipeline as tp
    w = ObjectDetectionWorker(MockObjectDetector({k: BOX for k in range(1, 50)}))
    wait(lambda: w.health == "READY")
    s = service(tmp_path, w, 16.0)
    blank = np.zeros((H, W, 3), np.uint8)
    for k in range(1, 9):
        s.update_pose(tp.UAV, tp.pose_at(z=10.0, t=100.0 + k / 10))        # even from low altitude
        s.process_frame(tp.frame_of(blank, k, 100.0 + k / 10))
        wait(lambda: sum(w.stats.results.values()) == k)
        s.tick()
    assert submitted(s) == [] and s.candidates.summary()["pending"] == 1 and s.candidates.items[0].state == "CANDIDATE"
    assert "tent" in s.candidates.items[0].classes
    s.close()


def test_candidate_rules():
    from uavx.perception.candidates import CandidateTracker
    t = CandidateTracker()
    assert t.add(None, 1.0, "u") is None and t.add((float("nan"), 0.0), 1.0, "u") is None and t.refused == 2
    a = t.add((0.0, 0.0), 1.0, "u", "tent", 0.9)
    assert t.pending() == [] and t.add((1.0, 0.0), 2.0, "v", "tent", 0.8) is a and t.pending() == [a]
    t.add((10.0, 0.0), 1.0, "u"), t.add((10.0, 0.0), 1.1, "u")
    assert t.verify((5.2, 0.0), "D1") is None and {c.state for c in t.items} == {"AMBIGUOUS"}
    assert len(t.pending()) == 2                                            # ambiguous ones still deserve a look
    assert t.verify((-1.0, 0.0), "D2") is a and a.state == "VERIFIED"
    assert t.verify((100.0, 100.0), "D3") is None
    t.MAX = 2
    assert t.add((50.0, 50.0), 3.0, "u") is None
    json.dumps(t.summary())


@pytest.mark.parametrize("bad", [0.0, -1.0, float("nan"), float("inf")])
def test_an_unusable_ceiling_is_rejected(tmp_path, bad):
    with pytest.raises(ValueError):
        service(tmp_path, None, bad)


def test_first_flight_files_do_not_use_the_new_perception_settings():
    import yaml
    for f in (ONE, "config/first_flight_2uav.yaml"):
        assert not [k for k in yaml.safe_load(open(f))["perception"] if k.startswith("object_") or k == "verify_max_alt_m"]
