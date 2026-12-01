"""
Phase 2G-3: camera-to-GCS end to end with REAL perception (OpenCV ArUco, projection, confirmation, registry, evidence,
report link, GCS receiver). Nothing in the detection path is mocked: only the frames are synthetic and the vehicle is
a fake.

Frames are rendered by the Phase 2E helper `render()`: 640 x 480, 2.0 rad HFOV pinhole, 3 m plates with 2.4 m
DICT_4X4_50 markers, projected through an inverse camera written independently of the code under test.

Limits of this synthetic data (documented, not hidden):
  * no motion blur, rolling shutter, lens distortion, lighting, shadows, tree occlusion or terrain relief;
  * flat ground at z = 0 and an exactly nadir camera (the gimbal is assumed level, as the pipeline does without a
    gimbal report);
  * frame stamps are exact world-clock values; live stamps come from the simulator's image headers.
So these tests prove the software path, geometry and bookkeeping, not live detection rates.
"""
import math

import pytest

from uavx.tests.test_phase2e_camera_pipeline import frame_of, pose_at, render
from uavx.tests.test_phase2e_reporting import EXTENT, GCS, relay_manager
from uavx.reporting.service import DetectionReportingService

UAV = "ardupilot_iris_gimbal_0"
AUTOPILOT_OFFSET_S = 7.3          # autopilot boot clock - world clock (the pipeline must learn it, not assume 0)


class Flight:
    """One vehicle flying straight lanes at constant speed, camera at 10 Hz simulated, real reporting service."""

    def __init__(self, tmp_path, alt=20.0, speed=5.0, fps=10.0):
        self.relay = relay_manager()
        self.pos = {UAV: (-240.0, -100.0, alt)}
        self.svc = DetectionReportingService(self.relay, lambda: self.pos, GCS, tmp_path, EXTENT, None)
        self.alt, self.speed, self.dt = alt, speed, 1.0 / fps
        self.t, self.seq = 1000.0, 0
        self.frames_with_marker = {}

    def fly(self, start, end, plates, pose_ok=lambda t: True):
        (x0, y0), (x1, y1) = start, end
        dist = math.dist(start, end)
        yaw = (math.degrees(math.atan2(x1 - x0, y1 - y0)) + 360.0) % 360.0      # heading: 0 = north
        steps = int(dist / (self.speed * self.dt))
        for k in range(steps + 1):
            f = k / max(steps, 1)
            x, y = x0 + f * (x1 - x0), y0 + f * (y1 - y0)
            self.t += self.dt
            self.seq += 1
            self.pos[UAV] = (x, y, self.alt)
            pose = pose_at(self.alt, x, y, yaw, self.t)
            if pose_ok(self.t):
                self.svc.update_pose(UAV, pose_at(self.alt, x, y, yaw, self.t + AUTOPILOT_OFFSET_S))
            image = render(pose, [p for p in plates if math.dist((p[1], p[2]), (x, y)) < 45.0])
            self.svc.process_frame(frame_of(image, self.seq, self.t, UAV))
            self.svc.tick()

    def reports(self):
        return {p.detection.marker_id: p for p in self.svc.link.all_packets}

    def gcs_received(self):
        return {r.detection.marker_id: r for r in self.svc.gcs.reports.values()}


PLATES = [(3, -235.0, -40.0), (6, -228.0, 30.0), (9, -244.0, 75.0)]       # competition ids 0-9 only (others are rejected)


def test_moving_camera_lane_detects_each_marker_once_with_accurate_geolocation(tmp_path):
    fl = Flight(tmp_path)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES)                       # one lane north at 5 m/s, 20 m, 10 Hz
    reps = fl.reports()
    assert sorted(reps) == [3, 6, 9]                                         # every marker in the footprint, once
    for mid, x, y in PLATES:
        det = reps[mid].detection
        assert math.dist(det.estimated_enu, (x, y)) < 1.0, (mid, det.estimated_enu)
        assert det.uav_id == UAV
    assert fl.svc.pipeline.stats()["frames_rejected"] == {}


def test_detection_timestamps_are_world_clock_and_inside_the_visibility_window(tmp_path):
    fl = Flight(tmp_path)
    t_start = fl.t
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES)
    for mid, x, y in PLATES:
        det = fl.reports()[mid].detection
        # visible from roughly 23 m before the plate (half the along-track footprint at 20 m) until after it
        first_visible = t_start + (y - (-100.0) - 24.0) / 5.0
        assert first_visible - 0.5 <= det.detected_at.seconds <= t_start + (y + 100.0) / 5.0 + 1.0, (mid, det.detected_at)
        assert det.detected_at.seconds < 1500.0                              # world clock, not the +7.3 s autopilot one


def test_out_of_radio_range_reports_are_held_then_carried_back_with_the_correct_details(tmp_path):
    """The search area is 115-235 m from the GCS at (-365, 0); the radio reaches 100 m (official file: 50 m). A lone
    UAV therefore holds its reports while searching and delivers them when it returns into range: correct details,
    identical evidence, honestly LATE against the 10 s requirement (a relay vehicle is needed to meet it)."""
    fl = Flight(tmp_path)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES)
    assert fl.gcs_received() == {} and len(fl.svc.link.all_packets) == 3    # held: no route to the GCS
    fl.fly((-235.0, 100.0), (-300.0, 0.0), [])                               # return leg: 65 m from the GCS
    got = fl.gcs_received()
    assert sorted(got) == [3, 6, 9]
    for mid, x, y in PLATES:
        sent = fl.reports()[mid]
        assert got[mid].detection.estimated_enu == sent.detection.estimated_enu
        assert got[mid].evidence.sha256 == sent.evidence.sha256
    s = fl.svc.summary()["detection_to_gcs"]
    assert s["reports_created"] == 3 and s["compliant"] is False             # carried: later than 10 s


def test_inside_radio_range_a_report_reaches_the_gcs_within_the_deadline(tmp_path):
    fl = Flight(tmp_path)
    fl.pos = {UAV: (-310.0, -30.0, 20.0)}
    fl.fly((-310.0, -30.0), (-310.0, 30.0), [(4, -305.0, 5.0)])             # about 55 m from the GCS
    got = fl.gcs_received()
    assert sorted(got) == [4]
    assert fl.svc.summary()["detection_to_gcs"]["compliant"] is True


def test_repeated_passes_never_duplicate_a_report(tmp_path):
    fl = Flight(tmp_path)
    for _ in range(3):                                                       # up, down, up the same lane
        fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES)
        fl.fly((-235.0, 100.0), (-235.0, -100.0), PLATES)
    assert len(fl.svc.link.all_packets) == 3
    assert fl.svc.gcs.summary(fl.svc.link.all_packets, fl.t)["duplicate_target_reports"] == 0
    assert all(fl.svc.registry.targets[m].sightings > 10 for m in (3, 6, 9))


def test_a_marker_that_appears_after_first_coverage_is_reported_on_the_revisit(tmp_path):
    fl = Flight(tmp_path)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES[:1])                   # first coverage: only marker 3 exists
    t_revisit = fl.t + 300.0
    fl.t = t_revisit                                                         # five simulated minutes later
    late = (7, -232.0, 10.0)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES[:1] + [late])
    reps = fl.reports()
    assert sorted(reps) == [3, 7]
    assert reps[7].detection.detected_at.seconds > t_revisit                 # reported during the revisit
    assert fl.svc.registry.targets[7].area_previously_surveyed is True      # flagged as a late appearance


def test_a_marker_outside_every_footprint_is_never_reported(tmp_path):
    fl = Flight(tmp_path)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), [(5, -170.0, 0.0)])           # 65 m off track
    assert fl.reports() == {}


def test_without_fresh_telemetry_a_marker_is_seen_but_never_placed_or_reported(tmp_path):
    fl = Flight(tmp_path)
    fl.fly((-235.0, -100.0), (-235.0, -80.0), [])                           # clock offset learnt with telemetry
    gap = (fl.t, fl.t + 20.0)                                                # no pose for y in (-80, +20]
    fl.fly((-235.0, -80.0), (-235.0, 100.0), PLATES, pose_ok=lambda t: not gap[0] < t <= gap[1])
    reps = fl.reports()
    # marker 3 is in view only from y ~ -63 to -17, i.e. > 1 s (POSE_MAX_AGE_S) after the last pose: never placed
    assert 3 not in reps
    assert fl.svc.pipeline.unlocated_sightings > 0
    assert 9 in reps                                                         # after telemetry resumed: reported
    assert math.dist(reps[9].detection.estimated_enu, (-244.0, 75.0)) < 1.0


@pytest.mark.parametrize("alt", [20.0, 25.0])
def test_both_fleet_layers_detect_and_place_markers(tmp_path, alt):
    fl = Flight(tmp_path, alt=alt)
    fl.fly((-235.0, -100.0), (-235.0, 100.0), PLATES)
    reps = fl.reports()
    assert sorted(reps) == [3, 6, 9]
    assert max(math.dist(reps[m].detection.estimated_enu, (x, y)) for m, x, y in PLATES) < 1.0


# =====================================================================================================================
# Mission level: the REAL SwarmOrchestrator (search sweep, command gate, reporting loop, recovery) + a kinematic fake
# vehicle moving at 5 m/s + REAL rendered frames sent over the REAL TCP wire format into the mission's own receiver.
# =====================================================================================================================
import asyncio  # noqa: E402
import socket  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import uavx.swarm_orchestrator as orch_mod  # noqa: E402
from uavx.coordinates import gps_to_local_xy  # noqa: E402
from uavx.perception.camera_pipeline import RawCameraFrame  # noqa: E402
from uavx.perception.camera_source import encode_frame  # noqa: E402
from uavx.tests.test_phase2f_1b2_short_hop import HopFake  # noqa: E402
from uavx.tests.test_phase2f_1c0_safety import SafeFake  # noqa: E402
from uavx.tests.test_phase2f_multi_uav import FleetFakeBackend  # noqa: E402
from uavx.tests.test_phase2g_1_search_sweep import fast, search_orch  # noqa: E402

RTF = 5.0                    # simulated seconds per wall second in the fake
WORLD_MINUS_AUTOPILOT = -7.3  # image stamps (world clock) = autopilot clock - 7.3 s: the pipeline must learn it


class KinematicFake(SafeFake):
    """SafeFake whose position moves toward the commanded target at 5 m/s (simulated) and whose clock runs at RTF x
    wall time without side effects. Return-to-spawn flies it back over its pad (so held reports can be delivered)."""
    speed = 5.0

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self._t0, self._sim0 = time.monotonic(), 100.0
        self.iface.withhold_companion_heartbeat = False
        self.iface.renew_companion_lease = self._renew_companion_lease
        self._target, self._alive = None, True
        self.state.yaw_deg = 0.0
        threading.Thread(target=self._integrate, daemon=True).start()

    @property
    def sim_time_s(self):
        now = self._sim0 + (time.monotonic() - self._t0) * RTF
        if self.iface.companion_lease_ok and not self.iface.withhold_companion_heartbeat:
            self.iface.companion_heartbeats_sent = max(self.iface.companion_heartbeats_sent, int(now - self._sim0) + 1)
        return now

    def _renew_companion_lease(self):
        self.iface.companion_lease_ok = True

    @sim_time_s.setter
    def sim_time_s(self, value):
        pass

    def _integrate(self):
        last = time.monotonic()
        while self._alive:
            time.sleep(0.005)
            now = time.monotonic()
            step, last = self.speed * RTF * (now - last), now
            if self._target is None:
                continue
            x, y, z = self.state.local_x_m, self.state.local_y_m, self.state.relative_altitude_m
            dx, dy, dz = self._target[0] - x, self._target[1] - y, self._target[2] - z
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d <= step:
                self.state.local_x_m, self.state.local_y_m, self.state.relative_altitude_m = self._target
                self._target = None
            else:
                self.state.local_x_m, self.state.local_y_m = x + dx / d * step, y + dy / d * step
                self.state.relative_altitude_m = z + dz / d * step
                if dx or dy:
                    self.state.yaw_deg = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        self.calls.append(("goto_location", lat, lon, alt))
        self._target = (*gps_to_local_xy(lat, lon), alt)
        return True

    async def hold(self):
        self.calls.append(("hold",))
        self._target = None
        return True

    async def land(self):
        self._target = None
        return await super().land()

    async def return_to_spawn(self):
        pad = (self.vehicle.spawn_enu[0], self.vehicle.spawn_enu[1])
        self._target = (*pad, self.state.relative_altitude_m)
        for _ in range(4000):
            if self._target is None:
                break
            await asyncio.sleep(0.005)
        self.state.local_x_m, self.state.local_y_m = pad
        await asyncio.sleep(0.5)                                  # a moment over the pad: the link delivers held reports
        out = await super().return_to_spawn()
        self._alive = False
        return out


class Bridge(threading.Thread):
    """Stands in for scripts/uavsim_camera_bridge.py: renders what the vehicle's nadir camera sees at 10 Hz simulated
    and sends it in the bridge's wire format. `stop_after_sim` simulates a dead stream; `drop_and_garbage_at_sim`
    sends a corrupt header (receiver drops the connection) and reconnects, as the real bridge does."""

    def __init__(self, orch, plates, stop_after_sim=None, drop_and_garbage_at_sim=None, resume_after_sim=None):
        super().__init__(daemon=True)
        self.orch, self.plates = orch, plates
        self.stop_after_sim, self.garbage_at, self.resume_after = stop_after_sim, drop_and_garbage_at_sim, resume_after_sim
        self.done, self.sent, self.seq, self.reconnects = threading.Event(), 0, 0, 0

    def _connect(self, port):
        s = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        self.reconnects += 1
        return s

    def run(self):
        while not self.done.is_set() and (self.orch.frame_receiver is None or not KinematicFake.instances):
            time.sleep(0.01)
        if self.done.is_set():
            return
        drone, port = KinematicFake.instances[0], self.orch.frame_receiver.port
        sock, garbage_sent = self._connect(port), False
        while not self.done.is_set():
            sim = drone.sim_time_s
            silent = self.stop_after_sim is not None and sim >= self.stop_after_sim and (
                self.resume_after is None or sim < self.resume_after)
            st = drone.state
            if not silent and st.relative_altitude_m > 3.0:
                if self.garbage_at is not None and not garbage_sent and sim >= self.garbage_at:
                    garbage_sent = True
                    try:
                        sock.sendall(b"\x00\x00\x00\x05nope!")         # header that is not JSON
                    except OSError:
                        pass
                    time.sleep(0.05)
                    sock.close()
                    sock = self._connect(port)
                pose = pose_at(st.relative_altitude_m, st.local_x_m, st.local_y_m, st.yaw_deg, sim)
                image = render(pose, [p for p in self.plates if math.dist((p[1], p[2]), (st.local_x_m, st.local_y_m)) < 45])
                self.seq += 1
                frame = RawCameraFrame(drone.uav_id, f"/{drone.uav_id}/gimbal_cam/image_raw", self.seq,
                                       sim + WORLD_MINUS_AUTOPILOT, 640, 480, "rgb8", 640 * 3, image.tobytes())
                try:
                    sock.sendall(encode_frame(frame))
                    self.sent += 1
                except OSError:
                    sock = self._connect(port)
            time.sleep(0.1 / RTF)                                    # 10 Hz simulated
        sock.close()


@pytest.fixture
def kin(monkeypatch):
    FleetFakeBackend.instances = []
    KinematicFake.instances = FleetFakeBackend.instances
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    SafeFake.ages, SafeFake.rts_delay_s, SafeFake.rts_hang, SafeFake.loops = {}, {}, set(), []
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", KinematicFake)
    yield KinematicFake
    for f in FleetFakeBackend.instances:
        f._alive = False


MISSION_PLATES = [(2, -232.0, -20.0), (5, -238.0, 35.0)]           # under the single test lane at x ~ -232.5


def mission(tmp_path, plates=MISSION_PLATES, **bridge_kw):
    def cfg(c):
        fast(extent=[-250.0, -215.0, -60.0, 60.0], min_leg_timeout_wall_s=30.0)(c)
        c.perception.camera_pipeline_enabled = True
        c.perception.camera_frame_port = 0
    orch = search_orch(tmp_path, cfg)
    bridge = Bridge(orch, plates, **bridge_kw)
    bridge.start()
    try:
        summary = asyncio.run(orch.run(max_duration_s=600.0))
    finally:
        bridge.done.set()
        bridge.join(timeout=5)
    rep = json.loads((tmp_path / "run" / "reporting" / "reporting_summary.json").read_text()) \
        if (tmp_path / "run" / "reporting" / "reporting_summary.json").exists() else None
    return orch, summary, bridge, rep


import json  # noqa: E402


def test_full_mission_frames_to_gcs_with_real_perception_and_transport(kin, tmp_path):
    orch, summary, bridge, rep = mission(tmp_path)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    assert orch.search_result["legs"][V := "ardupilot_iris_gimbal_0"]["lanes_not_imaged"] == []
    assert bridge.sent > 100
    d = rep["detection_to_gcs"]
    assert d["reports_created"] == 2                                         # each marker exactly once
    # out of radio range while searching (115+ m from the GCS): both carried back, received with verified evidence,
    # honestly LATE against the 10 s requirement (a relay vehicle is needed to meet it)
    assert d["status_counts"]["LATE"] == 2 and d["status_counts"]["PENDING"] == 0
    assert d["status_counts"]["EVIDENCE_MISSING"] == 0 and d["integrity_failures"] == 0
    assert d["duplicate_target_reports"] == 0 and d["duplicate_reports"] == 0
    found = {int(t["marker_id"]): t for t in rep["targets"]["targets"]}
    for mid, x, y in MISSION_PLATES:
        assert math.dist(found[mid]["estimated_enu"], (x, y)) < 2.0, (mid, found[mid])
    assert summary.fleet_diagnostics["safety_timeline"]["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert [e["event"] for e in orch.camera_events if e["uav"] == V] == ["CAMERA_FIRST_FRAME"]


def test_dead_camera_stream_mid_search_never_stops_the_flight_and_marks_lanes_not_imaged(kin, tmp_path):
    orch, summary, bridge, rep = mission(tmp_path, stop_after_sim=100.0 + 15.0)   # dies during the transit
    V = "ardupilot_iris_gimbal_0"
    assert orch._termination_reason == "SEARCH_INCOMPLETE_IMAGING"
    assert orch.search_result["legs"][V]["lanes_not_imaged"] == [(0, 0)]
    assert "CAMERA_STALE" in [e["event"] for e in orch.camera_events]
    assert rep["detection_to_gcs"]["reports_created"] == 0                   # nothing seen, nothing invented
    assert summary.fleet_diagnostics["safety_timeline"]["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_corrupt_frame_and_reconnect_are_survived_and_detection_continues(kin, tmp_path):
    orch, summary, bridge, rep = mission(tmp_path, drop_and_garbage_at_sim=100.0 + 20.0)
    assert bridge.reconnects >= 2                                            # dropped by the receiver, reconnected
    assert rep["detection_to_gcs"]["reports_created"] == 2
    assert orch._termination_reason == "SEARCH_COMPLETE"
    assert summary.fleet_diagnostics["safety_timeline"]["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
