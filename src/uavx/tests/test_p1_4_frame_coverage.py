import math
from dataclasses import replace

from uavx.perception.camera_pipeline import RawCameraFrame, PoseSample, NADIR_Q
from uavx.search.frame_coverage import FrameCoverage


def frame(t=1, topic='/a'):
    return RawCameraFrame('a', topic, int(t), t, 4, 4, 'rgb8', 12, bytes(48))


def coverage(fov=math.pi/2):
    return FrameCoverage((0, 20, 0, 20), 5, {'a': '/a'}, fov, .1, 30, 1, 50)


def pose(t=1, x=10, y=10, z=5, q=NADIR_Q):
    return PoseSample(t, x, y, z, 0, q)


def test_frames_and_revisits():
    c = coverage()
    assert c.observe(frame(), pose())
    assert c.stats()['cells_observed'] == 4
    assert not c.observe(frame(), pose())
    assert not c.observe(frame(2, '/wrong'), pose(2))
    assert not c.observe(frame(2), pose(2, x=21))
    assert not c.observe(frame(2), pose(2, q=(1, 0, 0, 0)))
    assert not c.observe(frame(2), pose(1))
    assert c.stats()['cells_observed'] == 4
    assert c.observe(frame(3), pose(3))
    assert c.stats()['cells_revisited'] == 4
    assert c.stats()['fraction_observed'] == .25
    assert sum(c.rejected.values()) == 5


def test_geometry_depends_on_camera_and_altitude():
    a, b = coverage(), coverage(math.pi/3)
    assert a.observe(frame(), pose(z=10))
    assert b.observe(frame(), pose(z=10))
    assert a.stats()['cells_observed'] > b.stats()['cells_observed']
    c = coverage()
    assert c.observe(frame(), pose(z=5))
    assert a.stats()['cells_observed'] > c.stats()['cells_observed']


def test_separation_and_spacing_change():
    from uavx.search.frame_coverage import plan_lanes
    def plan(safe, fov=math.pi/2):
        return plan_lanes((0, 200, 0, 100), ['a', 'b'], 10, fov, 1, .2, safe)
    a, b = plan(10), plan(30)
    assert min(abs(x[0][0]-y[0][0]) for x in b['a'] for y in b['b']) >= 30
    assert a != b
    assert len(plan(10, math.pi/3)['a']) > len(a['a'])


def test_observation_does_not_read_files(monkeypatch):
    import builtins
    def forbidden(*args, **kwargs):
        raise AssertionError('file access during coverage')
    c = coverage()
    monkeypatch.setattr(builtins, 'open', forbidden)
    assert c.observe(frame(), pose())


def test_revisit_interval():
    c = FrameCoverage((0, 20, 0, 20), 5, {'a': '/a'}, math.pi/2, .1, 30, 1, 50, 10)
    for t in (1, 2, 10):
        assert c.observe(frame(t), pose(t))
    assert c.stats()['revisit_count'] == 0
    assert c.observe(frame(11), pose(11))
    assert c.stats()['cells_revisited'] == 4
    assert c.stats()['revisit_count'] == 4


def test_coverage_grid_scales_with_manifest_extent_not_hardcoded_500():
    """Grid sizing and frame acceptance must follow the configured/manifest extent, not a baked-in 500 m world."""
    def grid(extent):
        return FrameCoverage(extent, 50, {'a': '/a'}, math.pi/2, .1, 30, 1, 900)
    small = grid((0, 500, 0, 500))
    large = grid((0, 1000, 0, 1000))
    assert large.stats()['cells_total'] == small.stats()['cells_total'] * 4
    # A pose near the far edge of the 1 km extent must be accepted there and only there:
    # a hidden 500 m clamp would reject it as outside the geofence.
    far_pose = pose(z=400, x=900, y=900)
    assert large.observe(frame(), far_pose)
    assert not small.observe(frame(), far_pose)
    assert small.stats()['rejected_frames'].get('geofence') == 1
    assert large.stats()['cells_observed'] > 0


def test_acquisition_tick_uses_frames_and_pose_only(monkeypatch):
    import builtins
    from pathlib import Path
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.perception.camera_pipeline import PoseHistory, SimClockTracker
    from uavx.perception.camera_router import FleetCameraRouter

    c = coverage()
    poses, clock = PoseHistory(), SimClockTracker()
    class Reporting:
        def __init__(self):
            self.poses, self.clock = poses, clock
        def update_pose(self, u, p):
            poses.add(u, p)
        def process_frame(self, f):
            clock.observe_frame(f.uav_id, f.stamp_s, poses.latest(f.uav_id).autopilot_s)
        def tick(self):
            pass
    state = SimpleNamespace(local_x_m=10, local_y_m=10, relative_altitude_m=5, yaw_deg=0)
    # A newer ATTITUDE packet must not retimestamp an older position.
    drone = SimpleNamespace(sim_time_s=100, state=state,
                            iface=SimpleNamespace(gimbal_q=NADIR_Q, position_time_s=1))
    m = SimpleNamespace(drones={'a': drone}, telemetry_map={}, reporting=Reporting(),
                        frame_receiver=SimpleNamespace(drain=lambda: [frame(), frame(1, '/wrong')]),
                        camera_router=FleetCameraRouter({'a': '/a'}), vehicle_outcomes={},
                        frame_coverage=c, _camera_health=lambda frames: None)
    def forbidden(*args, **kwargs):
        raise AssertionError('file access in acquisition tick')
    monkeypatch.setattr(builtins, 'open', forbidden)
    monkeypatch.setattr(Path, 'open', forbidden)
    SwarmOrchestrator._reporting_tick(m)
    assert c.stats()['cells_observed'] == 4
    assert c.stats()['rejected_frames']['camera_identity'] == 1


def test_official_reject_reasons_and_mount_nadir_accepts():
    """Official FrameCoverage (in-tree scorer, matching UAVSim manual §5.2):

    geofence — pose is outside the scored extent (ROI ∩ campaign fence);
    pose_sync — no pose, non-finite pose, or |frame stamp - autopilot time| > max_age;
    altitude — pose.z not in the official 15–25 m search band (or z <= 0);
    attitude — missing/invalid gimbal quaternion, or camera off-nadir > max_tilt
    (until commanded, the official gimbal looks forward and down).
    """
    from uavx.perception.camera_pipeline import camera_off_nadir_deg, mount_rpy_deg_to_gimbal_q
    q = mount_rpy_deg_to_gimbal_q(0, -90, 0)
    assert camera_off_nadir_deg(q) < 1.0
    assert camera_off_nadir_deg((1, 0, 0, 0)) > 30
    # Official 1 km extent and search altitude; 20 m layer is inside 15–25 m.
    c = FrameCoverage((-500, 500, -500, 500), 25, {'a': '/a'}, 2.0, 1.0, 30, 15, 25)
    # COVERAGE-07 UAV1 tour at x=-606: pose is fresh and at 20 m, but outside extent.
    assert not c.observe(frame(1), pose(1, x=-606, y=13, z=20, q=q))
    assert c.stats()['rejected_frames']['geofence'] == 1
    # In-ROI, 20 m, but no gimbal report (the live COVERAGE-07 case).
    assert not c.observe(frame(2), pose(2, x=-482.54, y=-200, z=20, q=None))
    assert c.stats()['rejected_frames']['attitude'] == 1
    # pose_sync: stamp and autopilot time differ by more than 1 s.
    assert not c.observe(frame(4), pose(2, x=-482.54, y=-200, z=20, q=q))
    assert c.stats()['rejected_frames']['pose_sync'] == 1
    # altitude: 20 m is accepted; 5 m (below official search band) is not.
    assert not c.observe(frame(5), pose(5, x=-482.54, y=-200, z=5, q=q))
    assert c.stats()['rejected_frames']['altitude'] == 1
    # The same in-ROI 20 m frame with a nadir mount and synced pose must accept.
    assert c.observe(frame(6), pose(6, x=-482.54, y=-200, z=20, q=q))
    assert c.stats()['accepted_frames'] == 1
    assert c.stats()['cells_observed'] > 0


def test_coverage_07_offline_replay_accepts_in_roi_once_attitude_is_reported():
    """Replay the COVERAGE-07 geometry through the official in-tree scorer.

    Raw camera logs were not copied off Spot before deallocation, so this uses
    the flight's recorded poses: UAV1 at x=-606, UAV0 in-ROI at x=-482.54, z=20 m.
    With the live defect (no gimbal_q) those in-ROI frames are attitude-rejected.
    With MOUNT_ORIENTATION pitch -90° (manual §5.2) they are accepted. Out-of-extent
    frames stay geofence-rejected either way.
    """
    from uavx.perception.camera_pipeline import mount_rpy_deg_to_gimbal_q
    extent = (-500, 500, -500, 500)
    q = mount_rpy_deg_to_gimbal_q(0, -90, 0)
    outside = [pose(t, x=-606.0, y=y, z=20, q=None) for t, y in enumerate((13, 100, 250, 500), start=1)]
    inside = [pose(t, x=-482.54, y=y, z=20, q=None) for t, y in enumerate((-500, -250, -11), start=10)]
    live = FrameCoverage(extent, 25, {'a': '/a'}, 2.0, 1.0, 30, 15, 25)
    for i, p in enumerate(outside + inside):
        live.observe(frame(p.autopilot_s), p)
    assert live.stats()['accepted_frames'] == 0
    assert live.stats()['rejected_frames']['geofence'] == len(outside)
    assert live.stats()['rejected_frames']['attitude'] == len(inside)
    fixed = FrameCoverage(extent, 25, {'a': '/a'}, 2.0, 1.0, 30, 15, 25)
    for i, p in enumerate(outside + inside):
        fixed.observe(frame(p.autopilot_s), replace(p, gimbal_q=q))
    assert fixed.stats()['rejected_frames']['geofence'] == len(outside)
    assert fixed.stats()['accepted_frames'] == len(inside)
    assert fixed.stats()['cells_observed'] > 0
    assert fixed.stats()['rejected_frames'].get('attitude', 0) == 0



def test_vector_footprint_matches_scalar_cell_centres():
    from uavx.perception.camera_pipeline import project_pixel_to_ground
    c = FrameCoverage((-50, 51, -50, 51), 2, {'a': '/a'}, 2.0, 1, 30, 1, 50, 2)
    for seq, (x, y, yaw) in enumerate(((0, 0, 17), (49, 49, 45), (-49, 3, 93), (0, 0, 17)), 1):
        p = PoseSample(float(seq), x, y, 25, yaw, NADIR_Q)
        f = frame(float(seq))
        poly = [project_pixel_to_ground(u, v, f.width, f.height, p, c.hfov)
                for u, v in ((0, 0), (f.width, 0), (f.width, f.height), (0, f.height))]
        expected = set()
        for i in range(c.nx):
            for j in range(c.ny):
                cx, cy = c.extent[0] + (i + .5)*c.cell_m, c.extent[2] + (j + .5)*c.cell_m
                cross = [(poly[(k+1)%4][0]-poly[k][0])*(cy-poly[k][1]) -
                         (poly[(k+1)%4][1]-poly[k][1])*(cx-poly[k][0]) for k in range(4)]
                if cx <= c.extent[1] and cy <= c.extent[3] and (all(v >= -1e-9 for v in cross) or all(v <= 1e-9 for v in cross)):
                    expected.add((i, j))
        before = c.count.copy()
        assert c.observe(f, p, 0)
        assert {key for key in c.count if c.count[key] > before[key]} == expected


def test_camera_receiver_discards_finished_connection_threads(monkeypatch):
    from unittest.mock import Mock
    from uavx.perception import camera_source
    receiver = camera_source.FrameReceiver()
    dead = Mock(is_alive=Mock(return_value=False))
    alive = Mock(is_alive=Mock(return_value=True))
    receiver._threads = [dead, alive]
    conn = Mock()
    def accept():
        receiver._stop.set()
        return conn, None
    receiver._server = Mock(accept=accept)
    created = Mock()
    monkeypatch.setattr(camera_source.threading, 'Thread', Mock(return_value=created))
    receiver._accept_loop()
    assert receiver._threads == [alive, created]
    created.start.assert_called_once()
