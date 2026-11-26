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
