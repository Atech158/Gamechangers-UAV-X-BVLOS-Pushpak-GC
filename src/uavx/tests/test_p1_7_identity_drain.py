"""Offline regressions for MULTIHOP-06 candidate fragmentation and reserve."""
from uavx.perception.candidates import CandidateTracker
from uavx.swarm_orchestrator import _verification_reserve_ok
from uavx.tests.test_p1_7_per_candidate_divert import _setup, _feed, _assign, _candidate, UAV


def test_decoded_ids_remain_distinct_despite_overlapping_projections():
    tracker = CandidateTracker()
    for n in range(100):
        a = tracker.add((-550 + (n % 3), -10), n, UAV, marker_id=7)
        b = tracker.add((-549, -10 + (n % 3)), n, UAV, marker_id=4)
    assert len(tracker.items) == 2
    assert a is not b and a.marker_ids == [7] and b.marker_ids == [4]
    a.state = 'AMBIGUOUS'
    assert tracker.add((-550, -10), 101, UAV, marker_id=7).state == 'CANDIDATE'


def test_multiple_ids_in_view_confirm_only_assigned_identity():
    pipe, coordinator, poses, clock, _ = _setup()
    for mid, xy in [(7, (0, 0)), (4, (3, 0))]:
        coordinator.add_candidate(xy, 100, UAV, marker_id=mid)
    _candidate(coordinator, 7).state = 'AMBIGUOUS'
    _assign(coordinator, 7)
    coordinator.set_uav_diverting(UAV, True)
    for seq in range(1, 5):
        result = _feed(pipe, poses, clock, 15, 100 + seq * .1, seq, (0, 0), [(7, 0, 0), (4, 3, 0)])
        if result.detections:
            break
    assert [d.marker_id for d in result.detections] == [7]
    assert _candidate(coordinator, 7).state == 'VERIFIED'
    assert _candidate(coordinator, 4).state != 'VERIFIED'


def test_visit_respects_time_and_fleet_battery_reserve():
    args = (20, 100 / 1200, 60, 60)
    assert _verification_reserve_ok(400, 600, [50, 45], *args)
    assert not _verification_reserve_ok(481, 600, [90, 90], *args)
    assert not _verification_reserve_ok(400, 600, [50, 34], *args)
    assert not _verification_reserve_ok(400, 600, [float('nan')], *args)
