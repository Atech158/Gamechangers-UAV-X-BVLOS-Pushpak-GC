from uavx.flight.guarded_rts import GuardedReturnToSpawn, RtsPolicy, _LegEnd, RtsOutcome
from uavx.flight.search_sweep import CoverageTracker, SearchSweep


def test_revisit_endurance_warn_keeps_due_lane(caplog):
    tracker = CoverageTracker([(0, 0), (0, 20)])
    cfg = SearchSweep()
    strict = tracker.plan_revisit(cfg, 1, (0, 0), (0, 0), 0, 1199, 1200)
    warned = tracker.plan_revisit(cfg, 1, (0, 0), (0, 0), 0, 1199, 1200, predictive_warn=True)
    assert strict.reason == 'INSUFFICIENT_ENDURANCE'
    assert warned.reason == 'PLANNED'
    assert 'endurance budget' in caplog.text


def test_recovery_energy_warning_and_no_in_place_landing(caplog):
    recovery = GuardedReturnToSpawn.__new__(GuardedReturnToSpawn)
    recovery.p = RtsPolicy(endurance_s=1200, predictive_warn=True)
    recovery._battery_pct = lambda: 1.0
    recovery.energy_required_pct = lambda x, y: 50.0
    recovery._event = lambda name, message, *args: None
    recovery._pos = lambda: (10.0, 20.0, 30.0)
    recovery.safe_zone = None
    recovery.spawn = (0.0, 0.0, 0.0)
    recovery.return_alt_m = 40.0
    sent = []
    recovery._send = lambda target, force=False: sent.append(target)
    assert not recovery._energy_short(0, 0)
    assert recovery._fallback(_LegEnd.TIMEOUT).outcome == RtsOutcome.HOLDING_UNSAFE_TERRAIN
    assert sent == [(0.0, 0.0, 40.0)]
    recovery.p.predictive_warn = False
    assert recovery._energy_short(0, 0)
