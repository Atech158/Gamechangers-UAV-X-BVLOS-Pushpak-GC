import math
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from uavx.flight.fleet_transition_plan import Vehicle, make_plan, steps, validate_plan


def fixture():
    raw = yaml.safe_load(Path('config/fleet_10uav.yaml').read_text())
    vehicles = [Vehicle(**v) for v in raw.pop('vehicles')]
    return vehicles, raw


def separated(events, need=22):
    for phase, states in events:
        positions = [p for p in states.values() if p is not None]
        for i, a in enumerate(positions):
            for b in positions[i + 1:]:
                assert math.dist(a[:2], b[:2]) >= need


def test_full_plan_and_fault_rehearsal():
    vehicles, options = fixture()
    plan = make_plan(vehicles, **options)
    events = list(steps(plan))
    assert {phase for phase, _ in events} >= {'TAKEOFF', 'TRANSIT', 'HOLD', 'RTL', 'LANDING', 'LANDED'}
    assert len({v.sysid for v in plan.vehicles}) == len({v.port for v in plan.vehicles}) == 10
    separated(events)
    for phase in ('TAKEOFF', 'TRANSIT'):
        events = list(steps(plan, fault=('uav5', phase)))
        assert events[-1][0] == 'ABORT'
        assert all(events[-1][1][v.name] is None for v in plan.vehicles[5:])
        separated(events)


def test_stricter_separation_and_duplicates_rejected():
    vehicles, options = fixture()
    plan = make_plan(vehicles, **options)
    assert validate_plan(replace(plan, min_separation_m=60))
    with pytest.raises(ValueError, match='tracks'):
        make_plan(vehicles, **{**options, 'min_separation_m': 60})
    for attr in ('sysid', 'port'):
        bad = vehicles.copy()
        bad[1] = replace(bad[1], **{attr: getattr(bad[0], attr)})
        with pytest.raises(ValueError, match='duplicate'):
            make_plan(bad, **options)
    with pytest.raises(ValueError, match='missing'):
        make_plan([replace(vehicles[0], pad=None)], **options)
