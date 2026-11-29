"""PROVISIONAL — pending organizer written confirmation; decision logic only."""
import math
from dataclasses import replace

import pytest

from uavx.flight.staged_departure import Sample, StagedDepartureSequencer, State, StoppingBudget
from uavx.flight.fleet_safety import FleetSafetyConfig, VehicleIdentity


def sample(p, armed=False, velocity=(0, 0, 0), age=0.1, gps=True, ekf=True):
    return Sample(p, velocity, age, armed, gps, ekf)


def setup():
    fleet = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (0, 50))]
    seq = StagedDepartureSequencer(fleet, {'a': 20, 'b': 20}, {'a': (50, 0), 'b': (50, 50)},
                                   20, 1, StoppingBudget(2, .1, .1, 1, 1), 2)
    return seq, {'a': sample((0, 0, 0)), 'b': sample((0, 50, 0))}


def test_serial_release_requires_fresh_arrival_and_low_speed():
    seq, snap = setup()
    assert seq.next_action(snap).command == 'TAKEOFF'
    assert seq.next_action(snap).command == 'WAIT'
    snap['a'] = sample((0, 0, 0), True)
    assert seq.next_action(snap).command == 'WAIT'
    snap['a'] = sample((0, 0, 20), True)
    assert seq.next_action(snap).command == 'GOTO_EXIT'
    snap['a'] = sample((25, 0, 20), True)
    assert seq.next_action(snap).command == 'GOTO_HOLD'
    snap['a'] = sample((50, 0, 20), True, velocity=(1, 0, 0))
    assert seq.next_action(snap).command == 'WAIT'
    snap['a'] = replace(snap['a'], velocity=(0, 0, 0))
    assert seq.next_action(snap).command == 'ARRIVED'
    assert seq.next_action(snap).vehicle == 'b'
    assert seq.states['a'] == State.HOLDING


@pytest.mark.parametrize('kw', [{'age': 2}, {'gps': False}, {'ekf': False}])
def test_unhealthy_observation_blocks(kw):
    seq, snap = setup()
    snap['a'] = sample((0, 0, 0), **kw)
    assert seq.next_action(snap).command == 'BLOCK'


def test_predicted_breach_warns_and_continues(caplog):
    seq, snap = setup()
    assert seq.next_action(snap).command == 'TAKEOFF'
    seq.states['b'] = State.HOLDING
    snap['a'] = sample((30, 50, 20), True, velocity=(2, 0, 0))
    snap['b'] = sample((50, 50, 20), True)
    assert seq.next_action(snap).command == 'WAIT'
    assert not seq.aborted
    assert 'predicted separation' in caplog.text


def test_stopping_budget_and_config():
    assert StoppingBudget(2, .1, .1, 1, 1).distance(2, .3) == 4
    cfg = FleetSafetyConfig.from_dict({'staged_departure': True, 'a_min_mps2': None, 'sourced_from': '/missing'})
    assert cfg.a_min_mps2 is None
    with pytest.raises(ValueError):
        FleetSafetyConfig.from_dict({'a_min_mps2': math.nan})


def test_armed_aircraft_near_planned_track_blocks_arm():
    seq, snap = setup()
    snap['b'] = sample((10, 0, 20), True)
    assert seq.next_action(snap).command == 'BLOCK'


def test_degraded_telemetry_during_climb_latches_without_blind_hold():
    seq, snap = setup()
    assert seq.next_action(snap).command == 'TAKEOFF'
    snap['a'] = sample((0, 0, 0), True)
    snap['a'] = sample((0, 0, 5), True, age=2)
    assert seq.next_action(snap).command == 'BLOCK'
    assert seq.states['a'] == State.CLIMBING
    assert seq.next_action(snap).command == 'BLOCK'


@pytest.mark.parametrize('holder_change', [
    {'position': (52, 0, 20)}, {'velocity': (.6, 0, 0)}, {'age_s': 2},
    {'gps_healthy': False}, {'ekf_healthy': False},
])
def test_holder_fault_latches_degraded_without_hold(holder_change):
    seq, snap = setup()
    seq.states['a'] = State.HOLDING
    seq.states['b'] = State.CLIMBING
    snap['a'] = sample((50, 0, 20), True)
    snap['b'] = sample((0, 50, 10), True)
    snap['a'] = replace(snap['a'], **holder_change)
    assert seq.next_action(snap).command == 'BLOCK'
    assert seq.aborted
    assert seq.next_action(snap).command == 'BLOCK'


def test_auto02_freshness_is_separate_from_measured_budget_age():
    cfg = FleetSafetyConfig.from_dict({'telemetry_age_max_s': .019411, 'telemetry_freshness_max_s': 1.0})
    fleet = [VehicleIdentity(f'u{i}', i + 1, (0, i * 50)) for i in range(10)]
    seq = StagedDepartureSequencer(fleet, {v.name: 20 for v in fleet},
        {v.name: (50, v.pad[1]) for v in fleet}, 20, 1,
        StoppingBudget(2, .1, .1, 1, 1), 2,
        max_age_s=cfg.telemetry_freshness_max_s, budget_age_s=cfg.telemetry_age_max_s)
    snap = {v.name: sample((*v.pad, 0), age=.05 + i * .025) for i, v in enumerate(fleet)}
    assert seq.next_action(snap).command == 'TAKEOFF'
    assert seq.budget_age == .019411


@pytest.mark.parametrize('kw', [{'age': 1.01}, {'gps': False}, {'ekf': False}])
def test_airborne_unhealthy_observation_blocks(kw):
    seq, snap = setup()
    assert seq.next_action(snap).command == 'TAKEOFF'
    snap['a'] = sample((0, 0, 5), armed=True, **kw)
    assert seq.next_action(snap).command == 'BLOCK'
