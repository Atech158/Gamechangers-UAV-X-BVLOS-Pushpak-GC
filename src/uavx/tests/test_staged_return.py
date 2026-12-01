"""PROVISIONAL — pending organizer written confirmation; no network I/O."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from uavx.flight.staged_departure import Sample, StoppingBudget
from uavx.flight.staged_geometry import generate_staged_holding
from uavx.flight.fleet_safety import VehicleIdentity
from uavx.flight.staged_return import ReturnState, StagedReturnSequencer
from uavx.tests.test_staged_geometry import real_fleet


def setup_return(parked=()):
    fleet = real_fleet()
    layers = {v.name: 20 for v in fleet}
    holding = generate_staged_holding(fleet, layers,
        SimpleNamespace(max_x_m=270, min_y_m=-270, max_y_m=270), 20, 1, 21.88)
    seq = StagedReturnSequencer(fleet, layers, holding, 20, 1,
        StoppingBudget(1.5, .5, .5, 1.5, 1.5), 4.8, max_age_s=.5, hold_drift_m=1, parked=parked)
    snap = {v.name: Sample((*holding[v.name], 20), (0, 0, 0), .1, True, True, True) for v in fleet}
    snap.update({v.name: Sample((*v.pad, 0), (0, 0, 0), .1, False, True, True) for v in parked})
    return fleet, seq, snap, {}


def test_ten_reverse_returns_require_landed_and_disarmed():
    fleet, seq, snap, landed = setup_return()
    for v in reversed(sorted(fleet, key=lambda x: x.sysid)):
        assert seq.next_action(snap, landed).command == 'GOTO_EXIT'
        midpoint = tuple((a + b) / 2 for a, b in zip(v.pad, seq.holding[v.name]))
        snap[v.name] = replace(snap[v.name], position=(*midpoint, 20))
        assert seq.next_action(snap, landed).command == 'GOTO_PAD'
        snap[v.name] = replace(snap[v.name], position=(*v.pad, 20))
        assert seq.next_action(snap, landed).command == 'GOTO_DESCENT'
        snap[v.name] = replace(snap[v.name], position=(*v.pad, seq.handover_alt))
        assert seq.next_action(snap, landed).command == 'LAND'
        snap[v.name] = replace(snap[v.name], position=(*v.pad, 0))
        assert seq.next_action(snap, landed).command == 'WAIT'
        landed[v.name] = True
        assert seq.next_action(snap, landed).command == 'LANDED'
        assert seq.next_action(snap, landed).command == 'WAIT'
        snap[v.name] = replace(snap[v.name], armed=False)
        assert seq.next_action(snap, landed).command == 'DISARMED'
    assert seq.next_action(snap, landed).command == 'COMPLETE'


def test_land_handover_uses_commandable_altitude():
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    assert seq.handover_alt == 5.0  # configured 3.0 m is below the command floor
    seq.states[mover.name] = ReturnState.DESCENDING
    snap[mover.name] = replace(snap[mover.name], position=(*mover.pad, 20))
    assert seq.next_action(snap, landed).command == 'WAIT'
    snap[mover.name] = replace(snap[mover.name], position=(*mover.pad, 5.1))
    assert seq.next_action(snap, landed).command == 'LAND'


@pytest.mark.parametrize('change', [{'age_s': 2}, {'gps_healthy': False}, {'ekf_healthy': False}])
def test_unhealthy_gate_latches_degraded(change):
    fleet, seq, snap, landed = setup_return()
    name = fleet[0].name
    snap[name] = replace(snap[name], **change)
    assert seq.next_action(snap, landed).command == 'BLOCK'
    assert seq.degraded


def test_insufficient_margin_warns_at_gate(caplog):
    fleet, seq, snap, landed = setup_return()
    seq.base = 1000
    assert seq.next_action(snap, landed).command == 'GOTO_EXIT'
    assert 'trajectory clearance' in caplog.text


def test_fresh_predicted_breach_warns_during_return(caplog):
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    holder = min(fleet, key=lambda v: v.sysid)
    assert seq.next_action(snap, landed).command == 'GOTO_EXIT'
    p = snap[holder.name].position
    snap[mover.name] = replace(snap[mover.name], position=(p[0]-20, p[1], p[2]), velocity=(4, 0, 0))
    assert seq.next_action(snap, landed).command == 'WAIT'
    assert seq.states[mover.name] == ReturnState.RETURNING
    assert 'predicted separation' in caplog.text


def test_parked_aircraft_obstructing_descent_blocks_release():
    fleet, seq, snap, landed = setup_return()
    mover = sorted(fleet, key=lambda v: v.sysid)[-2]
    parked = max(fleet, key=lambda v: v.sysid)
    seq.states[parked.name] = ReturnState.DISARMED
    landed[parked.name] = True
    snap[parked.name] = replace(snap[parked.name], armed=False, position=(*mover.pad, 0))
    action = seq.next_action(snap, landed)
    assert action.command == 'BLOCK'
    assert 'obstructs descent' in action.reason


@pytest.mark.parametrize('index', range(10))
def test_each_descent_column_blocks_external_parked_obstacle(index):
    ordered = sorted(real_fleet(), key=lambda v: v.sysid)
    mover = ordered[index]
    parked = VehicleIdentity('external', 100, mover.pad)
    fleet, seq, snap, landed = setup_return(parked=[parked])
    for returned in ordered[index + 1:]:
        seq.states[returned.name] = ReturnState.DISARMED
        landed[returned.name] = True
        snap[returned.name] = replace(snap[returned.name], position=(*returned.pad, 0), armed=False)
    action = seq.next_action(snap, landed)
    assert action.vehicle == mover.name
    assert action.command == 'BLOCK'
    assert 'obstructs descent' in action.reason


def test_disarm_without_landed_confirmation_does_not_release():
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    seq.states[mover.name] = ReturnState.LANDING
    snap[mover.name] = replace(snap[mover.name], position=(*mover.pad, 0), armed=False)
    assert seq.next_action(snap, landed).command == 'WAIT'
    assert seq.states[mover.name] == ReturnState.LANDING


def test_fresh_breach_during_descent_warns(caplog):
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    holder = min(fleet, key=lambda v: v.sysid)
    seq.states[mover.name] = ReturnState.DESCENDING
    p = snap[holder.name].position
    snap[mover.name] = replace(snap[mover.name], position=(p[0] - 20, p[1], p[2]), velocity=(4, 0, 0))
    assert seq.next_action(snap, landed).command == 'WAIT'
    assert seq.states[mover.name] == ReturnState.DESCENDING
    assert 'predicted separation' in caplog.text


def test_live_parked_obstacle_prediction_warns(caplog):
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    other = sorted(fleet, key=lambda v: v.sysid)[-2]
    seq.states[mover.name] = ReturnState.DESCENDING
    seq.states[other.name] = ReturnState.DISARMED
    landed[other.name] = True
    snap[other.name] = replace(snap[other.name], position=(*mover.pad, 0), armed=False)
    snap[mover.name] = replace(snap[mover.name], position=(*mover.pad, 3), velocity=(0, 0, -1))
    assert seq.next_action(snap, landed).command == 'WAIT'
    assert 'predicted parked clearance' in caplog.text


def test_land_handover_warns_and_does_not_interrupt_land(caplog):
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    holder = min(fleet, key=lambda v: v.sysid)
    seq.states[mover.name] = ReturnState.DESCENDING
    snap[mover.name] = replace(snap[mover.name], position=(*mover.pad, seq.handover_alt))
    seq.base = 1000
    assert seq.next_action(snap, landed).command == 'LAND'
    assert 'LAND column clearance' in caplog.text

    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    holder = min(fleet, key=lambda v: v.sysid)
    seq.states[mover.name] = ReturnState.LANDING
    p = snap[holder.name].position
    snap[mover.name] = replace(snap[mover.name], position=(p[0] - 20, p[1], p[2]), velocity=(4, 0, 0))
    assert seq.next_action(snap, landed).command == 'LAND_BREACH'
    assert seq.states[mover.name] == ReturnState.LANDING


@pytest.mark.parametrize('change', [{'age_s': 2}, {'gps_healthy': False}, {'ekf_healthy': False}])
def test_degradation_during_return_blocks_without_hold(change):
    fleet, seq, snap, landed = setup_return()
    mover = max(fleet, key=lambda v: v.sysid)
    assert seq.next_action(snap, landed).command == 'GOTO_EXIT'
    snap[mover.name] = replace(snap[mover.name], **change)
    assert seq.next_action(snap, landed).command == 'BLOCK'
    assert seq.degraded
    assert seq.states[mover.name] == ReturnState.RETURNING


def test_existing_backend_hold_refuses_land_and_guarded_return_latch():
    import asyncio
    from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend

    async def probe(mode, latched):
        backend = AsyncArduPilotBackend.__new__(AsyncArduPilotBackend)
        backend.uav_id = 'fake'
        backend.rts_requested = latched
        backend.iface = SimpleNamespace(telemetry=SimpleNamespace(flight_mode=mode))
        return await backend.hold()

    assert asyncio.run(probe('LAND', False)) is False
    assert asyncio.run(probe('GUIDED', True)) is False
