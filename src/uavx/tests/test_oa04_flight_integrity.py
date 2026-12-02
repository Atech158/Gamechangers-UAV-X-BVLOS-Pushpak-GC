"""Offline checks for unexpected flight termination, including disarm after impact."""
from types import SimpleNamespace

import pytest

from uavx.swarm_orchestrator import SwarmOrchestrator


def monitor(phase):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch._mission_phase = phase
    orch.vehicle_outcomes = {}
    orch._flight_armed_seen = set()
    orch._flight_airborne_seen = set()
    orch.landing_scheduler = None
    state = SimpleNamespace(armed=True, relative_altitude_m=20.0, local_x_m=0.0, local_y_m=0.0)
    iface = SimpleNamespace(landed_state_raw=2, failsafe_announcements=0, failsafe_log=[])
    drone = SimpleNamespace(state=state, iface=iface, rx_age_s=lambda kind: 0.1)
    orch.drones = {'u': drone}
    events, stops = [], []
    orch._hop_safety_event = lambda u, kind, detail, needs_recovery: events.append((u, kind, needs_recovery))
    orch._request_stop = lambda reason, detail='': stops.append(reason)
    return orch, drone, events, stops


@pytest.mark.parametrize('phase', ['TAKEOFF', 'CLIMB', 'HOLD', 'LEG', 'DWELL', 'EXIT', 'RETURN', 'RECOVERY'])
@pytest.mark.parametrize('failure', ['disarm', 'landed'])
def test_unexpected_flight_end_stops_progression(phase, failure):
    orch, drone, events, stops = monitor(phase)
    orch._flight_integrity_tick()
    if failure == 'disarm':
        drone.state.armed = False
        drone.state.relative_altitude_m = 0
    else:
        drone.iface.landed_state_raw = 1
        drone.state.relative_altitude_m = 0
    orch._flight_integrity_tick()
    assert events == [('u', 'UNEXPECTED_DISARM' if failure == 'disarm' else 'UNEXPECTED_LANDED', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']


def test_planned_landing_does_not_raise_an_unexpected_landing():
    from uavx.flight.fleet_safety import RecoveryState
    orch, drone, events, stops = monitor('RECOVERY')
    orch._flight_integrity_tick()
    orch.landing_scheduler = SimpleNamespace(recs={'u': SimpleNamespace(
        state=RecoveryState.RECOVERING, identity=SimpleNamespace(pad=(0.0, 0.0)))})
    drone.state.armed = False
    drone.state.relative_altitude_m = 0
    drone.iface.landed_state_raw = 1
    orch._flight_integrity_tick()
    assert not events and not stops


def test_stale_landed_state_does_not_prove_an_unexpected_landing():
    orch, drone, events, stops = monitor('LEG')
    orch._flight_integrity_tick()
    drone.iface.landed_state_raw = 1
    drone.state.relative_altitude_m = 0
    drone.rx_age_s = lambda kind: 1000
    orch._flight_integrity_tick()
    assert not events and not stops


def test_crash_text_is_detected_even_after_disarm():
    orch, drone, events, stops = monitor('LEG')
    orch._failsafes_seen = {}
    drone.state.armed = False
    drone.state.relative_altitude_m = 0
    drone.iface.failsafe_announcements = 1
    # A logged message that does not increment the announcement counter can follow a crash.
    drone.iface.failsafe_log = [{'text': 'Crash: detected'}, {'text': 'failsafe cleared'}]
    orch._autopilot_failsafe_tick()
    assert events == [('u', 'AUTOPILOT_CRASH', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']

@pytest.mark.parametrize('assigned', [False, True])
def test_recovered_on_pad_is_not_unexpected_in_later_recovery(assigned):
    orch, drone, events, stops = monitor('RECOVERY')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0, 0))]
    orch._flight_integrity_tick()
    drone.state.armed = False
    drone.state.relative_altitude_m = 0
    drone.iface.landed_state_raw = 1
    if assigned:
        drone.state.local_x_m = 50
        orch._recovery_assigned_pads = {'u': (50, 0)}
    orch._wave_recovered = {'u'}
    orch._flight_integrity_tick()
    assert not events and not stops


def test_midair_disarm_in_recovery_still_stops():
    orch, drone, events, stops = monitor('RECOVERY')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0, 0))]
    orch._flight_integrity_tick()
    drone.state.armed = False
    orch._flight_integrity_tick()
    assert events == [('u', 'UNEXPECTED_DISARM', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']


def test_ground_classification_requires_fresh_telemetry_and_assigned_pad():
    orch, drone, _, _ = monitor('RECOVERY')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0, 0))]
    orch._recovery_assigned_pads = {'u': (50, 0)}
    drone.state.armed = False
    drone.state.relative_altitude_m = 0
    drone.state.local_x_m = 50
    assert orch._recovery_ground_status('u') == 'ON_PAD'
    drone.state.local_x_m = 70
    assert orch._recovery_ground_status('u') == 'OFF_PAD'
    drone.rx_age_s = lambda kind: 1000
    assert orch._recovery_ground_status('u') is None


def test_ground_message_does_not_hide_midair_disarm():
    orch, drone, events, stops = monitor('RECOVERY')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0, 0))]
    orch._flight_integrity_tick()
    drone.iface.landed_state_raw = 1
    drone.state.armed = False
    orch._flight_integrity_tick()
    assert events == [('u', 'UNEXPECTED_DISARM', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']


def test_unknown_arm_state_does_not_prove_recovery():
    orch, drone, _, _ = monitor('RECOVERY')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0, 0))]
    drone.state.armed = None
    drone.state.relative_altitude_m = 0
    assert orch._recovery_ground_status('u') is None


def test_stale_scheduler_landed_state_does_not_hide_disarm():
    from uavx.flight.fleet_safety import RecoveryState
    orch, drone, events, stops = monitor('RECOVERY')
    orch._flight_integrity_tick()
    orch.landing_scheduler = SimpleNamespace(recs={'u': SimpleNamespace(
        state=RecoveryState.LANDED, identity=SimpleNamespace(pad=(0, 0)))})
    drone.state.armed = False
    drone.state.relative_altitude_m = 0
    drone.rx_age_s = lambda kind: 1000
    orch._flight_integrity_tick()
    assert events == [('u', 'UNEXPECTED_DISARM', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']


@pytest.mark.parametrize('commanded,x,alt,raw,expected', [
    (True, 0., 0., 1, False),
    (False, 0., 0., 1, True),
    (True, 10., 0., 1, True),
    (True, 0., 10., 1, True),
    (True, 0., 0., 2, True),
])
def test_rotation_disarm_requires_command_and_fresh_own_pad_ground(commanded, x, alt, raw, expected):
    orch, drone, events, stops = monitor('SEARCH')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0., 0.))]
    orch._flight_integrity_tick()
    if commanded:
        orch._commanded_own_pad_landings = {'u': (0., 0.)}
    drone.state.armed = False
    drone.state.local_x_m = x
    drone.state.relative_altitude_m = alt
    drone.iface.landed_state_raw = raw
    orch._flight_integrity_tick()
    assert bool(events) == expected
    assert bool(stops) == expected
    if expected:
        assert events[0][1] == 'UNEXPECTED_DISARM'

@pytest.mark.parametrize('commanded,x,raw,expected', [
    (True, 0., 1, False), (False, 0., 1, True),
    (True, 10., 1, True), (True, 0., 2, False),
])
def test_armed_touchdown_requires_commanded_own_pad(commanded, x, raw, expected):
    orch, drone, events, stops = monitor('SEARCH')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0., 0.))]
    orch._flight_integrity_tick()
    if commanded:
        orch._commanded_own_pad_landings = {'u': (0., 0.)}
    drone.state.local_x_m = x
    drone.state.relative_altitude_m = 0.
    drone.iface.landed_state_raw = raw
    orch._flight_integrity_tick()
    assert bool(events) == expected
    if expected:
        assert events[0][1] == 'UNEXPECTED_LANDED'


def test_battery_rth_routes_only_active_chain_vehicle():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch._mission_phase = 'SEARCH'
    orch._hop_events_seen = set()
    orch.safety_timeline = {'safety_events': []}
    orch.drones = {'u': SimpleNamespace()}
    orch._guidance_suspended, orch._hop_recovery_required = set(), {}
    orch._active_chain_executor = SimpleNamespace(active=['u'], battery_rotation_requests=set())
    stops = []
    orch._request_stop = lambda *args: stops.append(args)
    orch._hop_safety_event('u', 'BATTERY_RTH_REQUESTED', 'low', True)
    assert orch._active_chain_executor.battery_rotation_requests == {'u'}
    assert not stops and not orch._guidance_suspended
    orch._hop_safety_event('u', 'BATTERY_CRITICAL_BATTERY', 'critical', True)
    assert stops and 'u' in orch._guidance_suspended


def test_commanded_wrong_pad_does_not_hide_disarm():
    orch, drone, events, stops = monitor('SEARCH')
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(0., 0.))]
    orch._flight_integrity_tick()
    orch._commanded_own_pad_landings = {'u': (10., 0.)}
    drone.state.armed = False
    drone.state.local_x_m = 10.
    drone.state.relative_altitude_m = 0.
    drone.iface.landed_state_raw = 1
    orch._flight_integrity_tick()
    assert events == [('u', 'UNEXPECTED_DISARM', True)]
    assert stops == ['SAFETY_RECOVERY_REQUIRED']
