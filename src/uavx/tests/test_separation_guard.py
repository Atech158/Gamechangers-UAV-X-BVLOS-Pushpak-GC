"""Offline finite-acceleration exercises for the live guard."""
import math
from pathlib import Path
import pytest
from uavx.config import SafetyConfig
from uavx.flight.separation_guards import LiveUavState, get_guard

DT = .1
RESULTS = []


def state(i, p, v, protected=False):
    return LiveUavState(str(i), i, *p, (v[1], v[0], -v[2]), True, True, protected=protected)


def run_case(name, positions, velocities, steps=200):
    guard = get_guard('brake_backoff')
    p = [list(x) for x in positions]
    v = [list(x) for x in velocities]
    initial = repr(positions)
    minimum = float('inf')
    for step in range(steps):
        states = [state(i+1, q, v[i]) for i, q in enumerate(p)]
        commands = guard.evaluate(states, step*DT)
        for i in range(len(p)):
            for j in range(i):
                minimum = min(minimum, math.dist(p[i], p[j]))
            c = commands.get(str(i+1))
            if c:
                direction = [c.x-p[i][0], c.y-p[i][1], c.z-p[i][2]]
                norm = math.sqrt(sum(x*x for x in direction))
                target = [5*x/norm for x in direction] if c.command == 'BACKOFF' and norm else [0., 0., 0.]
                dv = [target[k]-v[i][k] for k in range(3)]
                mag = math.sqrt(sum(x*x for x in dv))
                if mag:
                    v[i] = [v[i][k]+dv[k]*min(1, 2.5*DT/mag) for k in range(3)]
        for i in range(len(p)):
            p[i] = [p[i][k]+v[i][k]*DT for k in range(3)]
    count = sum(e.command == 'INTERVENE' for e in guard.log)
    RESULTS.append((name, initial, repr(velocities), minimum, count, 'PASS' if minimum >= 20 and count else 'FAIL'))
    Path('/tmp/uxd22-sep-guard').mkdir(parents=True, exist_ok=True)
    with open('/tmp/uxd22-sep-guard/TEST_TABLE.md', 'w') as f:
        f.write('| Scenario | Initial geometry (m) | Initial velocities ENU (m/s) | Minimum separation (m) | Interventions | Result |\n|---|---|---|---:|---:|---|\n')
        for row in RESULTS:
            f.write('| ' + ' | '.join(f'{x:.2f}' if isinstance(x, float) else str(x) for x in row) + ' |\n')
    assert count > 0
    if name in ("head-on", "crossing", "overtaking"):
        assert count == 1  # no release/re-trigger chatter while the conflict persists
    assert minimum >= 20


@pytest.mark.parametrize('name,positions,velocities,steps', [
    ('head-on', [(-60,0,20),(60,0,20)], [(5,0,0),(-5,0,0)], 200),
    ('crossing', [(-60,0,20),(0,-60,20)], [(5,0,0),(0,5,0)], 200),
    ('overtaking', [(0,0,20),(-70,0,20)], [(1,0,0),(5,0,0)], 300),
    ('cluster', [(100*math.cos(i*2*math.pi/10),100*math.sin(i*2*math.pi/10),20) for i in range(10)], [(-5*math.cos(i*2*math.pi/10),-5*math.sin(i*2*math.pi/10),0) for i in range(10)], 250),
])
def test_kinematics(name, positions, velocities, steps):
    run_case(name, positions, velocities, steps)


def test_none_and_config():
    assert SafetyConfig().separation_guard == 'none'
    assert SafetyConfig(separation_guard='brake_backoff').separation_guard == 'brake_backoff'
    with pytest.raises(ValueError): SafetyConfig(separation_guard='bad')
    with pytest.raises(ValueError): SafetyConfig(separation_guard='brake_backoff', max_flight_speed_mps=6)
    assert not get_guard('none').evaluate([state(1,(0,0,20),(5,0,0)),state(2,(10,0,20),(-5,0,0))], 0)


def test_hysteresis_and_precedence():
    g = get_guard('brake_backoff')
    def check(distance, speed=0, protected=False):
        return g.evaluate([state(1,(0,0,20),(0,0,0)), state(2,(distance,0,20),(speed,0,0),protected)], 0)
    assert '2' in check(21)
    assert '2' in check(25)
    assert not check(27)
    assert [e.command for e in g.log].count('RESUME') == 1
    assert '1' in check(21, protected=True)
    assert '2' not in check(21, protected=True)


def test_hook_dispatch_and_failsafe_ownership():
    import asyncio
    from types import SimpleNamespace
    from uavx.flight.command_delivery import CommandLedger, Owner
    from uavx.swarm_orchestrator import SwarmOrchestrator
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = SimpleNamespace(safety=SafetyConfig(separation_guard='brake_backoff'))
    orch.separation_guard = get_guard('brake_backoff')
    orch.fleet_identities = [SimpleNamespace(name='1', sysid=1), SimpleNamespace(name='2', sysid=2)]
    def telemetry(x):
        return SimpleNamespace(local_x_m=x, local_y_m=0, relative_altitude_m=20,
                               velocity_ned=(0, 0, 0), armed=True)
    orch.drones = {u: SimpleNamespace(state=telemetry(x)) for u, x in [('1', 0), ('2', 21)]}
    orch.telemetry_map = {u: d.state for u, d in orch.drones.items()}
    orch.command_ledger = CommandLedger()
    orch.command_ledger.claim('2', Owner.FAILSAFE)
    orch._hop_recovery_required = {}
    orch._hop_emergency_landing = {}
    orch.vehicle_outcomes = {}
    orch._mission_phase = 'LEG'
    calls = []
    async def dispatch(*args): calls.append(args)
    orch._dispatch = dispatch
    asyncio.run(orch._separation_guard_tick(0))
    assert len(calls) == 1 and calls[0][0] == '1'
    assert calls[0][1] == 'goto_location' and calls[0][2] == Owner.SEPARATION_GUARD
    orch.command_ledger.claim('1', Owner.EMERGENCY)
    calls.clear()
    asyncio.run(orch._separation_guard_tick(1))
    assert not calls


def test_closing_at_release_distance_stays_latched():
    guard = get_guard('brake_backoff')
    assert guard.evaluate([state(1,(0,0,20),(0,0,0)), state(2,(21,0,20),(0,0,0))], 0)
    assert guard.evaluate([state(1,(0,0,20),(0,0,0)), state(2,(27,0,20),(-1,0,0))], 1)
    assert not guard.evaluate([state(1,(0,0,20),(0,0,0)), state(2,(27,0,20),(1,0,0))], 2)
