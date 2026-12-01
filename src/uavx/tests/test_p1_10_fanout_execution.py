"""Offline kinematic fan-out search and recovery checks."""
import asyncio
import json
import math
import pytest
import time

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_p1_10_official_geometry import official_manifest
from uavx.tests.test_phase2g_3_camera_e2e import kin  # noqa: F401
from uavx.tests.test_phase2f_1c0_safety import at_phase
from uavx.tests.test_phase2f_multi_uav import FleetFakeBackend


@pytest.mark.parametrize('battery_interrupt', [False, True])
def test_fanout_search_smoke_kinematic(kin, tmp_path, battery_interrupt, monkeypatch):
    cfg = load_mission_config('config/p1_10_smoke_minimal.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.perception.camera_pipeline_enabled = not battery_interrupt
    cfg.mission.time_step_s = .05
    cfg.flight_backend.search_sweep.update(hold_sim_s=1, safety_tick_wall_s=.05,
                                           recovery_confirm_wall_s=.3, wait_timeout_wall_s=30,
                                           min_leg_timeout_wall_s=60)
    cfg.search.fleet_reservation_retry_wall_s = .05
    manifest = official_manifest(3)
    for v in manifest['vehicles']:
        east, north = v['spawn']['enu'][:2]
        lat = -35.389138 + north / 111318.84502145034
        v['spawn']['geo'] = [lat, 149.219188 + east / (111318.84502145034 * math.cos(math.radians((lat - 35.389138) / 2)))]
        v['capabilities'] = {'sensors': [{'id': 'camera', 'kind': 'camera.rgb',
                                          'mount': 'gimbal_static', 'pitch_down_deg': 90,
                                          'ros': {'topic': f"/{v['name']}/gimbal_cam/image_raw"}}]}
    if not battery_interrupt:
        # In-memory camera transport avoids sockets; images and detector are the
        # same synthetic camera and real ArUco pipeline used by the e2e fake.
        import uavx.swarm_orchestrator as orch_mod
        from uavx.perception.camera_pipeline import RawCameraFrame
        from uavx.tests.test_phase2e_camera_pipeline import pose_at, render
        class MemoryFrames:
            def __init__(self, port):
                self.frames_received = self.frames_dropped = self.seq = 0
            def start(self):
                pass
            def stop(self):
                pass
            def drain(self):
                frames = []
                for drone in FleetFakeBackend.instances:
                    state = drone.state
                    if state.relative_altitude_m < 3:
                        continue
                    sim = drone.sim_time_s
                    pose = pose_at(state.relative_altitude_m, state.local_x_m, state.local_y_m, state.yaw_deg, sim)
                    # Marker 3 sits on ardupilot_iris_gimbal_0's first lane (config/p1_10_smoke_minimal.yaml
                    # search_sweep.extent), a planted POI for this test only, never a production result.
                    image = render(pose, [(3, -577.75, -10.0)])
                    self.seq += 1
                    frames.append(RawCameraFrame(drone.uav_id, f'/{drone.uav_id}/gimbal_cam/image_raw', self.seq,
                                                 sim - 7.3, 640, 480, 'rgb8', 640 * 3, image.tobytes()))
                self.frames_received += len(frames)
                return frames
        monkeypatch.setattr(orch_mod, 'FrameReceiver', MemoryFrames)
    orch = SwarmOrchestrator(cfg, sim_mode='sitl', is_smoke_test=True,
                             custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=manifest)
    if not battery_interrupt:
        # Feed a synthetic report into the real in-memory radio model while the
        # planned relay is on station. This exercises routing, not a camera.
        from uavx.reporting.gcs_receiver import GcsReportReceiver
        from uavx.reporting.link import ReportLink, ReportLinkConfig
        from uavx.tests.test_phase2e_reporting import CLOCK, packet
        from uavx.reporting_contract import ClockSource
        receiver = GcsReportReceiver(ClockSource.WORLD_SIM)
        link = ReportLink(orch.relay_manager, receiver, orch._reporting_positions,
                          (-615., 0., 1.5), ReportLinkConfig(max_range_m=100, gcs_range_m=20), CLOCK)
        start = time.monotonic()
        sent = []
        original_check = orch._deadline_check
        def tick_report():
            original_check()
            now = 100 + 5 * (time.monotonic() - start)
            if orch._mission_phase == 'SEARCH':
                positions = orch._reporting_positions()
                relay = 'ardupilot_iris_gimbal_2'
                source = 'ardupilot_iris_gimbal_1'
                station = orch.fleet_frame_routes['relay_plan'].stations[0].position
                if not sent and relay in positions and source in positions and math.dist(positions[relay], station) < 3:
                    report, blob = packet(marker=19, t=now, uav=source)
                    link.submit(report, blob, now)
                    sent.append(report.packet_id)
                link.tick(now)
        orch._deadline_check = tick_report
    if battery_interrupt:
        def flight_search_started():
            return any(f.uav_id.endswith('_0') and sum(c[0] == 'goto_location' for c in f.calls) >= 3
                       for f in FleetFakeBackend.instances)
        def trigger(_):
            next(f for f in FleetFakeBackend.instances if f.uav_id.endswith('_0')).state.battery_percentage = 19.0
        fired = at_phase(orch, 'SEARCH', trigger, flight_search_started)
    summary = asyncio.run(orch.run(max_duration_s=600))
    recovery_events = orch.safety_timeline['fanout_recovery']['events']
    first_leg = next(i for i, event in enumerate(recovery_events) if event['event'] == 'LEG_STARTED')
    held = {event['uav'] for event in recovery_events[:first_leg]
            if event['event'] in ('HOLD_SENT', 'HOLD_REACHED')}
    assert held == {vehicle.name for vehicle in orch.fleet_identities}
    if battery_interrupt:
        assert fired
        assert orch._termination_reason == 'SAFETY_RECOVERY_REQUIRED'
        assert any(event['kind'].startswith('BATTERY_') for event in orch.safety_timeline['safety_events'])
        events = orch.safety_timeline['fanout_recovery']['events']
        landed = [e['uav'] for e in events if e['event'] == 'LANDED_DISARMED']
        assert len(landed) == 3 and len(set(landed)) == 3
        assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
        assert orch.safety_timeline['recovery_status'] == 'DISARMED_ATTENTION_REQUIRED'
        assert not orch.safety_timeline['airborne_after_recovery']
        return
    assert orch._termination_reason == 'SEARCH_COMPLETE', (orch._termination_reason, orch.safety_timeline, orch.search_result)
    assert orch.safety_timeline['fanout_search_gate']['passed']
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
    assert orch.safety_timeline['recovery_status'] == 'CONFIRMED_LANDED_DISARMED'
    assert all(leg['outcome'] == 'COMPLETE' for leg in orch.search_result['legs'].values())
    assert all(leg['outcome'] == 'ON_STATION' for leg in orch.search_result['relay']['legs'].values())
    assert sent and receiver.is_confirmed(sent[0])
    assert any(h.from_node == 'ardupilot_iris_gimbal_2' and h.to_node == orch.relay_manager.gcs_id
               for h in link.hops)
    assert summary.detection_to_gcs['detection_to_gcs']['reports_created'] >= 1
    events = [json.loads(line) for line in (tmp_path / 'run/reporting/reporting_events.jsonl').read_text().splitlines()]
    assert any(e['event'] == 'TargetDetection' and e['marker_id'] == 3 for e in events)
    assert any(e['event'] == 'PacketHop' and e['from_node'] == 'ardupilot_iris_gimbal_2'
               and e['to_node'] == orch.relay_manager.gcs_id for e in events)
    assert any(e['event'] == 'GcsReceipt' and e['evidence_received'] for e in events)
    assert not any(event['kind'] == 'SEPARATION' for event in orch.safety_timeline['safety_events'])


def test_fanin_proof_has_reverse_order_and_transit_queue(tmp_path):
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert orch._run_fleet_preflight() == []
    plan = orch.fanin_plan
    assert list(plan.order) == [n for n, _ in sorted(orch.fanout_schedule.items(),
                                                      key=lambda item: item[1].order, reverse=True)]
    assert plan.minimum_holder_clearance_m >= plan.required_m
    assert plan.queue_wait_s[plan.order[1]] > 30
    assert orch.safety_timeline['fanout_fanin']['full_return_to_holds'] == 'passed'


def test_full_return_proof_warns_and_continues_inside_hold_disk(caplog):
    import pytest
    from uavx.flight.fanout_recovery import validate_return_to_holds
    routes = {'a': [(0, 0), (0, 5), (0, 0)], 'b': [(15, 0), (15, 5), (15, 0)]}
    assert validate_return_to_holds(routes, 22)
    assert 'full holding return clearance 15.00 m' in caplog.text


def test_fanin_refusal_warns_and_continues_preflight(tmp_path, monkeypatch, caplog):
    import uavx.flight.fanout_recovery as recovery
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    def reject(*args, **kwargs):
        raise ValueError('injected obstructed recovery')
    monkeypatch.setattr(recovery, 'plan_fanin', reject)
    assert not orch._run_fleet_preflight()
    assert 'fan-in: injected obstructed recovery' in caplog.text
    assert orch.fleet_frame_routes is not None and orch.fanin_plan is None
    assert not orch.safety_timeline['fanout_fanin']['passed']


def test_holding_gate_refuses_missing_aircraft_and_guard_fault(tmp_path):
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert not orch._run_fleet_preflight()
    orch._staged_live_guard = lambda: 'stale position'
    assert orch._fanout_holding_gate() == 'stale position'
    orch._staged_live_guard = lambda: None
    del orch.drones[orch.fanin_plan.order[0]]
    assert 'commandable telemetry required' in orch._fanout_holding_gate()


def test_fanin_proof_warns_and_continues_through_waiting_holder(tmp_path, caplog):
    from dataclasses import replace
    from uavx.flight.fanout_launch import TimedPoint, Trajectory
    from uavx.flight.fanout_recovery import plan_fanin
    from uavx.flight.staged_departure import StoppingBudget
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert not orch._run_fleet_preflight()
    schedule = dict(orch.fanout_schedule)
    mover, other = orch.fanin_plan.order[:2]
    entry = schedule[mover]
    points = list(entry.trajectory.points)
    points[-1] = TimedPoint(points[-1].time_s, schedule[other].trajectory.points[-1].position)
    schedule[mover] = replace(entry, trajectory=Trajectory(mover, entry.role, 'collision', tuple(points)))
    c = orch.fleet_safety_cfg
    budget = StoppingBudget(c.a_min_mps2, c.processing_delay_s, c.command_response_latency_s,
                            c.position_uncertainty_m, c.tracking_error_m)
    plan = plan_fanin(schedule, orch.fleet_identities, orch.parked_identities, orch.config.safety.geofence,
                      speed_mps=4.8, r_safe_m=20, position_error_m=c.position_error_m, budget=budget,
                      telemetry_age_s=c.telemetry_age_max_s, hold_drift_m=c.hold_drift_m)
    assert mover in plan.routes
    assert 'fan-in holder clearance' in caplog.text


def test_fanin_warns_for_unmonitored_parked_aircraft(tmp_path, caplog):
    from types import SimpleNamespace
    cfg = load_mission_config('config/p1_10_smoke_minimal.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    orch = SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=official_manifest(4),
                             uavsim_vehicles='1,2,3', custom_log_dir=str(tmp_path / 'run'))
    for v in orch.fleet_identities:
        orch.drones[v.name] = SimpleNamespace(state=SimpleNamespace(battery_percentage=100., armed=False, in_air=False),
                                              iface=SimpleNamespace(_target_system=v.sysid))
    orch.fleet_connection_verified = True
    assert not orch._run_fleet_preflight()
    assert 'fan-in: parked-aircraft telemetry during fan-in is not proved' in caplog.text
    assert orch.fanin_plan is None and orch.fleet_frame_routes is not None


def test_holding_gate_rejects_vertical_motion(tmp_path):
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert not orch._run_fleet_preflight()
    orch._staged_live_guard = lambda: None
    orch._commandable = lambda *args, **kwargs: (True, '')
    for name in orch.fanin_plan.order:
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = orch.staged_holding_points[name]
        state.relative_altitude_m = orch.altitude_plan.altitude(name)
        state.armed, state.velocity_ned = True, (0., 0., 0.)
    orch.drones[orch.fanin_plan.order[0]].state.velocity_ned = (0., 0., -2.)
    assert 'holding point not confirmed' in orch._fanout_holding_gate()
