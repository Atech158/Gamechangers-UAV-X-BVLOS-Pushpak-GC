import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

spec = importlib.util.spec_from_file_location('disturbance_lightsim_run', Path(__file__).resolve().parents[3] / 'scripts/disturbance_lightsim_run.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def test_feed_uses_heartbeat_age_and_relay_route(tmp_path):
    supervisor = mod.DisturbanceSupervisor(mod.RecordingControllerStub())
    feed = mod.Feed(tmp_path / 'feed', supervisor)
    relay = SimpleNamespace(gcs_id='GCS_0', max_comm_range_m=200, link_overrides={}, roles={'UAV_1': 'relay'}, connectivity_graph={'UAV_1': {'GCS_0': object()}},
                            find_route_to_gcs=lambda name: None,
                            total_packets_generated=0, delivered_packets_count=0)
    backend = SimpleNamespace(rx_age_s=lambda kind: None, state=SimpleNamespace(connected=True, local_x_m=0, local_y_m=0, local_z_m=0))
    feed.sample(7, {'UAV_1': backend}, SimpleNamespace(relay_manager=relay))
    rows = [json.loads(line) for line in (tmp_path / 'feed').read_text().splitlines()]
    assert rows[0]['last_seen_age'] is None and not rows[0]['fresh'] and rows[0]['is_relay']
    assert rows[1]['isolated_uav'] == 'UAV_1' and not rows[1]['gcs_reachable']
    assert all(r['clock_domain'] == 'sim' and r['evidence_refs'] for r in rows)


def test_due_injection_uses_backend_and_sim_timestamp():
    calls = []
    backend = SimpleNamespace(inject_failure=lambda mode: calls.append(mode))
    supervisor = mod.DisturbanceSupervisor(mod.RecordingControllerStub())
    registry = mod.EvaluatorInjectionRegistry(mod.Injector({'UAV_1': backend}, None), supervisor)
    schedule = [{'event_id': 'f', 'type': 'UAV_FAILURE', 'target': 'UAV_1', 'at_s': 10}]
    mod.apply_due(schedule, 9, registry, None)
    assert not calls
    mod.apply_due(schedule, 10, registry, None)
    assert calls == ['disconnect'] and registry.records['f'].injection_ts == 10
    assert supervisor.store.records['f'].injection_ts == 10


def test_alias_and_outage_are_forwarded_to_manager():
    calls = []
    manager = SimpleNamespace(submit_request=lambda req, swarm, now: (calls.append((req, now)) or SimpleNamespace(status='ACTIVE')))
    backend = SimpleNamespace()
    supervisor = mod.DisturbanceSupervisor(mod.RecordingControllerStub())
    registry = mod.EvaluatorInjectionRegistry(mod.Injector({'ardupilot_iris_gimbal_0': backend}, None), supervisor)
    rows = [{'event_id': 'o', 'type': 'COMMS_OUTAGE', 'target': 'UAV_1', 'at_s': 300, 'duration_s': 60}]
    mod.apply_due(rows, 300, registry, SimpleNamespace(disturbance_manager=manager))
    assert calls[0][0].target == 'ardupilot_iris_gimbal_0'
    assert calls[0][0].params['duration_s'] == 60
    assert registry.records['o'].injection_ts == 300


def test_feed_exposes_recent_lost_route_only(tmp_path):
    supervisor = mod.DisturbanceSupervisor(mod.RecordingControllerStub(), down_count=1)
    feed = mod.Feed(tmp_path / 'feed', supervisor)
    route = ['UAV_1', 'relay', 'GCS_0']
    relay = SimpleNamespace(gcs_id='GCS_0', max_comm_range_m=100, link_overrides={}, roles={},
        connectivity_graph={'UAV_1': {'relay': object()}}, find_route_to_gcs=lambda name: route[:],
        total_packets_generated=0, delivered_packets_count=0)
    backend = SimpleNamespace(rx_age_s=lambda kind: 0, state=SimpleNamespace(connected=True, local_x_m=0, local_y_m=0, local_z_m=0))
    swarm = SimpleNamespace(relay_manager=relay)
    feed.sample(0, {'UAV_1': backend}, swarm)
    route.clear()
    feed.sample(1, {'UAV_1': backend}, swarm)
    feed.sample(5, {'UAV_1': backend}, swarm)
    rows = [json.loads(line) for line in (tmp_path / 'feed').read_text().splitlines() if 'LinkObservation' in line]
    assert rows[1]['prior_route'] == ['UAV_1', 'relay', 'GCS_0']
    assert rows[2]['prior_route'] == []
