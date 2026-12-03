import ast
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from uavx.disturbance.controller_protocol import RecordingControllerStub
from uavx.disturbance.disturbance_manager import DisturbanceManager
from uavx.disturbance.evaluator_injection import EvaluatorInjectionRegistry
from uavx.disturbance.event_store import EventRecord, EventStore
from uavx.disturbance.observations import (HeartbeatObservation, LinkObservation, PdrSample,
    PerceptionObservation, ReportAckObservation, ControllerResult, SafetyOutcome)
from uavx.disturbance.supervisor import DisturbanceSupervisor


def obs(cls, t, **kw):
    return cls(source='test', clock_domain='sim', timestamp=t, **kw)


def test_heartbeat_debounce_lifecycle_and_idempotence():
    c = RecordingControllerStub('accepted'); s = DisturbanceSupervisor(c)
    hb = lambda t, u, fresh: obs(HeartbeatObservation, t, uav_id=u, fresh=fresh, last_seen_age=0)
    for t in range(4): s.observe(hb(t, 'a', False))
    assert not s.active
    s.observe(hb(4, 'a', True))
    for t in (5, 6): s.observe(hb(t, 'a', False))
    assert not s.active
    s.observe(hb(7, 'a', False)); e = s.active['UAV_FAILURE', 'a']
    s.observe(hb(8, 'a', False)); assert len(c.requests) == 1
    s.observe(hb(8, 'b', True))
    for t in (9, 10, 11): s.observe(hb(t, 'b', False))
    assert len(s.active) == 2
    with pytest.raises(ValueError): s.transition(e, 'INJECTED', 12, 'sim')
    req = next(iter(c.requests))
    s.observe(obs(ControllerResult, 12, request_id=req, status='completed', details=('tasks_reassigned',)))
    assert e.state == 'RECOVERED'
    s.observe(hb(13, 'a', False)); assert s.active['UAV_FAILURE', 'a'] is not e


def test_outage_and_controller_paths():
    c = RecordingControllerStub('deferred'); s = DisturbanceSupervisor(c, down_count=1)
    s.observe(obs(LinkObservation, 1, target='link', up=False))
    e = s.active['COMMS_OUTAGE', 'link']; ids = list(c.requests)
    s.observe(obs(ControllerResult, 2, request_id=ids[0], status='rejected'))
    s.observe(obs(ControllerResult, 3, request_id=ids[0], status='accepted', mission_impact={'delay': 2}))
    s.observe(obs(LinkObservation, 4, target='link', up=True))
    assert e.state == 'RESPONDING'
    s.observe(obs(ReportAckObservation, 5, detection_id='x', target='link', gcs_receipt_ts=4, ack_ts=5, buffered_reports_delivered=True))
    assert e.state == 'RECOVERED' and e.response_ts == 3 and e.mission_impact == {'delay': 2}
    s.observe(obs(LinkObservation, 6, target='other', up=False)); other = s.active['COMMS_OUTAGE', 'other']
    rid = next(r for r, event in s.requests.items() if event == other.event_id)
    s.observe(obs(ControllerResult, 7, request_id=rid, status='failed'))
    assert other.state == 'FAILED'


def test_pdr_threshold_hysteresis_and_timeout():
    s = DisturbanceSupervisor(RecordingControllerStub(), timeouts={'PACKET_LOSS': 10})
    p = lambda t, d, g: obs(PdrSample, t, target='x', delivered=d, generated=g)
    assert p(0, 0, 0).pdr is None
    for sample in (p(0, 0, 0), p(1, 1, 9), p(2, 8, 10)): s.observe(sample)
    assert not s.active
    s.observe(p(3, 7, 10)); e = s.active['PACKET_LOSS', 'x']
    s.observe(p(4, 8, 10)); assert e.state == 'DETECTED'
    s.observe(p(5, 9, 10)); assert e.state == 'RECOVERED'
    for typ in ('UAV_FAILURE', 'COMMS_OUTAGE', 'PACKET_LOSS', 'EMERGENCY_TASK'):
        e = s.register_injection(typ, typ, typ, 10, 'sim')
        s.tick(130, 'sim'); assert e.state == 'TIMED_OUT'


def test_emergency_truth_boundary_and_metrics(tmp_path):
    planner = SimpleNamespace(tasks={}, inject_dynamic_poi=Mock())
    orch = SimpleNamespace(planner=planner, relay_manager=SimpleNamespace(roles={}), telemetry_map={})
    manager = DisturbanceManager(tmp_path); c = RecordingControllerStub('accepted'); s = DisturbanceSupervisor(c)
    reg = EvaluatorInjectionRegistry(manager, s)
    bad = {'event_id':'bad', 'type':'EMERGENCY_TASK', 'target':'poi', 'params':{'local_x_m':123, 'local_y_m':456}}
    assert reg.submit(bad, orch, 1, hidden_truth={'x':123,'y':456}).status == 'REJECTED'
    planner.inject_dynamic_poi.assert_not_called()
    e = s.register_injection('em', 'EMERGENCY_TASK', 'poi', 1, 'sim')
    s.observe(obs(PerceptionObservation, 3, detection_id='poi'))
    s.observe(obs(PerceptionObservation, 4, detection_id='poi', verified=True))
    rid = next(iter(c.requests))
    s.observe(obs(ReportAckObservation, 5, detection_id='poi', gcs_receipt_ts=4, ack_ts=5))
    s.observe(obs(ControllerResult, 7, request_id=rid, status='completed', details=('task_served',)))
    row = e.to_dict(); assert (row['detection_latency_s'], row['response_latency_s'], row['recovery_latency_s']) == (2, 1, 4)
    assert row['mission_impact'] is None and row['mission_impact_reason']
    assert '123' not in repr((c.requests, s.state, e))
    with pytest.raises(ValueError): s.transition(e, 'FAILED', 8, 'mission')


def test_safety_store_duplicates_and_jsonl(tmp_path):
    store = EventStore(tmp_path/'events.jsonl'); s = DisturbanceSupervisor(RecordingControllerStub(), store)
    e = s.register_injection('id', 'UAV_FAILURE', 'a', 1, 'sim')
    assert s.register_injection('id', 'UAV_FAILURE', 'b', 2, 'sim') is e
    assert not store.create(EventRecord('id','x','x','observed','sim'))
    assert e.to_dict()['detection_latency_s'] is None
    s.observe(obs(SafetyOutcome, 3, mission_stopped=True))
    assert e.state == 'SAFE_TERMINATED'
    assert json.loads(store.path.read_text().splitlines()[-1])['recovery_status'] == 'SAFE_TERMINATED'


def test_registry_and_overlapping_manager_overrides(tmp_path):
    relay = SimpleNamespace(set_link_override=Mock(), clear_link_override=Mock())
    orch = SimpleNamespace(relay_manager=relay)
    manager = DisturbanceManager(tmp_path); s = DisturbanceSupervisor(RecordingControllerStub())
    registry = EvaluatorInjectionRegistry(manager, s)
    def request(eid, duration):
        return {'event_id':eid, 'type':'COMMS_OUTAGE', 'target':'UAV_1-GCS_0', 'params':{'duration_s':duration}}
    registry.submit(request('one', 5), orch, 1, hidden_truth={'secret':123})
    original = manager.records['one']
    assert registry.submit(request('one', 8), orch, 2).status == 'REJECTED'
    assert manager.records['one'] is original
    registry.submit(request('two', 10), orch, 2)
    manager.tick(6, orch); relay.clear_link_override.assert_not_called()
    manager.tick(12, orch); assert relay.clear_link_override.call_count == 2
    s.observe(obs(LinkObservation, 3, target='UAV_1-GCS_0', up=False))
    s.observe(obs(LinkObservation, 4, target='UAV_1-GCS_0', up=False))
    assert s.store.records['one'].detection_ts == 4
    path = registry.export_report(tmp_path/'report.json')
    report = json.loads(path.read_text()); assert report['events'][0]['injection']['injection_ts'] == 1
    assert report['events'][0]['outcome']['detection_latency_s'] == 3
    assert 'secret' not in repr((s.state, s.store.records, s.controller.requests))


def test_isolated_imports():
    base = Path(__file__).parents[1] / 'disturbance'
    for name in ('supervisor', 'observations', 'controller_protocol', 'event_store', 'evaluator_injection'):
        tree = ast.parse((base / (name + '.py')).read_text())
        for node in ast.walk(tree):
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                names = [a.name for a in node.names] + [getattr(node, 'module', '') or '']
                assert not any(x in n for n in names for x in ('flight', 'ardupilot_interface', 'chain_executor', 'swarm_orchestrator'))


def test_overlapping_injections_keep_separate_observed_outcomes(tmp_path):
    s = DisturbanceSupervisor(RecordingControllerStub(), down_count=1)
    s.observe(obs(LinkObservation, 1, target='a', up=False))
    parent = s.active['COMMS_OUTAGE', 'a']
    child = s.register_injection('injected', 'COMMS_OUTAGE', 'a', 5, 'sim')
    assert child.merged_event_id == parent.event_id
    assert parent.linked_injections == [{'event_id': 'injected', 'injection_ts': 5}]
    s.observe(obs(LinkObservation, 4, target='a', up=False))
    assert child.detection_ts is None
    s.observe(obs(LinkObservation, 6, target='a', up=False))
    assert child.detection_ts == 6 and child.to_dict()['detection_latency_s'] == 1
    s.tick(121, 'sim')
    assert child.state == parent.state == 'TIMED_OUT'


@pytest.mark.parametrize('typ', ['UAV_FAILURE', 'COMMS_OUTAGE', 'PACKET_LOSS'])
def test_timeout_suppresses_persistence_until_clear(typ):
    s = DisturbanceSupervisor(RecordingControllerStub(), stale_count=1, down_count=1, timeouts={typ: 2})
    def sample(t, bad):
        if typ == 'UAV_FAILURE':
            s.observe(obs(HeartbeatObservation, t, uav_id='a', fresh=not bad, last_seen_age=5 if bad else 0))
        elif typ == 'COMMS_OUTAGE':
            s.observe(obs(LinkObservation, t, target='a', up=not bad))
        else:
            s.observe(obs(PdrSample, t, target='a', generated=10, delivered=0 if bad else 10))
    if typ == 'UAV_FAILURE': sample(0, False)
    sample(1, True); e = s.active[typ, 'a']
    s.tick(3, 'sim'); sample(4, True); sample(5, True)
    assert e.state == 'TIMED_OUT' and e.condition_persisted_until == 5
    assert len(s.store.records) == 1
    sample(6, False); sample(7, True)
    assert len(s.store.records) == 2 and s.active[typ, 'a'] is not e


def test_outage_correlation_requires_failed_relay_in_observed_route():
    s = DisturbanceSupervisor(RecordingControllerStub(), stale_count=1, down_count=1)
    s.observe(obs(HeartbeatObservation, 0, uav_id='relay', fresh=True, last_seen_age=0, is_relay=True))
    s.observe(obs(HeartbeatObservation, 1, uav_id='relay', fresh=False, last_seen_age=5, is_relay=False))
    failure = s.active['UAV_FAILURE', 'relay']
    s.observe(obs(LinkObservation, 2, target='a', up=False, prior_route=('a', 'relay', 'GCS'), route_loss_ts=2))
    s.observe(obs(LinkObservation, 2, target='b', up=False, prior_route=('b', 'GCS'), route_loss_ts=2))
    assert s.active['COMMS_OUTAGE', 'a'].cause_event_id == failure.event_id
    assert s.active['COMMS_OUTAGE', 'b'].cause_event_id is None
