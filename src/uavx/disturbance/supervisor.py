"""Observation-driven supervisor. Defaults: 3 stale samples, 2 down samples,
PDR < .8 with >= 10 generated packets, recovery >= .9; timeout 120 s.
No simulator truth or flight command dependencies are accepted here.
"""
from collections import defaultdict
from uuid import uuid4
from .observations import (HeartbeatObservation, LinkObservation, PdrSample, PerceptionObservation, ReportAckObservation, ControllerResult, SafetyOutcome)
from .controller_protocol import RecoveryRequest, RequestKind
from .event_store import EventRecord, EventStore

TERMINAL = {'RECOVERED', 'SAFE_TERMINATED', 'FAILED', 'TIMED_OUT'}
TRANSITIONS = {'INJECTED': {'DETECTED', 'SAFE_TERMINATED', 'FAILED', 'TIMED_OUT'}, 'DETECTED': {'RESPONDING', 'RECOVERED', 'SAFE_TERMINATED', 'FAILED', 'TIMED_OUT'}, 'RESPONDING': TERMINAL}

class DisturbanceSupervisor:
    def __init__(self, controller, store=None, *, stale_count=3, down_count=2, pdr_threshold=.8, pdr_min_samples=10, pdr_hysteresis=.1, timeouts=None):
        if stale_count < 1 or down_count < 1 or pdr_min_samples < 1 or not 0 <= pdr_threshold <= 1 or not 0 <= pdr_hysteresis <= 1-pdr_threshold:
            raise ValueError('invalid detector configuration')
        self.controller, self.store = controller, store or EventStore()
        self.stale_count, self.down_count = stale_count, down_count
        self.pdr_threshold, self.pdr_min_samples, self.pdr_hysteresis = pdr_threshold, pdr_min_samples, pdr_hysteresis
        self.timeouts = {t: 120.0 for t in ('UAV_FAILURE', 'COMMS_OUTAGE', 'PACKET_LOSS', 'EMERGENCY_TASK')}
        self.timeouts.update(timeouts or {})
        self.active, self.state, self.requests = {}, {}, {}
        self.fresh = set(); self.stale = defaultdict(int); self.down = defaultdict(int)
        self.suppressed = {}
    def transition(self, event, state, timestamp, clock_domain):
        if clock_domain != event.clock_domain or state not in TRANSITIONS.get(event.state, set()):
            raise ValueError('invalid transition or clock domain')
        if timestamp < event.transition_history[-1]['timestamp']:
            raise ValueError('out of order timestamp')
        event.transition_history.append({'state': state, 'timestamp': timestamp})
        if state == 'DETECTED': event.detection_ts = timestamp
        if state in TERMINAL:
            event.recovery_status = state
            event.recovery_ts = timestamp
            key = (event.type, event.target)
            if self.active.get(key) is event:
                self.active.pop(key)
                if state == 'TIMED_OUT' and event.detection_ts is not None and event.type in ('UAV_FAILURE', 'COMMS_OUTAGE', 'PACKET_LOSS'):
                    self.suppressed[(event.clock_domain, *key)] = event
                for link in event.linked_injections:
                    child = self.store.records[link['event_id']]
                    if state in TRANSITIONS.get(child.state, set()) and timestamp >= child.transition_history[-1]['timestamp']:
                        self.transition(child, state, timestamp, clock_domain)
        self.store.append(event)
    def register_injection(self, event_id, event_type, target, timestamp, clock_domain):
        if event_id in self.store.records:
            return self.store.records[event_id]
        key = (event_type, target)
        parent = self.active.get(key)
        if parent and parent.clock_domain != clock_domain: raise ValueError('clock domain mismatch')
        e = EventRecord(event_id, event_type, target, 'injected', clock_domain, injection_ts=timestamp, transition_history=[{'state':'INJECTED','timestamp':timestamp}])
        if not self.store.create(e): return self.store.records[event_id]
        self.state[e.event_id] = {}
        if parent:
            e.merged_event_id = parent.event_id
            parent.linked_injections.append({'event_id': event_id, 'injection_ts': timestamp})
            self.store.append(parent); self.store.append(e)
        else:
            self.active[key] = e
        return e
    def _detect(self, typ, target, o):
        key = (typ, target); e = self.active.get(key)
        suppressed = self.suppressed.get((o.clock_domain, typ, target))
        if suppressed is not None:
            suppressed.condition_persisted_until = o.timestamp
            self.store.append(suppressed)
            return None
        if e is None:
            e = EventRecord(str(uuid4()), typ, target, 'observed', o.clock_domain, detection_ts=o.timestamp, transition_history=[{'state':'DETECTED','timestamp':o.timestamp}])
            self.store.create(e); self.active[key] = e; self.state[e.event_id] = {}
        elif e.clock_domain != o.clock_domain: raise ValueError('clock domain mismatch')
        elif e.state == 'INJECTED' and o.timestamp >= e.injection_ts: self.transition(e, 'DETECTED', o.timestamp, o.clock_domain)
        for link in e.linked_injections:
            child = self.store.records[link['event_id']]
            if child.state == 'INJECTED' and o.timestamp >= child.injection_ts:
                self.transition(child, 'DETECTED', o.timestamp, o.clock_domain)
                child.evidence_refs = list(dict.fromkeys(child.evidence_refs + list(o.evidence_refs)))
                self.store.append(child)
        e.evidence_refs = list(dict.fromkeys(e.evidence_refs + list(o.evidence_refs)))
        self.store.append(e)
        return e
    def _request(self, e, kind, o):
        rid = e.event_id + ':' + kind.value
        if rid in self.requests: return
        req = RecoveryRequest(e.event_id, rid, kind, e.target, 'observed disturbance', tuple(o.evidence_refs), o.timestamp)
        self.requests[rid] = e.event_id
        decision = self.controller.submit_request(req)
        self._result(e, decision.status, o.timestamp, o.clock_domain, decision.evidence_refs, (), None)
    def _result(self, e, status, ts, clock, refs, details, impact):
        status = status.lower()
        if status not in {'accepted','rejected','deferred','completed','failed'}: raise ValueError('invalid controller status')
        if clock != e.clock_domain: raise ValueError('clock domain mismatch')
        e.evidence_refs = list(dict.fromkeys(e.evidence_refs + list(refs)))
        if impact is not None: e.mission_impact, e.mission_impact_reason = impact, None
        if status == 'accepted' and e.response_ts is None:
            e.response_ts = ts
            if e.state == 'DETECTED': self.transition(e, 'RESPONDING', ts, clock)
        if status == 'completed': self.state[e.event_id].update({x: True for x in details})
        if status == 'failed' and e.state not in TERMINAL: self.transition(e, 'FAILED', ts, clock)
        self.store.append(e)
    def _maybe_recover(self, e, o):
        s = self.state[e.event_id]
        ok = (e.type == 'UAV_FAILURE' and s.get('tasks_reassigned') and (not s.get('relay') or (s.get('relay_reassigned') and s.get('connectivity')))) or (e.type == 'COMMS_OUTAGE' and s.get('restored') and s.get('reports_delivered')) or (e.type == 'PACKET_LOSS' and s.get('pdr_restored')) or (e.type == 'EMERGENCY_TASK' and s.get('verified') and s.get('ack') and s.get('task_served'))
        if ok and e.state in ('DETECTED', 'RESPONDING'): self.transition(e, 'RECOVERED', o.timestamp, o.clock_domain)
    def observe(self, o):
        if isinstance(o, SafetyOutcome):
            if o.mission_stopped:
                for e in list(self.active.values()):
                    if e.clock_domain == o.clock_domain: self.transition(e, 'SAFE_TERMINATED', o.timestamp, o.clock_domain)
            return
        if isinstance(o, ControllerResult):
            eid = self.requests.get(o.request_id)
            if eid is None: raise ValueError('unknown request')
            e = self.store.records[eid]
            if e.state in TERMINAL: return
            self._result(e, o.status, o.timestamp, o.clock_domain, o.evidence_refs, o.details, o.mission_impact); self._maybe_recover(e, o); return
        if isinstance(o, HeartbeatObservation):
            key = (o.clock_domain, o.uav_id)
            if o.fresh:
                self.fresh.add(key); self.stale[key] = 0
                self.suppressed.pop((o.clock_domain, 'UAV_FAILURE', o.uav_id), None)
                e = self.active.get(('UAV_FAILURE', o.uav_id))
                if e: self.state[e.event_id]['connectivity'] = True; self._maybe_recover(e, o)
            elif key in self.fresh:
                self.stale[key] += 1
                if self.stale[key] >= self.stale_count:
                    e = self._detect('UAV_FAILURE', o.uav_id, o)
                    if e is None or e.state == 'INJECTED': return
                    self.state[e.event_id]['relay'] = o.is_relay
                    self._request(e, RequestKind.REASSIGN_TASKS, o)
                    if o.is_relay: self._request(e, RequestKind.REPLACE_RELAY_OR_REROUTE, o)
        elif isinstance(o, LinkObservation):
            key = (o.clock_domain, o.target)
            down = not o.up or o.isolated_uav is not None or o.gcs_reachable is False
            if down:
                self.down[key] += 1
                if self.down[key] >= self.down_count:
                    e = self._detect('COMMS_OUTAGE', o.target, o)
                    if e is None or e.state == 'INJECTED': return
                    if (e.origin == 'observed' and not e.cause_event_id and o.route_loss_ts is not None
                            and e.detection_ts >= o.route_loss_ts):
                        for node in o.prior_route:
                            cause = self.active.get(('UAV_FAILURE', node)) or self.suppressed.get((o.clock_domain, 'UAV_FAILURE', node))
                            if node != o.target and cause and cause.clock_domain == o.clock_domain:
                                e.cause_event_id = cause.event_id; self.store.append(e); break
                    self.state[e.event_id]['restored'] = False
                    self._request(e, RequestKind.REPLACE_RELAY_OR_REROUTE, o); self._request(e, RequestKind.BUFFER_AND_RETRY_REPORTS, o)
            else:
                self.down[key] = 0; self.suppressed.pop((o.clock_domain, 'COMMS_OUTAGE', o.target), None); e = self.active.get(('COMMS_OUTAGE', o.target))
                if e:
                    if e.clock_domain != o.clock_domain: raise ValueError('clock domain mismatch')
                    self.state[e.event_id].update(restored=True, reports_delivered=o.buffered_reports_delivered or self.state[e.event_id].get('reports_delivered', False)); self._maybe_recover(e, o)
        elif isinstance(o, PdrSample):
            p = o.pdr
            if p is None or o.generated < self.pdr_min_samples: return
            e = self.active.get(('PACKET_LOSS', o.target))
            if p < self.pdr_threshold:
                e = self._detect('PACKET_LOSS', o.target, o)
                if e is not None and e.state != 'INJECTED': self._request(e, RequestKind.BUFFER_AND_RETRY_REPORTS, o)
            elif p >= self.pdr_threshold + self.pdr_hysteresis:
                self.suppressed.pop((o.clock_domain, 'PACKET_LOSS', o.target), None)
                if not e: return
                if e.clock_domain != o.clock_domain: raise ValueError('clock domain mismatch')
                self.state[e.event_id]['pdr_restored'] = True; self._maybe_recover(e, o)
        elif isinstance(o, PerceptionObservation):
            e = self._detect('EMERGENCY_TASK', o.detection_id, o)
            if o.verified and e.state != 'INJECTED':
                self.state[e.event_id]['verified'] = True; self._request(e, RequestKind.PRIORITISE_EMERGENCY_TASK, o); self._maybe_recover(e, o)
        elif isinstance(o, ReportAckObservation):
            if o.gcs_receipt_ts is None or o.ack_ts is None or not o.gcs_receipt_ts <= o.ack_ts <= o.timestamp: return
            e = self.active.get(('EMERGENCY_TASK', o.detection_id))
            if e:
                if e.clock_domain != o.clock_domain: raise ValueError('clock domain mismatch')
                self.state[e.event_id]['ack'] = True; self._maybe_recover(e, o)
            e = self.active.get(('COMMS_OUTAGE', o.target))
            if e and o.buffered_reports_delivered:
                if e.clock_domain != o.clock_domain: raise ValueError('clock domain mismatch')
                self.state[e.event_id]['reports_delivered'] = True; self._maybe_recover(e, o)
    def tick(self, timestamp, clock_domain):
        events = list(self.active.values()) + [e for e in self.store.records.values()
            if e.merged_event_id and e.state not in TERMINAL]
        for e in events:
            if e.state not in TERMINAL and e.clock_domain == clock_domain and timestamp >= e.transition_history[0]['timestamp'] + self.timeouts[e.type]:
                self.transition(e, 'TIMED_OUT', timestamp, clock_domain)
