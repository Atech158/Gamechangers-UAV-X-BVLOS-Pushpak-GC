from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from uavx.perception.camera_source import FrameReceiver
from uavx.swarm_orchestrator import SwarmOrchestrator


def frame(uav, seq):
    return NS(uav_id=uav, seq=seq, stamp_s=float(seq), topic='camera')


def mission(frames, states):
    drones = {u: NS(state=s, iface=NS(position_time_s=None)) for u, s in states.items()}
    receiver = NS(drain=Mock(return_value=frames), frames_dropped=0)
    service = NS(process_frame=Mock(), update_pose=Mock(), tick=Mock())
    return NS(drones=drones, telemetry_map={}, frame_receiver=receiver, reporting=service,
              camera_router=None, frame_coverage=None, _camera_health=Mock())


def state(alt, armed=False, in_air=False):
    return NS(relative_altitude_m=alt, armed=armed, in_air=in_air)


def test_newest_and_parked_then_airborne_history():
    m = mission([frame('a', 2), frame('a', 1), frame('b', 1)],
                {'a': state(10), 'b': state(0)})
    SwarmOrchestrator._reporting_tick(m)
    assert [c.args[0].seq for c in m.reporting.process_frame.call_args_list] == [2]
    assert m._camera_work_stats == {'dropped_tick': 1, 'skipped_parked': 1}
    m.drones['a'].state.relative_altitude_m = 0
    m.frame_receiver.drain.return_value = [frame('a', 3)]
    SwarmOrchestrator._reporting_tick(m)
    assert m.reporting.process_frame.call_count == 2


def test_budget_drops_and_rotates(monkeypatch):
    import uavx.swarm_orchestrator as mod
    clock = iter([0, 0, .06, .06, 1, 1, 1.06, 1.06])
    monkeypatch.setattr(mod.time, 'monotonic', lambda: next(clock))
    m = mission([frame('a', 1), frame('b', 1)], {'a': state(10), 'b': state(10)})
    SwarmOrchestrator._reporting_tick(m)
    SwarmOrchestrator._reporting_tick(m)
    assert [c.args[0].uav_id for c in m.reporting.process_frame.call_args_list] == ['a', 'b']
    assert m._camera_work_stats['dropped_tick'] == 2


def test_receiver_requires_positive_capacity():
    with pytest.raises(ValueError):
        FrameReceiver(queue_per_uav=0)


def test_receiver_drops_oldest_per_uav_without_socket():
    from uavx.perception.camera_source import encode_frame
    from uavx.perception.camera_pipeline import RawCameraFrame
    def raw(u, n):
        return RawCameraFrame(u, '/c', n, n, 1, 1, 'bgr8', 3, b'abc')
    payload = b''.join(encode_frame(raw(u, n)) for u, n in [('a', 1), ('b', 1), ('a', 2), ('a', 3)])
    class Connection:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def recv(self, n):
            nonlocal payload
            result, payload = payload[:n], payload[n:]
            return result
    rx = FrameReceiver(queue_per_uav=2)
    rx._read_loop(Connection())
    assert [(f.uav_id, f.seq) for f in rx.drain()] == [('a', 2), ('a', 3), ('b', 1)]
    assert rx.frames_dropped == 1
