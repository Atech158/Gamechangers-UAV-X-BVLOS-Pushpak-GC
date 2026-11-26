"""Deterministic offline fault inputs; never connects to a vehicle or starts a simulator."""
from dataclasses import dataclass
from types import SimpleNamespace

from uavx.perception.camera_pipeline import RawCameraFrame


def telemetry(sysid=2, component=1, kind="HEARTBEAT", **fields):
    """MAVLink-shaped message for a scripted connection's recv_match."""
    class Message(SimpleNamespace):
        def get_type(self): return kind
        def get_srcSystem(self): return sysid
        def get_srcComponent(self): return component
    return Message(**fields)


def stale_battery(age_s=31.0):
    return {"pct": 80, "raw": 80, "age_s": age_s}


def drop_link(relay, a, b):
    relay.set_link_override(a, b, loss_rate=1.0, is_connected=False)


def restore_link(relay, a, b):
    relay.clear_link_override(a, b)


def delay_ack_delivery_until(deadline_s, clock):
    """Drop evidence before deadline via ReportLink's public message_filter hook.

    ACKs are immediate in the model; this delays evidence and hence the ACK, not the ACK itself.
    """
    return lambda message, destination: "DROP" if message.kind == "EVIDENCE" and clock() < deadline_s else None


def camera_frame(uav_id="u1", topic="/u1/camera", seq=1, stamp_s=1.0):
    return RawCameraFrame(uav_id, topic, seq, stamp_s, 1, 1, "rgb8", 3, b"\0\0\0")


@dataclass
class FakeWall:
    now: float = 0.0
    def __call__(self): return self.now
    def advance(self, seconds): self.now += seconds


def lost_frames(router, wall, seconds):
    wall.advance(seconds)
    return router.status("u1")


def degraded_rtf(monitor, wall_s=10.0, sim_s=0.1):
    monitor.update(0.0, 0.0, 0.0)
    return monitor.update(wall_s, sim_s, 0.0)


def frozen_clock(monitor, wall_s):
    return monitor.update(wall_s, 0.0, wall_s)
