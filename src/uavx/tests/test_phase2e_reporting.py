"""
Phase 2E: detection-to-GCS reporting, from synthetic frames to GCS receipt. Mocked: the radio is a hop model, so the
latencies here are consequences of the model's assumptions, not measurements of any radio.
"""

import json
import math
import time

import numpy as np
import pytest

from uavx.config import load_mission_config
from uavx.relay.relay_manager import LinkQuality, RelayManager
from uavx.reporting.evidence import EvidenceStore, verify_blob
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting.link import ReportLink, ReportLinkConfig
from uavx.reporting.service import DetectionReportingService
from uavx.reporting_contract import (
    ClockSource, EvidenceReference, ReportPacketCreated, ReportStatus, SimStamp, TargetDetection,
)
from uavx.tests.test_phase2d_compliance import VALIDATION_CONFIG
from uavx.tests.test_phase2e_camera_pipeline import frame_of, pose_at, render

CLOCK = ClockSource.WORLD_SIM
GCS = (-365.0, 0.0, 1.5)
EXTENT = (-250.0, 250.0, -250.0, 250.0)


def relay_manager():
    return RelayManager(load_mission_config(VALIDATION_CONFIG))


def stamp(t, node="uav"):
    return SimStamp(t, CLOCK, node)


def packet(marker=3, t=100.0, uav="U1", blob=b"evidence-bytes"):
    detection_id = f"D{marker}"
    import hashlib
    evidence = EvidenceReference(f"E{marker}", detection_id, f"O{marker}", hashlib.sha256(blob).hexdigest(), f"mem://{marker}", len(blob))
    detection = TargetDetection(detection_id, f"O{marker}", uav, marker, stamp(t), (1.0, 2.0), 0.9)
    return ReportPacket(ReportPacketCreated(f"R{marker}", detection_id, evidence.evidence_id, stamp(t), uav), detection, evidence), blob


class Net:
    def __init__(self, positions, config=None, message_filter=None, tmp=None, deadline=10.0):
        self.relay = relay_manager()
        self.gcs_node = self.relay.gcs_id
        self.pos = dict(positions)
        self.gcs = GcsReportReceiver(CLOCK, tmp, self.gcs_node, deadline)
        self.link = ReportLink(self.relay, self.gcs, lambda: self.pos, GCS, config or ReportLinkConfig(), CLOCK,
                               message_filter=message_filter)
        self.t = 100.0

    def run(self, seconds, step=0.05):
        for _ in range(int(seconds / step)):
            self.t += step
            self.link.tick(self.t)

    def summary(self):
        return self.gcs.summary(self.link.all_packets, self.t)


# ---------------------------------------------------------------- GCS receiver: receipts and rules
def test_report_alone_is_not_compliant():
    gcs = GcsReportReceiver(CLOCK)
    p, _ = packet()
    gcs.on_report(p, 101.0)
    assert gcs.timing_for(p, 102.0).status == ReportStatus.EVIDENCE_MISSING
    assert gcs.summary([p], 102.0)["compliant"] is False


def test_report_and_verified_evidence_stop_the_clock_at_evidence_arrival():
    gcs = GcsReportReceiver(CLOCK)
    p, blob = packet()
    gcs.on_report(p, 101.0)
    assert gcs.on_evidence(p.packet_id, blob, 103.5)
    timing = gcs.timing_for(p, 104.0)
    assert timing.status == ReportStatus.WITHIN_DEADLINE and timing.latency_s == pytest.approx(3.5)
    assert p.packet_id in gcs.acks


def test_deadline_is_inclusive_and_late_is_late():
    gcs = GcsReportReceiver(CLOCK)
    p, blob = packet()
    gcs.on_report(p, 101.0)
    gcs.on_evidence(p.packet_id, blob, 110.0)
    assert gcs.timing_for(p, 200.0).status == ReportStatus.WITHIN_DEADLINE
    gcs2 = GcsReportReceiver(CLOCK)
    gcs2.on_report(p, 101.0)
    gcs2.on_evidence(p.packet_id, blob, 110.01)
    timing = gcs2.timing_for(p, 200.0)
    assert timing.status == ReportStatus.LATE and timing.latency_s == pytest.approx(10.01)
    assert gcs2.summary([p], 200.0)["compliant"] is False


def test_corrupted_evidence_fails_integrity_and_earns_nothing():
    gcs = GcsReportReceiver(CLOCK)
    p, blob = packet()
    gcs.on_report(p, 101.0)
    assert not gcs.on_evidence(p.packet_id, b"X" + blob[1:], 102.0)
    assert gcs.integrity_failures == 1 and not gcs.is_confirmed(p.packet_id)
    assert gcs.timing_for(p, 103.0).status == ReportStatus.EVIDENCE_MISSING
    assert p.packet_id not in gcs.acks


def test_missing_evidence_blob_fails_integrity():
    gcs = GcsReportReceiver(CLOCK)
    p, _ = packet()
    gcs.on_report(p, 101.0)
    assert not gcs.on_evidence(p.packet_id, None, 102.0)
    assert gcs.integrity_failures == 1


def test_evidence_that_overtakes_its_report_is_held_then_verified():
    gcs = GcsReportReceiver(CLOCK)
    p, blob = packet()
    assert not gcs.on_evidence(p.packet_id, blob, 101.0)
    gcs.on_report(p, 102.0)
    assert gcs.is_confirmed(p.packet_id)
    assert gcs.timing_for(p, 103.0).latency_s == pytest.approx(2.0)      # counted when the GCS could use both


def test_duplicates_are_counted_and_do_not_move_the_first_receipt():
    gcs = GcsReportReceiver(CLOCK)
    p, blob = packet()
    gcs.on_report(p, 101.0)
    gcs.on_evidence(p.packet_id, blob, 102.0)
    gcs.on_report(p, 105.0)
    gcs.on_evidence(p.packet_id, blob, 106.0)
    assert (gcs.duplicate_reports, gcs.duplicate_evidence) == (1, 1)
    assert gcs.timing_for(p, 107.0).latency_s == pytest.approx(2.0)


def test_second_detection_of_a_known_marker_is_flagged():
    gcs = GcsReportReceiver(CLOCK)
    a, _ = packet(marker=3, uav="U1")
    b_detection = TargetDetection("D3b", "O3b", "U2", 3, stamp(101.0), (1.0, 2.0), 0.9)
    b = ReportPacket(ReportPacketCreated("R3b", "D3b", "E3b", stamp(101.0), "U2"), b_detection, a.evidence)
    gcs.on_report(a, 101.0)
    gcs.on_report(b, 102.0)
    assert gcs.duplicate_target_reports == 1


def test_lost_report_counts_against_compliance_at_the_gcs_summary():
    gcs = GcsReportReceiver(CLOCK)
    p, _ = packet()
    pending = gcs.summary([p], 105.0)
    assert pending["status_counts"]["PENDING"] == 1 and pending["compliant"] is False
    lost = gcs.summary([p], 111.0)
    assert lost["status_counts"]["LATE"] == 1 and lost["compliant"] is False and lost["latency_max_s"] is None


def test_no_reports_means_not_measured_rather_than_compliant():
    assert GcsReportReceiver(CLOCK).summary([], 100.0)["compliant"] is None


def test_mixed_clocks_are_rejected_not_subtracted():
    gcs = GcsReportReceiver(ClockSource.WORLD_SIM)
    blob = b"x"
    p, blob = packet(blob=blob)
    gcs.reference = ClockSource.GPS_TIME        # the GCS stamping on a different clock than the detection
    gcs.on_report(p, 101.0)
    gcs.on_evidence(p.packet_id, blob, 102.0)
    assert gcs.timing_for(p, None).status == ReportStatus.INVALID_TIMELINE


def test_evidence_store_writes_a_verifiable_image_and_sidecar(tmp_path):
    store = EvidenceStore(tmp_path)
    ref, blob = store.save("D1", "O1", np.zeros((48, 64, 3), np.uint8), {"marker_id": 4})
    assert verify_blob(blob, ref.sha256) and not verify_blob(blob + b"x", ref.sha256) and not verify_blob(None, ref.sha256)
    assert (tmp_path / "D1.jpg").read_bytes() == blob and ref.size_bytes == len(blob)
    assert json.loads((tmp_path / "D1.json").read_text())["marker_id"] == 4


# ---------------------------------------------------------------- link: range and hops
def test_direct_delivery_within_range():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.link.max_hop_m <= 100.0 and net.link.range_violations == 0


def test_out_of_range_uav_has_no_route_and_holds_the_report():
    net = Net({"U1": (-200.0, 0.0, 20.0)})           # 165 m from the GCS: legacy routing allows this, the radio does not
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(5.0)
    assert not net.gcs.reports and net.link.hops == [] and net.link.store_and_carry_ticks > 0
    assert net.link.stats()["undelivered_at_source"] == 1


def test_carrying_back_into_range_delivers_and_records_the_true_latency():
    net = Net({"U1": (-200.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(6.0)
    net.pos["U1"] = (-300.0, 0.0, 20.0)
    net.run(1.0)
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.WITHIN_DEADLINE and 6.0 < timing.latency_s < 7.5


def test_disconnected_relay_carries_both_parts_until_it_reaches_gcs():
    net = Net({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(2.0)
    assert not net.gcs.is_confirmed(p.packet_id)
    assert [(h.from_node, h.to_node) for h in net.link.hops] == [("U1", "R1")] * 2
    assert p.packet_id in net.link._packets
    net.pos["R1"] = (-300.0, 0.0, 20.0)
    net.run(2.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert all(h.range_m <= 100.0 for h in net.link.hops)
    assert net.link.stats()["undelivered_at_source"] == 1  # no return route for an ACK


def test_partial_relay_obeys_outage_and_does_not_cycle():
    net = Net({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0)})
    net.relay.set_link_override("U1", "R1", loss_rate=1.0, is_connected=False)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(2.0)
    assert not net.link.hops
    net.relay.clear_link_override("U1", "R1")
    net.run(2.0)
    net.pos["U1"] = (-250.0, 0.0, 20.0)  # now nearer the GCS; it was already visited
    net.run(2.0)
    assert len(net.link.hops) == 2 and not net.gcs.is_confirmed(p.packet_id)


def test_failed_carrier_does_not_block_source_retry():
    net = Net({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert len(net.link.hops) == 2
    net.relay.failed_nodes.add("R1")
    net.pos["U1"] = (-300.0, 0.0, 20.0)
    net.run(6.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.link.stats()["acknowledged"] == 1


def test_lost_report_is_retried_while_evidence_waits_at_carrier():
    net = Net({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.link._queues["U1"].popleft()  # model a lost report, with evidence still in flight
    net.run(5.0)
    assert net.link.resends_total == 1
    assert len(net.link._queues["R1"]) == 2
    net.pos["R1"] = (-300.0, 0.0, 20.0)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)


def test_report_after_early_evidence_acknowledges_only_after_verification():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.link._queues["U1"].rotate(1)  # evidence reaches the receiver first
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.link.stats()["acknowledged"] == 1


def test_ack_requires_reverse_direction_connectivity():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    net.relay.link_overrides[(net.gcs_node, "U1")] = LinkQuality(1.0, 10.0, -120.0, False, 0.0)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.link.stats()["acknowledged"] == 0
    assert p.packet_id in net.link._packets


def test_carrying_too_long_is_late_however_fast_the_final_hop():
    net = Net({"U1": (-200.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(12.0)
    net.pos["U1"] = (-300.0, 0.0, 20.0)
    net.run(1.0)
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.LATE and timing.latency_s > 10.0


@pytest.mark.parametrize("positions,hops", [
    ({"U1": (-190.0, 0.0, 20.0), "R1": (-280.0, 0.0, 20.0)}, 2),
    ({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0), "R2": (-280.0, 0.0, 20.0)}, 3),
])
def test_multi_hop_delivery_through_relays(positions, hops):
    net = Net(positions)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(5.0)
    assert net.gcs.is_confirmed(p.packet_id)
    evidence_hops = [h for h in net.link.hops if h.packet_id == p.packet_id]
    assert len(evidence_hops) == hops * 2                  # report and evidence each travel the chain
    assert all(h.range_m <= 100.0 for h in net.link.hops) and net.link.range_violations == 0
    assert evidence_hops[-1].to_node == net.relay.gcs_id


def test_relay_chain_with_a_gap_does_not_bridge_it():
    net = Net({"U1": (-90.0, 0.0, 20.0), "R1": (-280.0, 0.0, 20.0)})    # 190 m between them
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(3.0)
    assert not net.gcs.reports and all(h.from_node != "U1" for h in net.link.hops)


def test_official_range_setting_is_honoured_at_fifty_metres():
    position = {"U1": (-300.0, 0.0, 20.0)}          # 68 m away: inside 100 m, outside the official file's 50 m
    near, far = Net(position), Net(position, ReportLinkConfig(max_range_m=50.0))
    for net in (near, far):
        p, blob = packet()
        net.link.submit(p, blob, net.t)
        net.run(1.0)
    assert near.gcs.reports and not far.gcs.reports


def test_range_lost_during_a_transfer_aborts_the_hop_and_it_is_not_credited():
    slow = ReportLinkConfig(bandwidth_bytes_per_s=1000.0)
    net = Net({"U1": (-300.0, 0.0, 20.0)}, slow)
    p, blob = packet(blob=b"x" * 3000)
    net.link.submit(p, blob, net.t)
    net.run(0.5)
    net.pos["U1"] = (-200.0, 0.0, 20.0)
    net.run(1.0)
    assert net.link.hop_aborts >= 1 and not net.gcs.reports
    net.pos["U1"] = (-300.0, 0.0, 20.0)
    net.run(6.0)
    assert net.gcs.is_confirmed(p.packet_id)


def test_degraded_link_during_transfer_aborts_before_receipt():
    net = Net({"U1": (-300.0, 0.0, 20.0)}, ReportLinkConfig(bandwidth_bytes_per_s=1000.0))
    p, blob = packet(blob=b"x" * 3000)
    net.link.submit(p, blob, net.t)
    net.run(0.5)
    net.relay.set_link_override("U1", net.gcs_node, loss_rate=0.9, is_connected=True)
    net.run(2.0)
    assert net.link.hop_aborts >= 1 and not net.gcs.reports


def test_outage_from_the_disturbance_layer_stops_reports_until_cleared():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    net.relay.set_link_override("U1", net.relay.gcs_id, loss_rate=1.0, is_connected=False)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(3.0)
    assert not net.gcs.reports
    net.relay.clear_all_link_overrides()
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)


def test_an_override_cannot_stretch_the_radio_range():
    net = Net({"U1": (-100.0, 0.0, 20.0)})
    net.relay.set_link_override("U1", net.relay.gcs_id, loss_rate=0.0, is_connected=True, distance_m=50.0)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(2.0)
    assert not net.gcs.reports


def test_failed_relay_is_routed_around_when_possible():
    net = Net({"U1": (-190.0, 0.0, 20.0), "R1": (-280.0, 0.0, 20.0), "R2": (-280.0, 5.0, 20.0)})
    net.relay.failed_nodes.add("R1")
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(3.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert all("R1" not in (h.from_node, h.to_node) for h in net.link.hops)


def test_legacy_route_finder_is_unchanged_but_strict_mode_is_not_fooled():
    relay = relay_manager()
    far = LinkQuality(0.0, 10.0, -60.0, True, distance_m=400.0)
    relay.connectivity_graph = {"U1": {relay.gcs_id: far}}
    assert relay.find_route_to_gcs("U1") == ["U1", relay.gcs_id]              # the documented legacy behaviour
    assert relay.find_route_to_gcs("U1", max_range_m=100.0) is None


# ---------------------------------------------------------------- link: faults
def fault_once(kind, message_kind, faults):
    def apply(message, node):
        if message.kind == message_kind and faults["left"] > 0:
            faults["left"] -= 1
            return kind
        return None
    return apply


def test_corrupted_evidence_in_transit_is_refused_then_resent_and_delivered():
    faults = {"left": 1}
    net = Net({"U1": (-300.0, 0.0, 20.0)}, message_filter=fault_once("CORRUPT", "EVIDENCE", faults))
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(2.0)
    assert net.gcs.integrity_failures == 1 and net.gcs.is_confirmed(p.packet_id)
    assert net.link.resends_total == 1 and net.gcs.timing_for(p, net.t).status == ReportStatus.WITHIN_DEADLINE


@pytest.mark.parametrize("message_kind", ["REPORT", "EVIDENCE"])
def test_dropped_message_is_resent_after_the_timeout(message_kind):
    faults = {"left": 1}
    net = Net({"U1": (-300.0, 0.0, 20.0)}, message_filter=fault_once("DROP", message_kind, faults))
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(3.0)
    assert not net.gcs.is_confirmed(p.packet_id)
    net.run(3.0)
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.WITHIN_DEADLINE and timing.latency_s > net.link.config.ack_timeout_s


def test_evidence_that_never_arrives_is_never_compliant():
    net = Net({"U1": (-300.0, 0.0, 20.0)}, message_filter=lambda m, n: "DROP" if m.kind == "EVIDENCE" else None)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(30.0)
    assert net.gcs.reports and not net.gcs.is_confirmed(p.packet_id)
    assert net.gcs.timing_for(p, net.t).status == ReportStatus.LATE
    assert net.link.resends_total <= net.link.config.max_resends


def test_lossy_link_eventually_delivers_and_counts_losses():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    net.relay.set_link_override("U1", net.relay.gcs_id, loss_rate=0.5)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(40.0)
    assert net.gcs.is_confirmed(p.packet_id)


def test_resends_stop_once_acknowledged():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(20.0)
    assert net.link.resends_total == 0 and net.link.stats()["undelivered_at_source"] == 0


@pytest.mark.parametrize("bandwidth,hops,meets", [(250_000.0, 1, True), (250_000.0, 6, True), (10_000.0, 1, True),
                                                   (10_000.0, 6, False)])
def test_latency_budget_depends_on_the_assumed_bandwidth_and_hop_count(bandwidth, hops, meets):
    """This sets out the assumption's effect on an 80 kB image. It does not establish any real radio's performance."""
    x = -365.0
    positions = {}
    for i in range(hops):
        x += 90.0
        positions[f"N{hops - i}"] = (x, 0.0, 20.0)
    net = Net(positions, ReportLinkConfig(bandwidth_bytes_per_s=bandwidth, ack_timeout_s=60.0))
    p, blob = packet(blob=b"x" * 80_000, uav="N1")
    net.link.submit(p, blob, net.t)
    net.run(120.0, step=0.1)
    timing = net.gcs.timing_for(p, net.t)
    assert (timing.status == ReportStatus.WITHIN_DEADLINE) is meets


def test_no_wall_clock_in_the_measurement(monkeypatch):
    """The report's timing must be unaffected by wall time, however slowly the simulation runs."""
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    monkeypatch.setattr(time, "time", lambda: pytest.fail("wall clock read"))
    monkeypatch.setattr(time, "monotonic", lambda: pytest.fail("wall clock read"))
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.timing_for(p, net.t).status == ReportStatus.WITHIN_DEADLINE


# ---------------------------------------------------------------- whole path on synthetic frames
class Mission:
    def __init__(self, tmp_path, positions=None, config=None, message_filter=None):
        self.relay = relay_manager()
        self.positions = positions or {"U1": (-300.0, 10.0, 20.0)}
        self.service = DetectionReportingService(self.relay, lambda: self.positions, GCS, tmp_path, EXTENT, config,
                                                 message_filter=message_filter)
        self.t = 100.0
        self.seq = 0

    def step(self, plates, uav="U1", pose=None, n=1):
        pose = pose or pose_at(x=self.positions[uav][0], y=self.positions[uav][1], z=self.positions[uav][2])
        image = render(pose, plates)
        for _ in range(n):
            self.t += 0.1
            self.seq += 1
            self.service.update_pose(uav, pose_at(pose.z, pose.x, pose.y, pose.yaw_deg, self.t))
            self.service.process_frame(frame_of(image, self.seq, self.t, uav))
            self.service.tick()


def test_frame_to_gcs_end_to_end(tmp_path):
    mission = Mission(tmp_path)
    mission.step([(4, -292.0, 18.0)], n=10)
    summary = mission.service.summary()
    block = summary["detection_to_gcs"]
    assert block["reports_created"] == 1 and block["compliant"] is True
    assert 0.0 < block["latency_max_s"] < 1.0
    target = mission.service.registry.targets[4]
    assert target.source == "CAMERA" and target.reporting_state.value == "GCS_CONFIRMED"
    assert math.dist(target.estimated_enu, (-292.0, 18.0)) < 0.5
    mission.service.close()
    uav_image = next((tmp_path / "evidence_uav").glob("*.jpg"))
    gcs_image = next((tmp_path / "evidence_gcs").glob("*.jpg"))
    assert uav_image.read_bytes() == gcs_image.read_bytes()
    sidecar = json.loads(uav_image.with_suffix(".json").read_text())
    assert sidecar["marker_id"] == 4 and sidecar["frame_stamp_s"] > 100.0
    events = [json.loads(line)["event"] for line in (tmp_path / "reporting_events.jsonl").read_text().splitlines()]
    for needed in ("TargetDetection", "EvidenceReference", "ReportPacketCreated", "PacketHop", "GcsReceipt", "GcsAcknowledgement"):
        assert needed in events
    assert json.loads((tmp_path / "reporting_summary.json").read_text())["detection_to_gcs"]["compliant"] is True


def test_repeated_sightings_create_one_report(tmp_path):
    mission = Mission(tmp_path)
    mission.step([(4, -292.0, 18.0)], n=30)
    assert len(mission.service.link.all_packets) == 1
    assert mission.service.registry.targets[4].sightings > 10


def test_uav_out_of_range_detects_but_stays_honestly_uncompliant(tmp_path):
    mission = Mission(tmp_path, positions={"U1": (-200.0, 10.0, 20.0)})
    mission.step([(4, -192.0, 18.0)], n=120)
    block = mission.service.summary()["detection_to_gcs"]
    assert block["reports_created"] == 1 and block["compliant"] is False
    assert block["status_counts"]["LATE"] == 1 and block["latency_max_s"] is None
    assert mission.service.registry.targets[4].reporting_state.value == "REPORT_SENT"


def test_corrupted_evidence_end_to_end_recovers(tmp_path):
    faults = {"left": 1}
    mission = Mission(tmp_path, message_filter=fault_once("CORRUPT", "EVIDENCE", faults))
    mission.step([(4, -292.0, 18.0)], n=20)
    block = mission.service.summary()["detection_to_gcs"]
    assert block["integrity_failures"] == 1 and block["compliant"] is True


def test_a_marker_that_appears_later_in_a_surveyed_area_is_flagged(tmp_path):
    mission = Mission(tmp_path)
    mission.service.coverage = type(mission.service.coverage)((-400.0, 250.0, -250.0, 250.0), 25.0)
    mission.step([], n=80)                   # 8 simulated seconds looking at empty ground
    mission.step([(7, -292.0, 18.0)], n=5)
    target = mission.service.registry.targets[7]
    assert target.area_previously_surveyed is True
    assert target.detected_at_s > 108.0


def test_multi_uav_detections_of_one_marker_are_one_target(tmp_path):
    mission = Mission(tmp_path, positions={"U1": (-300.0, 10.0, 20.0), "U2": (-285.0, 10.0, 20.0)})
    mission.step([(4, -292.0, 18.0)], uav="U1", n=4)
    mission.step([(4, -292.0, 18.0)], uav="U2", n=4)
    target = mission.service.registry.targets[4]
    assert sorted(target.observers) == ["U1", "U2"] and len(mission.service.link.all_packets) == 1
