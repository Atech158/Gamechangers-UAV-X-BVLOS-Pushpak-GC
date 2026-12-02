"""
P1.7 focused offline contract: multihop report delivery to the GCS within 10 simulated seconds.

Covers the card's named blockers directly: one hop, multiple hops, a broken/out-of-range link FAILing honestly,
a late packet FAILing honestly, store-and-forward surviving a missing relay without crediting delivery early,
confirmation-to-GCS latency under 10 sim-s when connected, the direct-GCS radius being a cutoff separate from
inter-UAV R_COMM, the GCS acknowledgement being hop-traced (not modelled as instant) and isolated/late ACKs
FAILing honestly, and that this evidence path is `uavx.reporting.link.ReportLink` / `GcsReportReceiver`, never
RelayManager's legacy SwarmPacket/`route_packets_tick` pipeline (550 m exceptions, synthetic ACKs).

No simulator is started here. Everything runs on the `ReportLink`/`GcsReportReceiver` model directly, exactly like
`test_phase2e_reporting.py`, whose `Net` harness this mirrors.
"""

import hashlib

from uavx.config import load_mission_config
from uavx.relay.relay_manager import LinkQuality, RelayManager
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting.link import ReportLink, ReportLinkConfig
from uavx.reporting_contract import ClockSource, EvidenceReference, ReportPacketCreated, ReportStatus, SimStamp, TargetDetection
from uavx.tests.test_phase2d_compliance import VALIDATION_CONFIG

CLOCK = ClockSource.WORLD_SIM
GCS = (-365.0, 0.0, 1.5)


def relay_manager():
    return RelayManager(load_mission_config(VALIDATION_CONFIG))


def stamp(t, node="uav"):
    return SimStamp(t, CLOCK, node)


def packet(marker=5, t=100.0, uav="U1", blob=b"evidence-bytes"):
    detection_id = f"D{marker}"
    evidence = EvidenceReference(f"E{marker}", detection_id, f"O{marker}", hashlib.sha256(blob).hexdigest(),
                                 f"mem://{marker}", len(blob))
    detection = TargetDetection(detection_id, f"O{marker}", uav, marker, stamp(t), (1.0, 2.0), 0.9)
    return ReportPacket(ReportPacketCreated(f"R{marker}", detection_id, evidence.evidence_id, stamp(t), uav),
                        detection, evidence), blob


class Net:
    def __init__(self, positions, config=None, gcs_position=GCS, deadline=10.0):
        self.relay = relay_manager()
        self.gcs_node = self.relay.gcs_id
        self.pos = dict(positions)
        self.gcs = GcsReportReceiver(CLOCK, None, self.gcs_node, deadline)
        self.link = ReportLink(self.relay, self.gcs, lambda: self.pos, gcs_position, config or ReportLinkConfig(), CLOCK)
        self.t = 100.0

    def run(self, seconds, step=0.05):
        for _ in range(int(seconds / step)):
            self.t += step
            self.link.tick(self.t)


# ---------------------------------------------------------------- one hop / multiple hops
def test_one_hop_delivery_is_traced_and_well_within_ten_seconds():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert [(h.from_node, h.to_node) for h in net.link.hops] == [("U1", net.gcs_node)] * 2
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.WITHIN_DEADLINE and timing.latency_s < 10.0


def test_multi_hop_relay_delivery_traces_every_hop_to_the_gcs():
    net = Net({"U1": (-190.0, 0.0, 20.0), "R1": (-280.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(5.0)
    assert net.gcs.is_confirmed(p.packet_id)
    hops = [(h.from_node, h.to_node) for h in net.link.hops]
    assert ("U1", "R1") in hops and ("R1", net.gcs_node) in hops
    assert net.link.range_violations == 0
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.WITHIN_DEADLINE


# ---------------------------------------------------------------- honest FAIL cases
def test_isolated_uav_never_delivers_and_is_never_falsely_credited():
    net = Net({"U1": (-200.0, 0.0, 20.0)})   # ~202 m from GCS: beyond the 100 m radio model
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(5.0)
    assert not net.gcs.reports
    assert net.link.hops == []
    assert net.link.stats()["undelivered_at_source"] == 1
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.PENDING          # never falsely WITHIN_DEADLINE or LATE-as-delivered


def test_late_packet_is_honestly_late_not_silently_compliant():
    net = Net({"U1": (-200.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(12.0)                      # stuck out of range past the 10 s deadline
    net.pos["U1"] = (-300.0, 0.0, 20.0)   # now carried back into range
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.LATE and timing.latency_s > 10.0


# ---------------------------------------------------------------- store-and-forward
def test_store_and_forward_survives_a_missing_relay_without_crediting_early():
    net = Net({"U1": (-100.0, 0.0, 20.0), "R1": (-190.0, 0.0, 20.0)})   # R1 175 m from GCS: too far itself
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(2.0)
    # Custody moved to R1 (store-and-carry), but the GCS has nothing yet: an internal queue accepting the
    # packet must never be credited as delivery.
    assert not net.gcs.reports
    assert p.packet_id in net.link._packets
    net.relay.failed_nodes.add("R1")       # the relay now disappears entirely
    net.run(3.0)
    assert not net.gcs.reports              # still honestly undelivered; nothing silently recovers it
    net.relay.failed_nodes.discard("R1")
    net.pos["R1"] = (-300.0, 0.0, 20.0)     # the relay carries it the rest of the way itself
    net.run(2.0)
    assert net.gcs.is_confirmed(p.packet_id)


# ---------------------------------------------------------------- direct-GCS radius vs inter-UAV R_COMM
def test_direct_gcs_radius_is_a_separate_tighter_cutoff_than_uav_to_uav_r_comm():
    """
    U1 is 82 m from the GCS: inside R_COMM (100 m) but outside a configured 20 m direct-GCS radius, so it must
    not deliver directly even though a UAV-UAV hop at that same distance would be fine. R1 sits 19 m from the
    GCS (inside the GCS radius) and 75 m from U1 (inside R_COMM): once positioned, the relay closes the gap.
    """
    config = ReportLinkConfig(max_range_m=100.0, gcs_range_m=20.0)
    direct = Net({"U1": (-285.0, 0.0, 20.0)}, config)
    p, blob = packet()
    direct.link.submit(p, blob, direct.t)
    direct.run(2.0)
    assert not direct.gcs.reports and direct.link.stats()["gcs_range_m"] == 20.0

    relayed = Net({"U1": (-285.0, 0.0, 20.0), "R1": (-360.0, 0.0, 20.0)}, config)
    p2, blob2 = packet(marker=6)
    relayed.link.submit(p2, blob2, relayed.t)
    relayed.run(3.0)
    assert relayed.gcs.is_confirmed(p2.packet_id)
    last_hop = [h for h in relayed.link.hops if h.to_node == relayed.gcs_node][0]
    assert last_hop.range_m <= 20.0
    first_hop = [h for h in relayed.link.hops if h.from_node == "U1"][0]
    assert 20.0 < first_hop.range_m <= 100.0        # only valid because it is a UAV-UAV hop, not a GCS hop


def test_gcs_range_defaults_to_max_range_when_not_configured_separately():
    """Every existing caller that never set `gcs_range_m` keeps exactly its old, single-cutoff behaviour."""
    net = Net({"U1": (-285.0, 0.0, 20.0)}, ReportLinkConfig(max_range_m=100.0))
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)            # 82 m direct hop is fine when there is one cutoff only
    assert net.link.stats()["gcs_range_m"] == 100.0


# ---------------------------------------------------------------- actual GCS ACK: hop-traced, not modelled instant
def test_ack_is_hop_traced_and_tracked_separately_from_report_evidence():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    stats = net.link.stats()
    assert stats["acknowledged"] == 1
    assert stats["ack_hops"] >= 1
    assert net.link.ack_hops and all(h.packet_id == p.packet_id for h in net.link.ack_hops)
    # The ACK's own hop(s) must never be mistaken for, or inflate, report/evidence delivery evidence.
    assert not any(h in net.link.hops for h in net.link.ack_hops)
    assert len(net.link.hops) == 2                      # exactly REPORT + EVIDENCE, nothing else


def test_isolated_ack_fails_honestly_even_though_the_report_itself_is_compliant():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    # Asymmetric: only the GCS -> U1 (reverse/ACK) direction breaks. Forward delivery is unaffected.
    net.relay.link_overrides[(net.gcs_node, "U1")] = LinkQuality(1.0, 10.0, -120.0, False, 0.0)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    # The report itself is still correctly credited and on time; only the ACK - a separate concern - fails.
    assert net.gcs.is_confirmed(p.packet_id)
    timing = net.gcs.timing_for(p, net.t)
    assert timing.status == ReportStatus.WITHIN_DEADLINE
    stats = net.link.stats()
    assert stats["acknowledged"] == 0 and stats["ack_hops"] == 0
    assert p.packet_id in net.link._packets             # never falsely marked acknowledged


# ---------------------------------------------------------------- this card's evidence path, not the legacy relay packets
def test_card_evidence_path_is_reportlink_not_the_legacy_relay_packet_queue():
    """
    DetectionReportingService (this card's path) wires ReportLink + GcsReportReceiver. RelayManager is reused only
    for its graph router (find_route_to_gcs/link_overrides/failed_nodes); a successful marker-evidence delivery
    must never touch RelayManager's own legacy SwarmPacket bookkeeping (route_packets_tick/550 m relay exception/
    synthetic end-to-end ACKs - see RelayManager.find_route_to_gcs's docstring), since that pipeline is not valid
    evidence for this card.
    """
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    assert isinstance(net.link, ReportLink)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.relay.pending_packets == [] and net.relay.delivered_packets == []
    assert net.relay.gcs_acked_packet_ids == set()


def test_tick_reuses_graph_and_rebuilds_after_position_change():
    from unittest.mock import patch
    net = Net({f'U{i}': (-300.0, float(i), 20.0) for i in range(14)})
    for i in range(14):
        p, blob = packet(marker=i, uav=f'U{i}')
        net.link.submit(p, blob, net.t)
    with patch.object(net.link, '_distance', wraps=net.link._distance) as distance:
        net.link.tick(net.t)
        # 15 nodes: exactly one directed graph, rather than one per queued report.
        assert distance.call_count == 15 * 14
    net.pos['U0'] = (10000., 0., 20.)
    graph = net.link._graph(net.link._positions())
    assert not graph['U0'][net.gcs_node].is_connected
