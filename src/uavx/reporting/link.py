"""
Report transport from a detecting UAV to the GCS, hop by hop, in simulated time.

UAVSim has no radio: its MAVLink ports work at any distance. The stack has to enforce range itself, so this is a MODEL of
a radio network, not a real one. Its results show what the reporting logic does under stated assumptions, and bandwidth
is one of them, because no official figure exists. Treat bandwidth-derived latency accordingly.

Routing reuses RelayManager's graph search, with a strict range limit, and honours its link overrides and failed nodes.
Without an end-to-end route, a message can move to a closer reachable carrier, then wait for that carrier to connect.
"""

from __future__ import annotations

import logging
import math
import random
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from uavx.relay.relay_manager import LinkQuality, RelayManager
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting_contract import ClockSource, PacketHop, SimStamp

logger = logging.getLogger(__name__)

Position = Tuple[float, float, float]
REPORT_BYTES = 1024           # the report's metadata, as a nominal size


@dataclass(frozen=True)
class ReportLinkConfig:
    max_range_m: float = 100.0
    bandwidth_bytes_per_s: float = 250_000.0  # ASSUMPTION per hop, shared per transmitting node. No official figure
    hop_latency_s: float = 0.02               # ASSUMPTION
    ack_timeout_s: float = 4.0                # simulated seconds before the source resends
    max_resends: int = 5


@dataclass
class _Message:
    kind: str                     # REPORT or EVIDENCE
    packet_id: str
    size_bytes: int
    blob: Optional[bytes] = None
    packet: Optional[ReportPacket] = None
    route_taken: Optional[List[str]] = None


@dataclass
class _Transfer:
    message: _Message
    to_node: str
    started_s: float
    finish_s: float


class ReportLink:
    def __init__(self, relay: RelayManager, gcs: GcsReportReceiver, positions: Callable[[], Dict[str, Position]],
                 gcs_position: Position, config: Optional[ReportLinkConfig] = None, reference: ClockSource = ClockSource.WORLD_SIM,
                 event_sink: Optional[Callable[[str, Any], None]] = None, seed: int = 0,
                 message_filter: Optional[Callable[[_Message, str], Optional[str]]] = None,
                 ack_channel: Optional[Callable[[str, float], Optional[float]]] = None):
        self.relay = relay
        self.gcs = gcs
        self.positions = positions
        self.gcs_position = gcs_position
        self.config = config or ReportLinkConfig()
        self.reference = reference
        self._emit = event_sink or (lambda kind, event: None)
        self._rng = random.Random(seed)
        # Fault hook for tests: returns "DROP" or "CORRUPT" to apply to a message about to be delivered.
        self._filter = message_filter
        # Return delay in simulated seconds, or None to lose this ACK.
        self._ack_channel = ack_channel or (lambda packet_id, now_s: 0.0)
        self._pending_acks: List[Tuple[float, str]] = []
        self._queues: Dict[str, Deque[_Message]] = {}
        self._active: Dict[str, _Transfer] = {}
        self._packets: Dict[str, Tuple[ReportPacket, bytes, str]] = {}   # at the source, until acknowledged
        self._sent_at: Dict[str, float] = {}
        self._resends: Dict[str, int] = {}
        self._acked: Dict[str, float] = {}
        self.all_packets: List[ReportPacket] = []
        self.hops: List[PacketHop] = []
        self.hop_aborts = 0
        self.lost_in_transit = 0
        self.resends_total = 0
        self.max_hop_m = 0.0
        self.range_violations = 0     # must stay 0: asserted against every completed hop
        self.store_and_carry_ticks = 0

    # ------------------------------------------------------------------ geometry
    def _positions(self) -> Dict[str, Position]:
        nodes = dict(self.positions())
        nodes[self.relay.gcs_id] = self.gcs_position
        return nodes

    @staticmethod
    def _distance(a: Position, b: Position) -> float:
        return math.dist(a, b)

    def _graph(self, nodes: Dict[str, Position]) -> Dict[str, Dict[str, LinkQuality]]:
        """Links from true geometry, overlaid with the relay layer's disturbance overrides."""
        graph: Dict[str, Dict[str, LinkQuality]] = {n: {} for n in nodes}
        for a, pa in nodes.items():
            for b, pb in nodes.items():
                if a == b:
                    continue
                distance = self._distance(pa, pb)
                override = self.relay.link_overrides.get((a, b))
                if override is not None:
                    # An outage or loss applies, but an override's nominal distance cannot extend the radio's range.
                    graph[a][b] = LinkQuality(override.loss_rate, override.latency_ms, override.rssi_dbm,
                                              override.is_connected, distance)
                else:
                    graph[a][b] = LinkQuality(0.0, self.config.hop_latency_s * 1000.0, -60.0, True, distance)
        return graph

    def _route_from(self, node: str, nodes: Dict[str, Position]) -> Optional[List[str]]:
        return self.relay.find_route_to_gcs(node, graph=self._graph(nodes), max_range_m=self.config.max_range_m)

    # ------------------------------------------------------------------ sending
    def submit(self, packet: ReportPacket, blob: bytes, now_s: float) -> None:
        """The source keeps both until the GCS acknowledges them."""
        source = packet.created.source_uav
        self.all_packets.append(packet)
        self._packets[packet.packet_id] = (packet, blob, source)
        self._emit("ReportPacketCreated", packet.created)
        self._enqueue_both(packet, blob, source, now_s)

    def _enqueue_both(self, packet: ReportPacket, blob: bytes, source: str, now_s: float) -> None:
        queue = self._queues.setdefault(source, deque())
        queue.append(_Message("REPORT", packet.packet_id, REPORT_BYTES, packet=packet))
        queue.append(_Message("EVIDENCE", packet.packet_id, len(blob), blob=blob))
        self._sent_at[packet.packet_id] = now_s

    # ------------------------------------------------------------------ one tick of simulated time
    def tick(self, now_s: float) -> None:
        nodes = self._positions()
        self._deliver_acks(now_s, nodes)
        self._finish_or_abort_transfers(now_s, nodes)
        self._start_transfers(now_s, nodes)
        self._resend_unacknowledged(now_s)

    def _finish_or_abort_transfers(self, now_s: float, nodes: Dict[str, Position]) -> None:
        for sender, transfer in list(self._active.items()):
            if sender not in nodes or transfer.to_node not in nodes:
                del self._active[sender]
                self.hop_aborts += 1
                self._queues.setdefault(sender, deque()).appendleft(transfer.message)
                continue
            link = self._graph(nodes)[sender][transfer.to_node]
            failed = sender in self.relay.failed_nodes or transfer.to_node in self.relay.failed_nodes
            if failed or not link.is_connected or link.loss_rate >= 0.80 or link.distance_m > self.config.max_range_m:
                # The link broke during the transfer. What was sent is lost; the sender still holds the message.
                del self._active[sender]
                self.hop_aborts += 1
                self._queues.setdefault(sender, deque()).appendleft(transfer.message)
                continue
            if now_s < transfer.finish_s:
                continue
            del self._active[sender]
            if link.loss_rate > 0.0 and self._rng.random() < link.loss_rate:
                self.lost_in_transit += 1       # retried by the source when no acknowledgement comes
                continue
            self._complete_hop(sender, transfer, link.distance_m, now_s)

    def _complete_hop(self, sender: str, transfer: _Transfer, distance_m: float, now_s: float) -> None:
        if distance_m > self.config.max_range_m:
            self.range_violations += 1
        self.max_hop_m = max(self.max_hop_m, distance_m)
        hop = PacketHop(transfer.message.packet_id, sender, transfer.to_node,
                        SimStamp(now_s, self.reference, sender), round(distance_m, 2))
        self.hops.append(hop)
        self._emit("PacketHop", {**hop.__dict__, "kind": transfer.message.kind})
        visited = transfer.message.route_taken or []
        transfer.message.route_taken = list(dict.fromkeys([*visited, sender, transfer.to_node]))
        if transfer.to_node == self.relay.gcs_id:
            self._deliver(transfer.message, now_s)
        else:
            self._queues.setdefault(transfer.to_node, deque()).append(transfer.message)

    def _deliver(self, message: _Message, now_s: float) -> None:
        fault = self._filter(message, self.relay.gcs_id) if self._filter else None
        if fault == "DROP":
            self.lost_in_transit += 1
            return
        if message.kind == "REPORT":
            self.gcs.on_report(message.packet, now_s)
            if self.gcs.is_confirmed(message.packet_id):
                self._queue_ack(message.packet_id, now_s)
            return
        blob = message.blob
        if fault == "CORRUPT" and blob:
            blob = bytes([blob[0] ^ 0xFF]) + blob[1:]
        if self.gcs.on_evidence(message.packet_id, blob, now_s):
            self._queue_ack(message.packet_id, now_s)
        elif message.packet_id in self.gcs.reports:
            # Rejected evidence: the GCS asks for it again instead of waiting for the timeout.
            self._resend(message.packet_id, now_s, evidence_only=True)

    def _queue_ack(self, packet_id: str, now_s: float) -> None:
        delay = self._ack_channel(packet_id, now_s)
        if delay is None:
            return
        if not math.isfinite(delay) or delay < 0:
            raise ValueError("ACK channel delay must be finite and nonnegative")
        self._pending_acks.append((now_s + delay, packet_id))

    def _deliver_acks(self, now_s: float, nodes: Dict[str, Position]) -> None:
        pending, self._pending_acks = self._pending_acks, []
        for due, packet_id in pending:
            if due > now_s:
                self._pending_acks.append((due, packet_id))
                continue
            entry = self._packets.get(packet_id)
            if entry is None:
                continue
            source = entry[2]
            # ACK loss on a broken return path is recovered by the sender's timeout.
            # Search source -> GCS in the transposed graph to check GCS -> source.
            graph = self._graph(nodes)
            reverse = {node: {} for node in graph}
            for a, links in graph.items():
                for b, link in links.items():
                    reverse[b][a] = link
            if self.relay.find_route_to_gcs(source, graph=reverse, max_range_m=self.config.max_range_m):
                self._acked[packet_id] = now_s
                self._packets.pop(packet_id, None)
                # A timeout may enqueue a retry before this acknowledgement is processed.
                for node, queue in self._queues.items():
                    self._queues[node] = deque(m for m in queue if m.packet_id != packet_id)
                for node, transfer in list(self._active.items()):
                    if transfer.message.packet_id == packet_id:
                        del self._active[node]
                self._emit("AckReceivedBySource", {"packet_id": packet_id, "received_by_uav_at_s": now_s})

    def _start_transfers(self, now_s: float, nodes: Dict[str, Position]) -> None:
        for node, queue in self._queues.items():
            if not queue or node in self._active or node not in nodes:
                continue
            route = self._route_from(node, nodes)
            if not route or len(route) < 2:
                # Greedy custody transfer is bounded by the set of already visited nodes.
                # It never makes a disconnected or out-of-range hop and does not assume
                # the carrier will reach the GCS; a stranded message stays queued there.
                graph = self._graph(nodes)
                visited = set(queue[0].route_taken or ()) | {node}
                current = self._distance(nodes[node], self.gcs_position)
                candidates = [(self._distance(nodes[peer], self.gcs_position), peer)
                              for peer, link in graph[node].items()
                              if node not in self.relay.failed_nodes and peer not in self.relay.failed_nodes
                              and peer not in visited and link.is_connected and link.loss_rate < 0.80
                              and link.distance_m <= self.config.max_range_m
                              and self._distance(nodes[peer], self.gcs_position) < current]
                if not candidates:
                    self.store_and_carry_ticks += 1
                    continue
                route = [node, min(candidates)[1]]
            message = queue.popleft()
            duration = message.size_bytes / self.config.bandwidth_bytes_per_s + self.config.hop_latency_s
            self._active[node] = _Transfer(message, route[1], now_s, now_s + duration)

    def _resend_unacknowledged(self, now_s: float) -> None:
        for packet_id in list(self._packets):
            sent = self._sent_at.get(packet_id, now_s)
            if now_s - sent >= self.config.ack_timeout_s:
                self._resend(packet_id, now_s, evidence_only=False)

    def _in_network(self, packet_id: str, kind: str) -> bool:
        if any(t.message.packet_id == packet_id and t.message.kind == kind
               and sender not in self.relay.failed_nodes and t.to_node not in self.relay.failed_nodes
               for sender, t in self._active.items()):
            return True
        return any(m.packet_id == packet_id and m.kind == kind for node, q in self._queues.items()
                   if node not in self.relay.failed_nodes for m in q)

    def _resend(self, packet_id: str, now_s: float, evidence_only: bool) -> None:
        entry = self._packets.get(packet_id)
        if entry is None:
            return
        packet, blob, source = entry
        self._sent_at[packet_id] = now_s
        report_missing = not evidence_only and not self._in_network(packet_id, "REPORT")
        evidence_missing = not self._in_network(packet_id, "EVIDENCE")
        if not report_missing and not evidence_missing:
            return      # both needed parts are already in the network
        if self._resends.get(packet_id, 0) >= self.config.max_resends:
            return      # it stays held at the source and is reported as undelivered
        self._resends[packet_id] = self._resends.get(packet_id, 0) + 1
        self.resends_total += 1
        queue = self._queues.setdefault(source, deque())
        if report_missing:
            queue.append(_Message("REPORT", packet_id, REPORT_BYTES, packet=packet))
        if evidence_missing:
            queue.append(_Message("EVIDENCE", packet_id, len(blob), blob=blob))

    def stats(self) -> Dict[str, Any]:
        return {"model": "range-limited hop model; UAVSim has no radio", "max_range_m": self.config.max_range_m,
                "bandwidth_bytes_per_s_assumed": self.config.bandwidth_bytes_per_s, "hops": len(self.hops),
                "max_hop_m": round(self.max_hop_m, 2), "range_violations": self.range_violations,
                "hop_aborts": self.hop_aborts, "lost_in_transit": self.lost_in_transit,
                "resends": self.resends_total, "store_and_carry_ticks": self.store_and_carry_ticks,
                "undelivered_at_source": len(self._packets), "acknowledged": len(self._acked)}
