"""
Report transport from a detecting UAV to the GCS, hop by hop, in simulated time.

UAVSim has no radio: its MAVLink ports work at any distance. The stack has to enforce range itself, so this is a MODEL of
a radio network, not a real one. Its results show what the reporting logic does under stated assumptions, and bandwidth
is one of them, because no official figure exists. Treat bandwidth-derived latency accordingly.

Routing reuses RelayManager's graph search, with a strict range limit, and honours its link overrides and failed nodes.
Without an end-to-end route, a message can move to a closer reachable carrier, then wait for that carrier to connect.

The direct GCS<->UAV radius is a separate, generally tighter, REPORTED rule from inter-UAV R_COMM (see
`ReportLinkConfig.gcs_range_m` and `uavx.competition.CLARIFIED_DIRECT_GCS_RANGE_M`). Any link that touches the GCS
node is gated by that radius; every other hop uses `max_range_m` (R_COMM). `gcs_range_m=None` keeps both equal, for
callers that have not configured the GCS value separately.

The GCS's acknowledgement is a real message, not a modelled instant: once the GCS verifies a report, an ACK is queued
at the GCS and must itself travel hop by hop back to the source, through the same range/loss/failed-node rules, on
simulated time. A reverse route that does not exist, or breaks in transit, means the ACK is never credited -
`stats()["acknowledged"]` stays honest. ACK transit is tracked separately from report/evidence hops (`ack_hops`,
etc.) so it cannot be mistaken for, or inflate, the report-delivery evidence this card is about.
"""

from __future__ import annotations

import heapq
import logging
import math
import random
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque, Dict, List, Optional, Set, Tuple

from uavx.relay.relay_manager import LinkQuality, RelayManager
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting_contract import ClockSource, PacketHop, SimStamp

logger = logging.getLogger(__name__)

Position = Tuple[float, float, float]
REPORT_BYTES = 1024           # the report's metadata, as a nominal size
ACK_BYTES = 64                # the acknowledgement's nominal size; ASSUMPTION, like REPORT_BYTES


@dataclass(frozen=True)
class ReportLinkConfig:
    max_range_m: float = 100.0
    # Direct GCS<->UAV radius (REPORTED, generally tighter than R_COMM). None = same as max_range_m, for callers
    # that have not configured the GCS value separately (keeps every existing caller's behaviour unchanged).
    gcs_range_m: Optional[float] = None
    bandwidth_bytes_per_s: float = 250_000.0  # ASSUMPTION per hop, shared per transmitting node. No official figure
    hop_latency_s: float = 0.02               # ASSUMPTION
    ack_timeout_s: float = 4.0                # simulated seconds before the source resends
    max_resends: int = 5


@dataclass
class _Message:
    kind: str                     # REPORT, EVIDENCE or ACK
    packet_id: str
    size_bytes: int
    destination: str = ""         # the GCS id for REPORT/EVIDENCE; the originating UAV id for ACK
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
        self._ack_sent: Set[str] = set()      # packet_ids for which an ACK message has already been queued
        self.all_packets: List[ReportPacket] = []
        self.hops: List[PacketHop] = []
        self.hop_aborts = 0
        self.lost_in_transit = 0
        self.resends_total = 0
        self.max_hop_m = 0.0
        self.range_violations = 0     # must stay 0: asserted against every completed hop
        self.store_and_carry_ticks = 0
        # ACK transit, tracked separately so it is never mistaken for report/evidence delivery evidence.
        self.ack_hops: List[PacketHop] = []
        self.ack_hop_aborts = 0
        self.ack_lost_in_transit = 0
        self.ack_range_violations = 0
        self.ack_max_hop_m = 0.0
        self.ack_store_and_carry_ticks = 0

    def undelivered_from(self, source: str) -> List[str]:
        """Packet IDs retained at this source pending acknowledgement."""
        return [pid for pid, (_, _, origin) in self._packets.items() if origin == source]

    # ------------------------------------------------------------------ geometry
    def _positions(self) -> Dict[str, Position]:
        nodes = dict(self.positions())
        nodes[self.relay.gcs_id] = self.gcs_position
        return nodes

    @staticmethod
    def _distance(a: Position, b: Position) -> float:
        return math.dist(a, b)

    def _gcs_limit(self) -> float:
        """The direct GCS<->UAV radius; `max_range_m` if the caller has not configured a separate one."""
        return (self.config.max_range_m if self.config.gcs_range_m is None
                else min(self.config.max_range_m, self.config.gcs_range_m))

    def _limit_for(self, a: str, b: str) -> float:
        """The range cutoff that applies to a link: the direct-GCS radius if either end is the GCS, else R_COMM."""
        return self._gcs_limit() if self.relay.gcs_id in (a, b) else self.config.max_range_m

    def _graph(self, nodes: Dict[str, Position]) -> Dict[str, Dict[str, LinkQuality]]:
        """Links from true geometry, overlaid with the relay layer's disturbance overrides."""
        if nodes is getattr(self, '_tick_nodes', None) and getattr(self, '_tick_graph', None) is not None:
            return self._tick_graph
        graph: Dict[str, Dict[str, LinkQuality]] = {n: {} for n in nodes}
        for a, pa in nodes.items():
            for b, pb in nodes.items():
                if a == b:
                    continue
                distance = self._distance(pa, pb)
                limit = self._limit_for(a, b)
                override = self.relay.link_overrides.get((a, b))
                if override is not None:
                    # An outage or loss applies, but an override's nominal distance cannot extend the radio's range,
                    # and a direct GCS link is still held to the (generally tighter) direct-GCS radius, not R_COMM.
                    connected = override.is_connected and distance <= limit
                    graph[a][b] = LinkQuality(override.loss_rate, override.latency_ms, override.rssi_dbm,
                                              connected, distance)
                else:
                    graph[a][b] = LinkQuality(0.0, self.config.hop_latency_s * 1000.0, -60.0, distance <= limit, distance)
        if nodes is getattr(self, '_tick_nodes', None):
            self._tick_graph = graph
        return graph

    def _route_from(self, node: str, nodes: Dict[str, Position], destination: Optional[str] = None) -> Optional[List[str]]:
        """Routes REPORT/EVIDENCE to the GCS via RelayManager's router; routes an ACK to its source UAV directly."""
        if destination is None:
            destination = self.relay.gcs_id
        if destination == self.relay.gcs_id:
            ceiling = max(self.config.max_range_m, self._gcs_limit())
            return self.relay.find_route_to_gcs(node, graph=self._graph(nodes), max_range_m=ceiling)
        return self._point_to_point_route(node, destination, nodes)

    def _point_to_point_route(self, origin: str, destination: str, nodes: Dict[str, Position]) -> Optional[List[str]]:
        """
        Shortest path between two arbitrary nodes (used for the ACK's GCS -> source journey). Independent of
        RelayManager's GCS-only router, but honours the same failed-node exclusion and link quality the graph
        already encodes (including the per-pair range cutoff from `_limit_for`).
        """
        if origin == destination:
            return [origin]
        graph = self._graph(nodes)
        distances: Dict[str, float] = {origin: 0.0}
        previous: Dict[str, Optional[str]] = {origin: None}
        pq: List[Tuple[float, str]] = [(0.0, origin)]
        visited: Set[str] = set()
        while pq:
            dist, node = heapq.heappop(pq)
            if node in visited:
                continue
            visited.add(node)
            if node == destination:
                break
            for neighbor, link in graph.get(node, {}).items():
                if node in self.relay.failed_nodes or neighbor in self.relay.failed_nodes:
                    continue
                if not link.is_connected or link.loss_rate >= 0.80:
                    continue
                cost = dist + link.latency_ms + link.loss_rate * 50.0
                if cost < distances.get(neighbor, float("inf")):
                    distances[neighbor] = cost
                    previous[neighbor] = node
                    heapq.heappush(pq, (cost, neighbor))
        if destination not in previous:
            return None
        path: List[str] = []
        cur: Optional[str] = destination
        while cur is not None:
            path.append(cur)
            cur = previous[cur]
        path.reverse()
        return path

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
        queue.append(_Message("REPORT", packet.packet_id, REPORT_BYTES, self.relay.gcs_id, packet=packet))
        queue.append(_Message("EVIDENCE", packet.packet_id, len(blob), self.relay.gcs_id, blob=blob))
        self._sent_at[packet.packet_id] = now_s

    def _bump_hop_abort(self, message: _Message) -> None:
        if message.kind == "ACK":
            self.ack_hop_aborts += 1
        else:
            self.hop_aborts += 1

    def _bump_lost(self, message: _Message) -> None:
        if message.kind == "ACK":
            self.ack_lost_in_transit += 1
        else:
            self.lost_in_transit += 1

    def _bump_store_and_carry(self, message: _Message) -> None:
        if message.kind == "ACK":
            self.ack_store_and_carry_ticks += 1
        else:
            self.store_and_carry_ticks += 1

    # ------------------------------------------------------------------ one tick of simulated time
    def tick(self, now_s: float) -> None:
        nodes = self._positions()
        self._tick_nodes, self._tick_graph = nodes, None
        try:
            self._deliver_acks(now_s, nodes)
            self._finish_or_abort_transfers(now_s, nodes)
            self._start_transfers(now_s, nodes)
            self._resend_unacknowledged(now_s)
        finally:
            self._tick_nodes, self._tick_graph = None, None

    def _finish_or_abort_transfers(self, now_s: float, nodes: Dict[str, Position]) -> None:
        for sender, transfer in sorted(list(self._active.items()),
                                       key=lambda item: (item[1].finish_s, item[1].message.kind != "ACK")):
            if sender not in self._active:
                continue  # A completed ACK may have cancelled this transfer.
            if sender not in nodes or transfer.to_node not in nodes:
                del self._active[sender]
                self._bump_hop_abort(transfer.message)
                self._queues.setdefault(sender, deque()).appendleft(transfer.message)
                continue
            link = self._graph(nodes)[sender][transfer.to_node]
            failed = sender in self.relay.failed_nodes or transfer.to_node in self.relay.failed_nodes
            if failed or not link.is_connected or link.loss_rate >= 0.80:
                # The link broke during the transfer (is_connected already reflects the right range cutoff -
                # direct-GCS radius or R_COMM). What was sent is lost; the sender still holds the message.
                del self._active[sender]
                self._bump_hop_abort(transfer.message)
                self._queues.setdefault(sender, deque()).appendleft(transfer.message)
                continue
            if now_s < transfer.finish_s:
                continue
            del self._active[sender]
            if link.loss_rate > 0.0 and self._rng.random() < link.loss_rate:
                self._bump_lost(transfer.message)   # retried by the source when no acknowledgement comes
                continue
            self._complete_hop(sender, transfer, link.distance_m, now_s)

    def _complete_hop(self, sender: str, transfer: _Transfer, distance_m: float, now_s: float) -> None:
        is_ack = transfer.message.kind == "ACK"
        limit = self._limit_for(sender, transfer.to_node)
        if distance_m > limit:
            if is_ack:
                self.ack_range_violations += 1
            else:
                self.range_violations += 1
        if is_ack:
            self.ack_max_hop_m = max(self.ack_max_hop_m, distance_m)
        else:
            self.max_hop_m = max(self.max_hop_m, distance_m)
        hop = PacketHop(transfer.message.packet_id, sender, transfer.to_node,
                        SimStamp(now_s, self.reference, sender), round(distance_m, 2))
        (self.ack_hops if is_ack else self.hops).append(hop)
        self._emit("PacketHop", {**hop.__dict__, "kind": transfer.message.kind})
        visited = transfer.message.route_taken or []
        transfer.message.route_taken = list(dict.fromkeys([*visited, sender, transfer.to_node]))
        if transfer.to_node == transfer.message.destination:
            self._deliver(transfer.message, now_s)
        else:
            self._queues.setdefault(transfer.to_node, deque()).append(transfer.message)

    def _deliver(self, message: _Message, now_s: float) -> None:
        if message.kind == "ACK":
            self._ack_delivered(message, now_s)
            return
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
        if packet_id not in self._packets or packet_id in self._ack_sent:
            return
        delay = self._ack_channel(packet_id, now_s)
        if delay is None:
            return
        if not math.isfinite(delay) or delay < 0:
            raise ValueError("ACK channel delay must be finite and nonnegative")
        self._ack_sent.add(packet_id)
        self._pending_acks.append((now_s + delay, packet_id))

    def _deliver_acks(self, now_s: float, nodes: Dict[str, Position]) -> None:
        pending, self._pending_acks = self._pending_acks, []
        for due, packet_id in pending:
            if due > now_s:
                self._pending_acks.append((due, packet_id))
                continue
            entry = self._packets.get(packet_id)
            if entry is not None:
                self._queues.setdefault(self.relay.gcs_id, deque()).append(
                    _Message("ACK", packet_id, ACK_BYTES, entry[2]))

    def _ack_delivered(self, message: _Message, now_s: float) -> None:
        packet_id = message.packet_id
        if packet_id not in self._packets:
            return
        self._acked[packet_id] = now_s
        self._packets.pop(packet_id, None)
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
            destination = queue[0].destination
            route = self._route_from(node, nodes, destination)
            if not route or len(route) < 2:
                # Greedy custody transfer is bounded by the set of already visited nodes.
                # It never makes a disconnected or out-of-range hop and does not assume
                # the carrier will reach the destination; a stranded message stays queued there.
                target_pos = nodes.get(destination)
                if target_pos is None:
                    self._bump_store_and_carry(queue[0])
                    continue
                graph = self._graph(nodes)
                visited = set(queue[0].route_taken or ()) | {node}
                current = self._distance(nodes[node], target_pos)
                candidates = [(self._distance(nodes[peer], target_pos), peer)
                              for peer, link in graph[node].items()
                              if node not in self.relay.failed_nodes and peer not in self.relay.failed_nodes
                              and peer not in visited and link.is_connected and link.loss_rate < 0.80
                              and self._distance(nodes[peer], target_pos) < current]
                if not candidates:
                    self._bump_store_and_carry(queue[0])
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
            queue.append(_Message("REPORT", packet_id, REPORT_BYTES, self.relay.gcs_id, packet=packet))
        if evidence_missing:
            queue.append(_Message("EVIDENCE", packet_id, len(blob), self.relay.gcs_id, blob=blob))

    def stats(self) -> Dict[str, Any]:
        return {"model": "range-limited hop model; UAVSim has no radio", "max_range_m": self.config.max_range_m,
                "gcs_range_m": self._gcs_limit(),
                "bandwidth_bytes_per_s_assumed": self.config.bandwidth_bytes_per_s, "hops": len(self.hops),
                "max_hop_m": round(self.max_hop_m, 2), "range_violations": self.range_violations,
                "hop_aborts": self.hop_aborts, "lost_in_transit": self.lost_in_transit,
                "resends": self.resends_total, "store_and_carry_ticks": self.store_and_carry_ticks,
                "undelivered_at_source": len(self._packets), "acknowledged": len(self._acked),
                "ack_hops": len(self.ack_hops), "ack_hop_aborts": self.ack_hop_aborts,
                "ack_lost_in_transit": self.ack_lost_in_transit, "ack_range_violations": self.ack_range_violations,
                "ack_store_and_carry_ticks": self.ack_store_and_carry_ticks}
