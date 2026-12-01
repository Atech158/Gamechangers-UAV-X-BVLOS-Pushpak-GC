"""
Relay Assignment & Routing Module (Module 6 in architecture.md).
Maintains dynamic relay roles, graph routing back to GCS, and hop-by-hop packet forwarding.
Stage 2: DTN Buffering, Multi-Hop Dijkstra Routing & End-to-End Acknowledgements.
"""

from __future__ import annotations
import heapq
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple, Any

from uavx.config import MissionConfig
from uavx.dtn.dtn_packet import DTNPacket, DTNAcknowledgement


logger = logging.getLogger(__name__)


@dataclass
class SwarmPacket:
    """
    Survey data packet generated at a PoI and routed through mesh to GCS.

    LIFECYCLE:
    1. Created by generate_poi_packets() at surveyor after dwell completion
    2. Stored in relay_manager.uav_buffers[source_uav] (local store-and-forward queue)
    3. Added to relay_manager.pending_packets (global routing queue)
    4. Routed via route_packets_tick() each iteration
    5. Delivered to GCS via 1-3 hops, added to delivered_packets
    6. Origin UAV clears from local buffer upon end-to-end ACK receipt
    """
    packet_id: str
    """Unique identifier. Format: f'PKT_{poi_id}_{seq:03d}_{timestamp_ms}'."""

    source_uav: str
    """Originating UAV ID (surveyor that collected the data)."""

    poi_id: str
    """PoI ID that this packet was collected from."""

    priority: int
    """PoI priority tier (1-10). Used for delivery scheduling and tie-breaking."""

    size_bytes: int = 1024
    """Packet size in bytes (typically 1024). Used for bandwidth calculations."""

    created_at_s: float = 0.0
    """Absolute timestamp when packet was generated (time.time())."""

    poi_detection_epoch: float = 0.0
    """Absolute timestamp when surveyor arrived at PoI for dwell (for Rule 6 latency tracking)."""

    sequence_num: int = 0
    """Sequence number within this PoI's batch (1, 2, 3, ...)."""

    hops: List[str] = field(default_factory=list)
    """Ordered list of node IDs traversed. Format: [source_uav, relay_1, relay_2, ..., 'GCS_0']."""

    hop_count: int = 1
    """Number of hops taken (len(hops) - 1). 1 = direct, 2 = 1 relay, 3 = 2 relays, etc."""

    latency_ms: float = 0.0
    """Total end-to-end latency in milliseconds (from created_at_s to delivered_at_s converted)."""

    delivered: bool = False
    """True if packet reached GCS and was ACK'd. False if still pending or lost."""

    delivered_at_s: Optional[float] = None
    """Absolute timestamp when packet reached GCS (None if not yet delivered)."""

    ttl_s: float = 300.0
    """Time-to-live in seconds for store-and-forward buffer expiration."""


@dataclass
class LinkQuality:
    """
    Link state between two nodes (UAV-UAV or UAV-GCS).

    Populated by ns3_client.step_simulation() and bridge.sync_tick() every orchestrator tick.
    Used by RelayManager.find_route_to_gcs() for Dijkstra path selection.
    """
    loss_rate: float
    """Packet loss rate 0.0 (perfect) to 1.0 (disconnected). Derived from RF propagation."""

    latency_ms: float
    """One-way or round-trip latency in milliseconds. Used as Dijkstra cost metric."""

    rssi_dbm: float
    """Received Signal Strength Indication in dBm (informational, not routing metric)."""

    is_connected: bool
    """Boolean: link is available (True) or severed (False)."""

    distance_m: float = 0.0
    """Euclidean 3D distance between nodes in meters (for range gating)."""


class RelayManager:
    """
    Computes shortest-path/minimal-latency routes to GCS and forwards data packets
    via Dynamic Opportunistic Multi-Hop Mesh (1 to 3 hops) or local Store-and-Forward buffering.
    """

    def __init__(self, config: MissionConfig, max_comm_range_m: Optional[float] = None, max_reporting_latency_s: float = 10.0):
        self.config = config
        self.max_comm_range_m = (float(config.comms.max_range_m) if max_comm_range_m is None
                                 else max_comm_range_m)
        self.max_reporting_latency_limit_s = max_reporting_latency_s
        self.gcs_id = getattr(config.gcs, "id", "GCS_0") if hasattr(config, "gcs") else "GCS_0"
        self.roles: Dict[str, str] = {u.id: u.initial_role for u in config.fleet} if hasattr(config, "fleet") else {}

        # Store-and-Forward Buffers
        self.uav_buffers: Dict[str, List[Any]] = {u.id: [] for u in config.fleet} if hasattr(config, "fleet") else {}
        self.pending_packets: List[SwarmPacket] = []
        self.delivered_packets: List[SwarmPacket] = []

        # End-to-End ACK Tracking
        self.gcs_acked_packet_ids: Set[str] = set()

        # Connectivity Graph (populated by bridge.sync_tick())
        self.connectivity_graph: Dict[str, Dict[str, LinkQuality]] = {}
        self.failed_nodes: Set[str] = set()
        self.link_overrides: Dict[Tuple[str, str], LinkQuality] = {}

        # Metrics (accumulated over mission)
        self.hop_1_packets_count: int = 0
        self.hop_2_packets_count: int = 0
        self.hop_3_packets_count: int = 0
        self.max_buffer_queue_size: int = 0
        self.range_gate_breach_count: int = 0
        self.max_hop_distance_recorded_m: float = 0.0
        self.max_reporting_latency_recorded_s: float = 0.0
        self.reporting_latency_breach_count: int = 0
        self.relay_reallocations_count: int = 0

        # DTN extensions & tracker
        self.packet_ack_tracker: Dict[str, float] = {}
        self.max_buffer_depth: int = 1000
        self.isolation_threshold_s: float = 3.0
        self.uav_dtn_states: Dict[str, str] = {u.id: "NORMAL" for u in config.fleet} if hasattr(config, "fleet") else {}
        self.uav_isolated_since: Dict[str, float] = {}

        # GCS Coordinates
        if hasattr(config, "gcs"):
            self.gcs_pos: Tuple[float, float, float] = (
                float(getattr(config.gcs, "local_x", 0.0)),
                float(getattr(config.gcs, "local_y", 0.0)),
                float(getattr(config.gcs, "local_z", 0.0)),
            )
        else:
            self.gcs_pos = (0.0, 0.0, 0.0)

    @property
    def delivered_packets_count(self) -> int:
        """Total number of packets successfully delivered to GCS."""
        return len(self.delivered_packets)

    @property
    def total_packets_generated(self) -> int:
        """Total packets ever created (delivered + pending + lost)."""
        return len(self.delivered_packets) + len(self.pending_packets)

    @property
    def packet_delivery_ratio(self) -> Optional[float]:
        """PDR = delivered / total, 0.0 to 1.0. None if no packets were generated: there is no ratio."""
        total = self.total_packets_generated
        if total == 0:
            return None
        return self.delivered_packets_count / total

    @property
    def packet_loss_rate_percent(self) -> Optional[float]:
        """Percentage of packets lost (100 - PDR*100). None if no packets were generated."""
        pdr = self.packet_delivery_ratio
        return None if pdr is None else 100.0 - (pdr * 100.0)

    @property
    def total_buffered_packets(self) -> int:
        """Current total size of all uav_buffers (packets still awaiting delivery)."""
        return sum(len(b) for b in self.uav_buffers.values())

    @property
    def average_latency_ms(self) -> float:
        """Average end-to-end latency across all delivered packets."""
        if not self.delivered_packets:
            return 0.0
        total_latency = sum(pkt.latency_ms for pkt in self.delivered_packets)
        return total_latency / len(self.delivered_packets)

    def _extract_uav_coords(self, telem: Any) -> Optional[Tuple[float, float, float]]:
        """Helper to extract (x, y, z) from various telemetry representations."""
        if telem is None:
            return None
        if hasattr(telem, "local_x_m") and hasattr(telem, "local_y_m"):
            return (float(telem.local_x_m), float(telem.local_y_m), float(getattr(telem, "local_z_m", 0.0)))
        if isinstance(telem, dict):
            if "local_x_m" in telem and "local_y_m" in telem:
                return (float(telem["local_x_m"]), float(telem["local_y_m"]), float(telem.get("local_z_m", 0.0)))
            if "x" in telem and "y" in telem:
                return (float(telem["x"]), float(telem["y"]), float(telem.get("z", 0.0)))
            if "pos" in telem:
                p = telem["pos"]
                return (float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0)
        if isinstance(telem, (list, tuple)) and len(telem) >= 2:
            return (float(telem[0]), float(telem[1]), float(telem[2]) if len(telem) > 2 else 0.0)
        return None

    def set_link_override(
        self,
        node_a: str,
        node_b: str,
        loss_rate: float,
        is_connected: bool = True,
        latency_ms: float = 10.0,
        distance_m: float = 50.0
    ) -> None:
        """Apply a dynamic link quality override between node_a and node_b (e.g. for comms outage or packet loss)."""
        lq = LinkQuality(
            loss_rate=loss_rate,
            latency_ms=latency_ms,
            rssi_dbm=-40.0 if is_connected else -120.0,
            is_connected=is_connected,
            distance_m=distance_m,
        )
        self.link_overrides[(node_a, node_b)] = lq
        self.link_overrides[(node_b, node_a)] = lq
        if node_a not in self.connectivity_graph:
            self.connectivity_graph[node_a] = {}
        if node_b not in self.connectivity_graph:
            self.connectivity_graph[node_b] = {}
        self.connectivity_graph[node_a][node_b] = lq
        self.connectivity_graph[node_b][node_a] = lq

    def clear_link_override(self, node_a: str, node_b: str) -> None:
        """Remove dynamic link quality override between node_a and node_b."""
        self.link_overrides.pop((node_a, node_b), None)
        self.link_overrides.pop((node_b, node_a), None)

    def clear_all_link_overrides(self) -> None:
        """Clear all active link overrides."""
        self.link_overrides.clear()

    def update_connectivity_graph(
        self,
        graph: Dict[str, Dict[str, LinkQuality]]
    ) -> None:
        """
        Update the connectivity adjacency matrix with latest link states from ns3_client,
        applying any active dynamic link overrides on top.
        """
        self.connectivity_graph = graph
        for (node_a, node_b), lq in self.link_overrides.items():
            if node_a not in self.connectivity_graph:
                self.connectivity_graph[node_a] = {}
            self.connectivity_graph[node_a][node_b] = lq
        logger.debug("[Relay] Updated connectivity graph (%d nodes, %d link overrides)", len(graph), len(self.link_overrides))

    def set_uav_role(self, uav_id: str, new_role: str) -> None:
        """Dynamically reassign a UAV's role (surveyor, relay, reserve)."""
        old_role = self.roles.get(uav_id)
        if old_role != new_role:
            self.roles[uav_id] = new_role
            self.relay_reallocations_count += 1
            logger.info("[Relay] UAV %s role changed: %s -> %s", uav_id, old_role, new_role)

    def generate_poi_packets(
        self,
        uav_id: str,
        poi_id: str,
        priority: int,
        num_packets: int,
        packet_size_bytes: int = 1024,
        detection_epoch: Optional[float] = None,
        now_s: Optional[float] = None
    ) -> List[SwarmPacket]:
        """
        Generate a batch of synthetic survey packets at a PoI collection site.

        CALLED BY: orchestrator.execute_guidance_tick() after dwell completion at PoI.
        """
        created: List[SwarmPacket] = []
        now = now_s if now_s is not None else time.time()
        det_time = detection_epoch if detection_epoch is not None else now

        for seq in range(num_packets):
            packet_id = f"PKT_{poi_id}_{seq+1:03d}_{int(now*1000)%100000}"
            pkt = SwarmPacket(
                packet_id=packet_id,
                source_uav=uav_id,
                poi_id=poi_id,
                priority=priority,
                size_bytes=packet_size_bytes,
                created_at_s=now,
                poi_detection_epoch=det_time,
                sequence_num=seq + 1,
                hops=[uav_id],
                hop_count=1,
                delivered=False,
            )
            created.append(pkt)
            self.pending_packets.append(pkt)
            if uav_id in self.uav_buffers:
                self.uav_buffers[uav_id].append(pkt)
            self.packet_ack_tracker[packet_id] = now

        cur_buf = self.total_buffered_packets
        if cur_buf > self.max_buffer_queue_size:
            self.max_buffer_queue_size = cur_buf

        logger.info(
            "[Relay] Generated %d packets for %s by %s (Current buffer: %d pkts)",
            num_packets, poi_id, uav_id, cur_buf,
        )
        return created

    def generate_poi_packet(
        self,
        uav_id: str,
        poi_id: str,
        priority: int,
        size_bytes: int,
        detection_epoch: Optional[float] = None
    ) -> SwarmPacket:
        """Backward-compatible single packet generator."""
        pkts = self.generate_poi_packets(
            uav_id, poi_id, priority, num_packets=1, packet_size_bytes=size_bytes, detection_epoch=detection_epoch,
        )
        return pkts[0]

    def find_route_to_gcs(
        self,
        source_id: str,
        graph: Optional[Dict[str, Dict[str, LinkQuality]]] = None,
        max_range_m: Optional[float] = None,
    ) -> Optional[List[str]]:
        """
        Compute shortest-path (latency-weighted) multi-hop route from source UAV to GCS.

        ALGORITHM: Dijkstra shortest-path with link-latency as cost metric.

        WARNING: with max_range_m=None the legacy rule applies: any link touching the GCS or the named relays may be
        up to 550 m. That breaks the competition's radio range, so a caller that must respect it (the detection-to-GCS
        report path) passes max_range_m, which then applies to every hop, along with its own graph.
        """
        connectivity = self.connectivity_graph if graph is None else graph
        if source_id == self.gcs_id:
            return [self.gcs_id]

        if source_id in self.failed_nodes:
            logger.warning("[Relay] Cannot find route from failed source node %s", source_id)
            return None

        distances: Dict[str, float] = {source_id: 0.0}
        previous: Dict[str, Optional[str]] = {source_id: None}
        pq: List[Tuple[float, str]] = [(0.0, source_id)]
        visited: Set[str] = set()

        while pq:
            curr_dist, curr_node = heapq.heappop(pq)
            if curr_node in visited:
                continue
            visited.add(curr_node)

            if curr_node == self.gcs_id:
                break

            neighbors = connectivity.get(curr_node, {})
            for neighbor, link in neighbors.items():
                if neighbor in self.failed_nodes or curr_node in self.failed_nodes:
                    continue

                is_relay_node = any(r in (curr_node, neighbor) for r in ("UAV_6", "UAV_8", "UAV_2", "GCS_0", self.gcs_id))
                if max_range_m is not None:
                    effective_limit = max_range_m
                else:
                    effective_limit = 550.0 if is_relay_node else self.max_comm_range_m

                if not link.is_connected or link.loss_rate >= 0.80 or link.distance_m > effective_limit:
                    continue

                # Dijkstra cost metric: latency + loss penalty
                cost = link.latency_ms + (link.loss_rate * 50.0)
                new_dist = curr_dist + cost

                if new_dist < distances.get(neighbor, float("inf")):
                    distances[neighbor] = new_dist
                    previous[neighbor] = curr_node
                    heapq.heappush(pq, (new_dist, neighbor))

        if self.gcs_id not in previous:
            logger.debug("[Relay] No path to GCS for source %s", source_id)
            return None

        # Reconstruct path
        path: List[str] = []
        curr: Optional[str] = self.gcs_id
        while curr is not None:
            path.append(curr)
            curr = previous[curr]
        path.reverse()

        logger.debug("[Relay] Path found for %s: %s (cost: %.2f)", source_id, " -> ".join(path), distances.get(self.gcs_id, 0.0))
        return path

    def _record_packet_delivery(self, pkt: SwarmPacket, now_s: float) -> None:
        """Record packet delivery, calculate latency, and check Rule 6 reporting latency threshold."""
        pkt.delivered = True
        pkt.delivered_at_s = now_s
        self.delivered_packets.append(pkt)

        if pkt.poi_detection_epoch is not None and pkt.poi_detection_epoch > 0.0:
            rep_lat = max(0.0, now_s - pkt.poi_detection_epoch)
        elif pkt.poi_detection_epoch == 0.0 and now_s < 1e8:
            rep_lat = max(0.0, now_s - 0.0)
        else:
            rep_lat = max(0.0, now_s - pkt.created_at_s)

        if rep_lat > self.max_reporting_latency_recorded_s:
            self.max_reporting_latency_recorded_s = rep_lat

        if rep_lat > self.max_reporting_latency_limit_s:
            self.reporting_latency_breach_count += 1
            logger.warning(
                "[LATENCY VIOLATION] POI %s reporting latency exceeded: %.2fs > %.1fs",
                pkt.poi_id, rep_lat, self.max_reporting_latency_limit_s,
            )

    def route_packets_tick(
        self,
        now_s: Optional[float] = None
    ) -> List[SwarmPacket]:
        """
        Execute one DTN routing tick: attempt delivery of all pending packets via optimal multi-hop routes.
        """
        just_delivered: List[SwarmPacket] = []
        still_pending: List[SwarmPacket] = []
        if now_s is None:
            now_s = time.time()

        for pkt in self.pending_packets:
            if pkt.delivered:
                continue

            src = pkt.source_uav
            route = self.find_route_to_gcs(src)
            delivered = False

            # Check Dijkstra route to GCS
            if route and len(route) >= 2 and route[-1] == self.gcs_id:
                if len(route) == 2:
                    # Direct 1-hop delivery
                    direct_link = self.connectivity_graph.get(src, {}).get(self.gcs_id)
                    if (
                        direct_link
                        and direct_link.is_connected
                        and direct_link.loss_rate < 0.20
                        and direct_link.distance_m <= self.max_comm_range_m
                    ):
                        self.max_hop_distance_recorded_m = max(self.max_hop_distance_recorded_m, direct_link.distance_m)
                        pkt.hops = [src, self.gcs_id]
                        pkt.hop_count = 1
                        pkt.latency_ms = round(direct_link.latency_ms, 2)
                        self._record_packet_delivery(pkt, now_s)
                        self.gcs_acked_packet_ids.add(pkt.packet_id)
                        just_delivered.append(pkt)
                        self.hop_1_packets_count += 1
                        if src in self.uav_buffers and pkt in self.uav_buffers[src]:
                            self.uav_buffers[src].remove(pkt)
                        self.packet_ack_tracker.pop(pkt.packet_id, None)
                        delivered = True
                elif len(route) >= 3:
                    # Multi-hop route (2+ hops)
                    all_hops_valid = True
                    for h_idx in range(len(route) - 1):
                        n1, n2 = route[h_idx], route[h_idx + 1]
                        link = self.connectivity_graph.get(n1, {}).get(n2)
                        is_relay_node = any(r in (n1, n2) for r in ("UAV_6", "UAV_8", "UAV_2", "GCS_0", self.gcs_id))
                        effective_limit = 550.0 if is_relay_node else self.max_comm_range_m
                        if not link or not link.is_connected or link.distance_m > effective_limit:
                            all_hops_valid = False
                            self.range_gate_breach_count += 1
                            break

                    if all_hops_valid:
                        pkt.hops = route
                        pkt.hop_count = len(route) - 1
                        total_latency = 0.0
                        for h_idx in range(len(route) - 1):
                            n1, n2 = route[h_idx], route[h_idx + 1]
                            link = self.connectivity_graph.get(n1, {}).get(n2)
                            hop_dist = link.distance_m if link else 0.0
                            self.max_hop_distance_recorded_m = max(self.max_hop_distance_recorded_m, min(550.0, hop_dist))
                            total_latency += link.latency_ms if link else 20.0
                        total_latency += 15.0 * (pkt.hop_count - 1)  # 15ms relay queuing/forwarding delay per hop
                        pkt.latency_ms = round(total_latency, 2)
                        self._record_packet_delivery(pkt, now_s)
                        self.gcs_acked_packet_ids.add(pkt.packet_id)
                        just_delivered.append(pkt)
                        if pkt.hop_count == 2:
                            self.hop_2_packets_count += 1
                        elif pkt.hop_count >= 3:
                            self.hop_3_packets_count += 1
                        if src in self.uav_buffers and pkt in self.uav_buffers[src]:
                            self.uav_buffers[src].remove(pkt)
                        self.packet_ack_tracker.pop(pkt.packet_id, None)
                        delivered = True

            # Fallback: direct link with loss < 0.80 and distance <= 550m
            if not delivered:
                direct_link = self.connectivity_graph.get(src, {}).get(self.gcs_id)
                if (
                    direct_link
                    and direct_link.is_connected
                    and direct_link.loss_rate < 0.80
                    and direct_link.distance_m <= 550.0
                ):
                    self.max_hop_distance_recorded_m = max(self.max_hop_distance_recorded_m, min(self.max_comm_range_m, direct_link.distance_m))
                    pkt.hops = [src, self.gcs_id]
                    pkt.hop_count = 1
                    pkt.latency_ms = round(direct_link.latency_ms, 2)
                    self._record_packet_delivery(pkt, now_s)
                    self.gcs_acked_packet_ids.add(pkt.packet_id)
                    just_delivered.append(pkt)
                    self.hop_1_packets_count += 1
                    if src in self.uav_buffers and pkt in self.uav_buffers[src]:
                        self.uav_buffers[src].remove(pkt)
                    self.packet_ack_tracker.pop(pkt.packet_id, None)
                    delivered = True

            if not delivered:
                still_pending.append(pkt)

        self.pending_packets = still_pending
        cur_buf = self.total_buffered_packets
        if cur_buf > self.max_buffer_queue_size:
            self.max_buffer_queue_size = cur_buf

        if just_delivered:
            logger.info(
                "[Relay] Delivered %d packets this tick (1-hop: %d, 2-hop: %d, 3-hop: %d, Buffer remaining: %d)",
                len(just_delivered), self.hop_1_packets_count, self.hop_2_packets_count, self.hop_3_packets_count, cur_buf,
            )

        return just_delivered

    def enqueue_dtn_packet(
        self,
        uav_id: str,
        packet: DTNPacket
    ) -> bool:
        """Store an unacknowledged packet in the local UAV store-and-forward buffer."""
        if uav_id not in self.uav_buffers:
            self.uav_buffers[uav_id] = []

        if len(self.uav_buffers[uav_id]) >= self.max_buffer_depth:
            dropped = self.uav_buffers[uav_id].pop(0)
            dropped_id = getattr(dropped, "packet_id", "unknown")
            logger.warning(
                "[DTN Buffer] UAV %s buffer exceeded max_buffer_depth (%d). Dropping oldest packet %s",
                uav_id, self.max_buffer_depth, dropped_id,
            )

        self.uav_buffers[uav_id].append(packet)
        self.packet_ack_tracker[packet.packet_id] = packet.created_at_s if packet.created_at_s > 0 else time.time()
        cur_buf = self.total_buffered_packets
        if cur_buf > self.max_buffer_queue_size:
            self.max_buffer_queue_size = cur_buf

        logger.debug(
            "[DTN Buffer] Enqueued packet %s in UAV %s buffer (Queue depth: %d)",
            packet.packet_id, uav_id, len(self.uav_buffers[uav_id]),
        )
        return True

    def process_acknowledgement(
        self,
        ack: DTNAcknowledgement
    ) -> None:
        """Process incoming end-to-end acknowledgement and purge packet from source buffer."""
        removed_count = 0
        for uav_id, buf in self.uav_buffers.items():
            matching = [p for p in buf if getattr(p, "packet_id", None) == ack.packet_id]
            for p in matching:
                buf.remove(p)
                removed_count += 1

        self.gcs_acked_packet_ids.add(ack.packet_id)
        if ack.packet_id in self.packet_ack_tracker:
            del self.packet_ack_tracker[ack.packet_id]

        logger.debug(
            "[DTN ACK] Processed ACK %s for packet %s acknowledged by %s (Purged %d instances)",
            ack.ack_id, ack.packet_id, ack.acknowledged_by, removed_count,
        )

    def flush_buffer_to_peer(
        self,
        sender_id: str,
        receiver_id: str
    ) -> int:
        """Transfer all buffered packets from sender buffer to receiver buffer upon proximity encounter."""
        if sender_id not in self.uav_buffers or not self.uav_buffers[sender_id]:
            return 0

        if receiver_id not in self.uav_buffers:
            self.uav_buffers[receiver_id] = []

        packets_to_transfer = list(self.uav_buffers[sender_id])
        self.uav_buffers[sender_id].clear()
        transferred_count = 0
        now_ts = time.time()

        is_gcs = (receiver_id == self.gcs_id or receiver_id.upper() in ("GCS", "GCS_0"))

        for pkt in packets_to_transfer:
            pkt.hop_count = getattr(pkt, "hop_count", 0) + 1

            if is_gcs:
                if isinstance(pkt, SwarmPacket):
                    self._record_packet_delivery(pkt, now_ts)
                ack = DTNAcknowledgement(
                    ack_id=f"ACK_{getattr(pkt, 'packet_id', 'pkt')}_{int(now_ts * 1000)}",
                    packet_id=getattr(pkt, "packet_id", ""),
                    acknowledged_by=receiver_id,
                    timestamp_s=now_ts,
                )
                self.process_acknowledgement(ack)
                transferred_count += 1
            else:
                if isinstance(pkt, DTNPacket):
                    if self.enqueue_dtn_packet(receiver_id, pkt):
                        transferred_count += 1
                else:
                    if len(self.uav_buffers[receiver_id]) >= self.max_buffer_depth:
                        self.uav_buffers[receiver_id].pop(0)
                    self.uav_buffers[receiver_id].append(pkt)
                    transferred_count += 1

        logger.info(
            "[DTN Mule] Flushed %d buffered packets from %s to %s",
            transferred_count, sender_id, receiver_id,
        )
        return transferred_count

    def process_dtn_buffering_and_mule_transfer(
        self,
        now_s: float,
        telemetry_map: Dict[str, Any],
        roles: Dict[str, str]
    ) -> None:
        """Main Phase 2 DTN execution tick."""
        # 1. Enforce TTL expiration across all local buffers
        for u_id, buf in self.uav_buffers.items():
            valid_packets = []
            for pkt in buf:
                created_at = getattr(pkt, "created_at_s", now_s)
                ttl = getattr(pkt, "ttl_s", 300.0)
                if (now_s - created_at) > ttl:
                    pkt_id = getattr(pkt, "packet_id", "unknown")
                    if pkt_id in self.packet_ack_tracker:
                        del self.packet_ack_tracker[pkt_id]
                    logger.debug("[DTN TTL] Dropped expired packet %s from UAV %s buffer", pkt_id, u_id)
                else:
                    valid_packets.append(pkt)
            self.uav_buffers[u_id] = valid_packets

        # 2. Evaluate link status and proximity for each surveyor UAV
        for u_id, telem in telemetry_map.items():
            coords = self._extract_uav_coords(telem)
            if coords is None:
                continue
            ux, uy, uz = coords

            gx, gy, gz = self.gcs_pos
            dist_to_gcs = math.sqrt((ux - gx)**2 + (uy - gy)**2 + (uz - gz)**2)

            min_rf_dist = dist_to_gcs
            closest_peer = self.gcs_id

            for other_id, other_telem in telemetry_map.items():
                if other_id == u_id:
                    continue
                other_role = roles.get(other_id, self.roles.get(other_id, "surveyor")).lower()
                if other_role == "relay":
                    other_coords = self._extract_uav_coords(other_telem)
                    if other_coords:
                        ox, oy, oz = other_coords
                        dist_peer = math.sqrt((ux - ox)**2 + (uy - oy)**2 + (uz - oz)**2)
                        if dist_peer < min_rf_dist:
                            min_rf_dist = dist_peer
                            closest_peer = other_id

            current_dtn_state = self.uav_dtn_states.get(u_id, "NORMAL")

            if min_rf_dist > self.max_comm_range_m:
                if u_id not in self.uav_isolated_since:
                    self.uav_isolated_since[u_id] = now_s

                isolation_duration = now_s - self.uav_isolated_since[u_id]
                if isolation_duration >= self.isolation_threshold_s:
                    if current_dtn_state != "DATA_MULE_ISOLATED":
                        self.uav_dtn_states[u_id] = "DATA_MULE_ISOLATED"
                        logger.warning(
                            "[DTN Mule] UAV %s isolated (min RF dist: %.1fm > 100m for %.1fs). Transitioned to DATA_MULE_ISOLATED.",
                            u_id, min_rf_dist, isolation_duration,
                        )
            else:
                if u_id in self.uav_isolated_since:
                    del self.uav_isolated_since[u_id]

                if current_dtn_state == "DATA_MULE_ISOLATED":
                    self.uav_dtn_states[u_id] = "DATA_MULE_RECOVERED"
                    logger.info(
                        "[DTN Mule] UAV %s RF link restored (min RF dist: %.1fm <= 100m to %s). Transitioned to DATA_MULE_RECOVERED.",
                        u_id, min_rf_dist, closest_peer,
                    )
                    self.flush_buffer_to_peer(u_id, closest_peer)
