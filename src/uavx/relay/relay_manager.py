"""
Relay Assignment & Routing Module (Module 6 in architecture.md).
Maintains dynamic relay roles, graph routing back to GCS, and hop-by-hop packet forwarding.
"""

from __future__ import annotations
import heapq
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from uavx.config import MissionConfig


logger = logging.getLogger(__name__)


@dataclass
class SwarmPacket:
    packet_id: str
    source_uav: str
    poi_id: str
    priority: int
    size_bytes: int
    created_at_s: float
    hops: List[str] = field(default_factory=list)
    delivered: bool = False
    delivered_at_s: Optional[float] = None


@dataclass
class LinkQuality:
    loss_rate: float       # 0.0 (perfect) to 1.0 (disconnected)
    latency_ms: float      # Round trip or one-way latency
    rssi_dbm: float
    is_connected: bool


class RelayManager:
    """
    Computes shortest-path/minimal-latency relay chains to GCS and forwards data packets.
    """

    def __init__(self, config: MissionConfig):
        self.config = config
        self.gcs_id = config.gcs.id
        self.roles: Dict[str, str] = {u.id: u.initial_role for u in config.fleet}
        # Adjacency list: node_a -> {node_b: LinkQuality}
        self.connectivity_graph: Dict[str, Dict[str, LinkQuality]] = {}
        self.pending_packets: List[SwarmPacket] = []
        self.delivered_packets: List[SwarmPacket] = []
        self.relay_reallocations_count: int = 0

    def update_connectivity_graph(self, graph: Dict[str, Dict[str, LinkQuality]]) -> None:
        """Update graph with link states from ns-3 / bridge."""
        self.connectivity_graph = graph

    def set_uav_role(self, uav_id: str, new_role: str) -> None:
        """Dynamically reassign a UAV's role (surveyor, relay, reserve)."""
        old_role = self.roles.get(uav_id)
        if old_role != new_role:
            self.roles[uav_id] = new_role
            self.relay_reallocations_count += 1
            logger.info("[Relay] UAV %s role changed: %s -> %s", uav_id, old_role, new_role)

    def find_route_to_gcs(self, source_id: str) -> Optional[List[str]]:
        """
        Dijkstra search to find the lowest-latency, connected multi-hop route to GCS.
        Returns list of node IDs: [source_id, hop_1, ..., GCS_0].
        """
        if source_id == self.gcs_id:
            return [self.gcs_id]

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

            neighbors = self.connectivity_graph.get(curr_node, {})
            for neighbor, link in neighbors.items():
                if not link.is_connected or link.loss_rate >= 0.95:
                    continue  # Unusable link

                # Cost function based on latency + loss penalty
                cost = link.latency_ms + (link.loss_rate * 50.0)
                new_dist = curr_dist + cost

                if new_dist < distances.get(neighbor, float("inf")):
                    distances[neighbor] = new_dist
                    previous[neighbor] = curr_node
                    heapq.heappush(pq, (new_dist, neighbor))

        if self.gcs_id not in previous:
            return None  # No path to GCS

        # Reconstruct path
        path: List[str] = []
        curr: Optional[str] = self.gcs_id
        while curr is not None:
            path.append(curr)
            curr = previous[curr]
        path.reverse()
        return path

    def generate_poi_packet(self, uav_id: str, poi_id: str, priority: int, size_bytes: int) -> SwarmPacket:
        """Create a new data packet at a PoI survey site."""
        packet_id = f"PKT_{poi_id}_{int(time.time()*1000)}"
        pkt = SwarmPacket(
            packet_id=packet_id,
            source_uav=uav_id,
            poi_id=poi_id,
            priority=priority,
            size_bytes=size_bytes,
            created_at_s=time.time(),
            hops=[uav_id],
        )
        self.pending_packets.append(pkt)
        logger.info("[Relay] Generated data packet %s at %s by %s", packet_id, poi_id, uav_id)
        return pkt

    def route_packets_tick(self) -> List[SwarmPacket]:
        """Attempt to route all pending packets to GCS along current relay chains."""
        just_delivered: List[SwarmPacket] = []
        still_pending: List[SwarmPacket] = []
        now_s = time.time()

        for pkt in self.pending_packets:
            route = self.find_route_to_gcs(pkt.source_uav)
            if route and route[-1] == self.gcs_id:
                pkt.hops = route
                pkt.delivered = True
                pkt.delivered_at_s = now_s
                self.delivered_packets.append(pkt)
                just_delivered.append(pkt)
                logger.info(
                    "[Relay] Delivered packet %s to GCS via hops: %s",
                    pkt.packet_id, " -> ".join(route),
                )
            else:
                still_pending.append(pkt)

        self.pending_packets = still_pending
        return just_delivered
