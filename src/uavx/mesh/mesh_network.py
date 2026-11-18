"""
Hard 100m 3D Logical Mesh Network & Multi-Hop Dijkstra Router.
Separates application mesh communications from localhost MAVLink sockets.
Enforces strict 100.0m 3D euclidean cutoff for all inter-UAV and UAV-GCS links.
"""

from __future__ import annotations

import heapq
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

from uavx.mesh.mesh_protocol import MeshMessage, MessageType

logger = logging.getLogger(__name__)


@dataclass
class MeshNode:
    node_id: str
    pos: Tuple[float, float, float]
    role: str = "surveyor"
    last_heard_s: float = field(default_factory=time.time)
    battery_pct: float = 100.0
    is_gcs: bool = False


@dataclass
class NetworkMetrics:
    total_nodes: int
    active_links: int
    connected_to_gcs: List[str]
    isolated_nodes: List[str]
    average_hop_count: float


class LogicalMeshNetwork:
    """
    Simulates the physical RF mesh topology among UAVs and GCS.
    Enforces a strict 3D Euclidean distance <= 100.0m.
    Provides multi-hop Dijkstra graph routing.
    """

    def __init__(
        self,
        gcs_position: Tuple[float, float, float] = (-365.0, 0.0, 1.5),
        max_link_range_m: float = 100.0,
        warning_margin_m: float = 85.0,
    ):
        self.max_link_range_m = max_link_range_m
        self.warning_margin_m = warning_margin_m
        self.nodes: Dict[str, MeshNode] = {}
        self.adjacency: Dict[str, Dict[str, float]] = {}

        # DTN Queues per node: node_id -> List[MeshMessage]
        self.dtn_buffers: Dict[str, List[MeshMessage]] = {}
        # Delivered messages log
        self.delivered_messages: List[MeshMessage] = []
        # Message delivery callbacks: msg_type -> List[callback]
        self._callbacks: Dict[MessageType, List[Any]] = {}

        # Add GCS node by default
        self.gcs_id = "GCS"
        self.set_node(self.gcs_id, gcs_position, role="gcs", is_gcs=True)


    def set_node(
        self,
        node_id: str,
        pos: Tuple[float, float, float],
        role: str = "surveyor",
        battery_pct: float = 100.0,
        is_gcs: bool = False,
    ) -> None:
        """Register or update node 3D position and status."""
        self.nodes[node_id] = MeshNode(
            node_id=node_id,
            pos=pos,
            role=role,
            last_heard_s=time.time(),
            battery_pct=battery_pct,
            is_gcs=is_gcs,
        )
        if node_id not in self.dtn_buffers:
            self.dtn_buffers[node_id] = []
        self._rebuild_topology()

    def remove_node(self, node_id: str) -> None:
        """Remove a node from the mesh (e.g. UAV crash or landed)."""
        if node_id in self.nodes and not self.nodes[node_id].is_gcs:
            del self.nodes[node_id]
            self._rebuild_topology()

    def update_node_position(self, node_id: str, pos: Tuple[float, float, float]) -> None:
        """Update node 3D coordinate and rebuild topology."""
        if node_id in self.nodes:
            self.nodes[node_id].pos = pos
            self.nodes[node_id].last_heard_s = time.time()
            self._rebuild_topology()

    def distance_3d(self, node_a: str, node_b: str) -> float:
        """Compute exact 3D Euclidean distance between two nodes."""
        if node_a not in self.nodes or node_b not in self.nodes:
            return float("inf")
        p1 = self.nodes[node_a].pos
        p2 = self.nodes[node_b].pos
        return math.sqrt(
            (p1[0] - p2[0]) ** 2 +
            (p1[1] - p2[1]) ** 2 +
            (p1[2] - p2[2]) ** 2
        )

    def is_link_valid(self, node_a: str, node_b: str) -> bool:
        """
        Check if link between node_a and node_b is valid.
        Mandatory rule: distance_3D <= 100.0 m.
        """
        if node_a == node_b:
            return True
        d = self.distance_3d(node_a, node_b)
        return d <= self.max_link_range_m

    def get_link_margin(self, node_a: str, node_b: str) -> float:
        """Remaining range margin before link breaks (negative if broken)."""
        d = self.distance_3d(node_a, node_b)
        return self.max_link_range_m - d

    def is_link_in_warning_margin(self, node_a: str, node_b: str) -> bool:
        """True if link is valid but exceeds warning threshold (e.g. > 85m)."""
        d = self.distance_3d(node_a, node_b)
        return self.warning_margin_m < d <= self.max_link_range_m

    def _rebuild_topology(self) -> None:
        """Reconstruct the adjacency graph based on 3D distance constraints."""
        node_ids = list(self.nodes.keys())
        self.adjacency = {n: {} for n in node_ids}

        for i in range(len(node_ids)):
            for j in range(i + 1, len(node_ids)):
                u, v = node_ids[i], node_ids[j]
                dist = self.distance_3d(u, v)
                if dist <= self.max_link_range_m:
                    self.adjacency[u][v] = dist
                    self.adjacency[v][u] = dist

    def find_shortest_path(self, source_id: str, dest_id: str) -> Optional[List[str]]:
        """
        Dijkstra shortest path algorithm based on 3D hop distances.
        Returns list of node IDs [source_id, ..., dest_id] or None if unreachable.
        """
        if source_id not in self.nodes or dest_id not in self.nodes:
            return None
        if source_id == dest_id:
            return [source_id]

        distances: Dict[str, float] = {n: float("inf") for n in self.nodes}
        previous: Dict[str, Optional[str]] = {n: None for n in self.nodes}
        distances[source_id] = 0.0

        pq: List[Tuple[float, str]] = [(0.0, source_id)]

        while pq:
            curr_dist, u = heapq.heappop(pq)
            if curr_dist > distances[u]:
                continue
            if u == dest_id:
                break

            for v, weight in self.adjacency.get(u, {}).items():
                new_dist = curr_dist + weight
                if new_dist < distances[v]:
                    distances[v] = new_dist
                    previous[v] = u
                    heapq.heappush(pq, (new_dist, v))

        if distances[dest_id] == float("inf"):
            return None

        # Backtrack path
        path: List[str] = []
        curr: Optional[str] = dest_id
        while curr is not None:
            path.append(curr)
            curr = previous[curr]
        path.reverse()
        return path

    def is_connected_to_gcs(self, uav_id: str) -> bool:
        """Check if uav_id has an active multi-hop path to GCS."""
        if uav_id not in self.nodes:
            return False
        path = self.find_shortest_path(uav_id, self.gcs_id)
        return path is not None

    def get_route_to_gcs(self, uav_id: str) -> Optional[List[str]]:
        """Return the multi-hop route to GCS."""
        return self.find_shortest_path(uav_id, self.gcs_id)

    def send_message(self, msg: MeshMessage) -> bool:
        """
        Attempt to route message from source to destination.
        If route exists, forward message along path and deliver.
        If no route exists, store in source's DTN buffer.
        """
        # Broadcast message handling
        if msg.destination_id == "BROADCAST":
            delivered_any = False
            for target_id in self.nodes:
                if target_id == msg.source_id:
                    continue
                path = self.find_shortest_path(msg.source_id, target_id)
                if path:
                    delivered_any = True
                    self._dispatch_message(msg, path)
            return delivered_any

        # Unicast message handling
        path = self.find_shortest_path(msg.source_id, msg.destination_id)
        if path is not None:
            msg.hop_count = len(path) - 1
            msg.route_trace = list(path)
            self._dispatch_message(msg, path)
            return True
        else:
            # Store in local DTN buffer of sender
            if msg.source_id in self.dtn_buffers:
                self.dtn_buffers[msg.source_id].append(msg)
                logger.debug(
                    "[Mesh] Route unreachable from %s to %s. Stored in DTN buffer (queue size=%d)",
                    msg.source_id, msg.destination_id, len(self.dtn_buffers[msg.source_id])
                )
            return False

    def _dispatch_message(self, msg: MeshMessage, path: List[str]) -> None:
        """Record delivery and invoke registered callbacks."""
        self.delivered_messages.append(msg)
        callbacks = self._callbacks.get(msg.msg_type, [])
        for cb in callbacks:
            try:
                cb(msg)
            except Exception as e:
                logger.error("[Mesh] Error in callback for %s: %s", msg.msg_type, e)

    def flush_dtn_buffer(self, node_id: str) -> int:
        """
        Attempt to flush buffered DTN messages for node_id if route to destinations now exists.
        Returns number of successfully forwarded packets.
        """
        if node_id not in self.dtn_buffers:
            return 0

        queue = list(self.dtn_buffers[node_id])
        self.dtn_buffers[node_id].clear()
        flushed_count = 0

        for msg in queue:
            dest = msg.destination_id
            path = self.find_shortest_path(node_id, dest) if dest != "BROADCAST" else [node_id, self.gcs_id]
            if path is not None:
                msg.hop_count = len(path) - 1
                msg.route_trace = list(path)
                self._dispatch_message(msg, path)
                flushed_count += 1
            else:
                # Re-queue if still unreachable
                self.dtn_buffers[node_id].append(msg)

        if flushed_count > 0:
            logger.info("[Mesh] Flushed %d DTN packets for node %s", flushed_count, node_id)
        return flushed_count

    def register_callback(self, msg_type: MessageType, callback: Any) -> None:
        """Register a handler for incoming messages of a given type."""
        if msg_type not in self._callbacks:
            self._callbacks[msg_type] = []
        self._callbacks[msg_type].append(callback)

    def get_network_metrics(self) -> NetworkMetrics:
        """Compute network summary for monitoring."""
        active_links = sum(len(neighbors) for neighbors in self.adjacency.values()) // 2
        connected = [nid for nid in self.nodes if nid != self.gcs_id and self.is_connected_to_gcs(nid)]
        isolated = [nid for nid in self.nodes if nid != self.gcs_id and not self.is_connected_to_gcs(nid)]

        hop_counts = []
        for nid in connected:
            path = self.get_route_to_gcs(nid)
            if path:
                hop_counts.append(len(path) - 1)
        avg_hops = sum(hop_counts) / len(hop_counts) if hop_counts else 0.0

        return NetworkMetrics(
            total_nodes=len(self.nodes),
            active_links=active_links,
            connected_to_gcs=connected,
            isolated_nodes=isolated,
            average_hop_count=avg_hops,
        )
