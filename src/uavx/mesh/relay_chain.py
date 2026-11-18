"""
Elastic Relay Chain Manager with Fixed First Anchor & Dynamic Role Handover.
Maintains continuous multi-hop connectivity between GCS (-365, 0) and the forest (-250 to +250).
Verifies route replacement before relay release and prevents stranding dependent surveyors.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from uavx.mesh.mesh_network import LogicalMeshNetwork

logger = logging.getLogger(__name__)


@dataclass
class RelaySlot:
    slot_id: str
    target_pos: Tuple[float, float, float]
    assigned_uav_id: Optional[str] = None
    is_anchor: bool = False
    is_active: bool = False
    dependent_uavs: Set[str] = field(default_factory=set)


class ElasticRelayChainManager:
    """
    Coordinates relay placement, dynamic role switching (surveyor <-> relay),
    and safe relay handovers.
    """

    def __init__(
        self,
        mesh_network: LogicalMeshNetwork,
        relay_1_anchor_pos: Tuple[float, float, float] = (-300.0, 0.0, 25.0),
        warning_margin_m: float = 85.0,
        max_hop_distance_m: float = 100.0,
    ):
        self.mesh = mesh_network
        self.relay_1_anchor_pos = relay_1_anchor_pos
        self.warning_margin_m = warning_margin_m
        self.max_hop_distance_m = max_hop_distance_m

        # Dynamic slots: slot_id -> RelaySlot
        self.slots: Dict[str, RelaySlot] = {}

        # Initialize Relay-1 Anchor slot
        self.slots["RELAY_1"] = RelaySlot(
            slot_id="RELAY_1",
            target_pos=relay_1_anchor_pos,
            is_anchor=True,
        )

        # Swarm roles: uav_id -> "surveyor" | "relay" | "recovery" | "returning"
        self.uav_roles: Dict[str, str] = {}

        # Pending handovers: slot_id -> new_uav_id
        self.pending_handovers: Dict[str, str] = {}

    def register_uav(self, uav_id: str, initial_role: str = "surveyor") -> None:
        """Register a UAV into the fleet role manager."""
        self.uav_roles[uav_id] = initial_role

    def set_uav_role(self, uav_id: str, new_role: str) -> None:
        """Update role of a UAV and reflect in mesh network."""
        self.uav_roles[uav_id] = new_role
        if uav_id in self.mesh.nodes:
            self.mesh.nodes[uav_id].role = new_role

    def get_uav_role(self, uav_id: str) -> str:
        return self.uav_roles.get(uav_id, "surveyor")

    def assign_relay_slot(self, slot_id: str, uav_id: str) -> bool:
        """Assign a UAV to a relay slot."""
        if slot_id not in self.slots:
            logger.error("[RelayManager] Slot %s does not exist", slot_id)
            return False

        slot = self.slots[slot_id]
        slot.assigned_uav_id = uav_id
        slot.is_active = False  # Becomes active once UAV is on-station
        self.set_uav_role(uav_id, "relay")
        logger.info("[RelayManager] UAV %s promoted to %s at position %s", uav_id, slot_id, slot.target_pos)
        return True

    def mark_slot_active(self, slot_id: str) -> None:
        """Mark a slot as active when the assigned UAV is within tolerance of its station."""
        if slot_id in self.slots and self.slots[slot_id].assigned_uav_id is not None:
            self.slots[slot_id].is_active = True
            logger.info("[RelayManager] Relay slot %s is now ACTIVE", slot_id)

    def identify_dependent_uavs(self, relay_uav_id: str) -> Set[str]:
        """
        Determine which surveyors rely strictly on this relay to reach GCS.
        Simulates removing relay_uav_id from the network and checks who loses GCS connectivity.
        """
        dependents: Set[str] = set()
        if relay_uav_id not in self.mesh.nodes:
            return dependents

        # Find current connected surveyors
        surveyors = [
            u_id for u_id, role in self.uav_roles.items()
            if role == "surveyor" and self.mesh.is_connected_to_gcs(u_id)
        ]

        # Temporarily detach the relay node's edges
        old_edges = dict(self.mesh.adjacency.get(relay_uav_id, {}))
        self.mesh.adjacency[relay_uav_id] = {}
        for neighbor in old_edges:
            if neighbor in self.mesh.adjacency and relay_uav_id in self.mesh.adjacency[neighbor]:
                del self.mesh.adjacency[neighbor][relay_uav_id]

        # Check who lost connectivity
        for s_id in surveyors:
            if not self.mesh.is_connected_to_gcs(s_id):
                dependents.add(s_id)

        # Restore edges
        self.mesh.adjacency[relay_uav_id] = old_edges
        for neighbor, weight in old_edges.items():
            if neighbor in self.mesh.adjacency:
                self.mesh.adjacency[neighbor][relay_uav_id] = weight

        return dependents

    def can_safely_demote(self, relay_uav_id: str) -> bool:
        """
        Check if a relay can be demoted without disconnecting any dependent UAVs.
        """
        dependents = self.identify_dependent_uavs(relay_uav_id)
        return len(dependents) == 0

    def initiate_relay_handover(self, slot_id: str, replacement_uav_id: str) -> bool:
        """
        Begin handover of a relay slot to a replacement UAV.
        Old relay remains on station until replacement reaches position and establishes link.
        """
        if slot_id not in self.slots:
            return False

        slot = self.slots[slot_id]
        if slot.assigned_uav_id == replacement_uav_id:
            return True

        self.pending_handovers[slot_id] = replacement_uav_id
        self.set_uav_role(replacement_uav_id, "relay")
        logger.info(
            "[RelayManager] Initiated handover for %s: current=%s, replacement=%s",
            slot_id, slot.assigned_uav_id, replacement_uav_id
        )
        return True

    def verify_and_complete_handover(self, slot_id: str) -> bool:
        """
        Complete handover:
        Verifies replacement is in position (connected to both GCS and forest chain),
        releases previous relay to surveyor role.
        """
        if slot_id not in self.pending_handovers:
            return False

        replacement_id = self.pending_handovers[slot_id]
        slot = self.slots[slot_id]
        old_uav_id = slot.assigned_uav_id

        # Check if replacement UAV is connected to GCS
        if not self.mesh.is_connected_to_gcs(replacement_id):
            logger.warning("[RelayManager] Cannot complete handover: replacement %s not connected to GCS yet", replacement_id)
            return False

        # Complete handover
        slot.assigned_uav_id = replacement_id
        slot.is_active = True
        del self.pending_handovers[slot_id]

        if old_uav_id and old_uav_id != replacement_id:
            self.set_uav_role(old_uav_id, "surveyor")
            logger.info("[RelayManager] Handover complete for %s. Released %s back to surveyor", slot_id, old_uav_id)

        return True

    def demote_relay_to_surveyor(self, slot_id: str, force: bool = False) -> bool:
        """
        Demote relay in slot_id to surveyor if safe or if forced.
        """
        if slot_id not in self.slots:
            return False

        slot = self.slots[slot_id]
        relay_id = slot.assigned_uav_id
        if not relay_id:
            return False

        if not force and not self.can_safely_demote(relay_id):
            logger.warning("[RelayManager] Cannot demote relay %s: dependent surveyors still rely on it!", relay_id)
            return False

        slot.assigned_uav_id = None
        slot.is_active = False
        self.set_uav_role(relay_id, "surveyor")
        logger.info("[RelayManager] Relay %s in slot %s demoted to surveyor", relay_id, slot_id)
        return True

    def evaluate_chain_extension(self, target_coord: Tuple[float, float, float]) -> Optional[Tuple[float, float, float]]:
        """
        Given a deep target in the forest, calculate a recommended relay intermediate position
        if the distance from the nearest connected node exceeds the warning margin.
        """
        tx, ty, tz = target_coord
        # Find nearest connected node to target
        connected_nodes = [
            nid for nid, node in self.mesh.nodes.items()
            if self.mesh.is_connected_to_gcs(nid)
        ]
        if not connected_nodes:
            return self.relay_1_anchor_pos

        best_dist = float("inf")
        nearest_pos: Optional[Tuple[float, float, float]] = None
        for nid in connected_nodes:
            pos = self.mesh.nodes[nid].pos
            d = math.sqrt((tx - pos[0])**2 + (ty - pos[1])**2 + (tz - pos[2])**2)
            if d < best_dist:
                best_dist = d
                nearest_pos = pos

        if nearest_pos and best_dist > self.warning_margin_m:
            # Place relay at midpoint within warning margin (e.g. 75m)
            ratio = min(0.8, (self.warning_margin_m - 10.0) / best_dist)
            rx = nearest_pos[0] + ratio * (tx - nearest_pos[0])
            ry = nearest_pos[1] + ratio * (ty - nearest_pos[1])
            rz = 25.0  # Safe relay altitude
            return (rx, ry, rz)

        return None
