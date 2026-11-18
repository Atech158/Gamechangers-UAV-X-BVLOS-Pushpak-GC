"""
Global Chunk Map for UAV-X Swarm.
Maintains the global forest partition, GCS authoritative state, versioned synchronization,
and distributed conflict resolution.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Dict, List, Optional, Tuple

from uavx.search.chunk_types import ChunkMetadata, ChunkState

logger = logging.getLogger(__name__)


class GlobalChunkMap:
    """
    Forest arena partition into discrete chunks with lease management and versioning.
    Default forest: X [-250, 250], Y [-250, 250], default chunk size: 50m (100 chunks).
    """

    def __init__(
        self,
        x_min: float = -250.0,
        x_max: float = 250.0,
        y_min: float = -250.0,
        y_max: float = 250.0,
        chunk_size_m: float = 50.0,
        default_lease_duration_s: float = 120.0,
        is_gcs_authoritative: bool = False,
    ):
        self.x_min = x_min
        self.x_max = x_max
        self.y_min = y_min
        self.y_max = y_max
        self.chunk_size_m = chunk_size_m
        self.default_lease_duration_s = default_lease_duration_s
        self.is_gcs_authoritative = is_gcs_authoritative

        self.num_chunks_x = int(math.ceil((x_max - x_min) / chunk_size_m))
        self.num_chunks_y = int(math.ceil((y_max - y_min) / chunk_size_m))
        self.total_chunks = self.num_chunks_x * self.num_chunks_y

        self.chunks: Dict[str, ChunkMetadata] = {}
        self._initialize_grid()

    def _initialize_grid(self) -> None:
        """Create the grid partition and chunk metadata entries."""
        for ix in range(self.num_chunks_x):
            c_xmin = self.x_min + ix * self.chunk_size_m
            c_xmax = min(self.x_max, c_xmin + self.chunk_size_m)
            for iy in range(self.num_chunks_y):
                c_ymin = self.y_min + iy * self.chunk_size_m
                c_ymax = min(self.y_max, c_ymin + self.chunk_size_m)
                chunk_id = f"chunk_{ix}_{iy}"
                center_x = (c_xmin + c_xmax) / 2.0
                center_y = (c_ymin + c_ymax) / 2.0
                self.chunks[chunk_id] = ChunkMetadata(
                    chunk_id=chunk_id,
                    x_min=c_xmin,
                    x_max=c_xmax,
                    y_min=c_ymin,
                    y_max=c_ymax,
                    center_x=center_x,
                    center_y=center_y,
                    state=ChunkState.UNSCANNED,
                    version=1,
                    updated_at_s=time.time(),
                )

    def get_chunk(self, chunk_id: str) -> Optional[ChunkMetadata]:
        """Retrieve chunk by ID."""
        return self.chunks.get(chunk_id)

    def get_chunk_at(self, x: float, y: float) -> Optional[ChunkMetadata]:
        """Find which chunk contains coordinates (x, y)."""
        if not (self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max):
            return None
        ix = int((x - self.x_min) // self.chunk_size_m)
        iy = int((y - self.y_min) // self.chunk_size_m)
        ix = min(max(0, ix), self.num_chunks_x - 1)
        iy = min(max(0, iy), self.num_chunks_y - 1)
        return self.chunks.get(f"chunk_{ix}_{iy}")

    def get_available_chunks(self, now_s: Optional[float] = None) -> List[ChunkMetadata]:
        """Return all chunks that are eligible for assignment/leasing."""
        t = now_s if now_s is not None else time.time()
        return [c for c in self.chunks.values() if c.is_available(t)]

    def get_chunks_assigned_to(self, uav_id: str) -> List[ChunkMetadata]:
        """Return all chunks currently leased or assigned to a specific UAV."""
        return [c for c in self.chunks.values() if c.assigned_uav == uav_id]

    def reserve_chunk(
        self,
        chunk_id: str,
        uav_id: str,
        duration_s: Optional[float] = None,
        now_s: Optional[float] = None,
    ) -> bool:
        """
        Request or grant a lease for an available chunk.
        Prevents duplicate reservations and sets lease expiration.
        """
        t = now_s if now_s is not None else time.time()
        chunk = self.chunks.get(chunk_id)
        if not chunk:
            return False

        if not chunk.is_available(t):
            # Already active and lease has not expired
            if chunk.lease_holder == uav_id:
                # Renew existing lease
                dur = duration_s or self.default_lease_duration_s
                chunk.lease_expires_at_s = t + dur
                chunk.updated_at_s = t
                chunk.version += 1
                return True
            logger.warning("[GlobalChunkMap] Cannot reserve %s for %s: currently held by %s",
                           chunk_id, uav_id, chunk.lease_holder)
            return False

        dur = duration_s or self.default_lease_duration_s
        chunk.state = ChunkState.RESERVED
        chunk.assigned_uav = uav_id
        chunk.lease_holder = uav_id
        chunk.lease_expires_at_s = t + dur
        chunk.updated_at_s = t
        chunk.version += 1
        logger.info("[GlobalChunkMap] Chunk %s reserved for %s (lease: %.1fs)", chunk_id, uav_id, dur)
        return True

    def start_scanning(self, chunk_id: str, uav_id: str, now_s: Optional[float] = None) -> bool:
        """Transition chunk from RESERVED to IN_PROGRESS."""
        t = now_s if now_s is not None else time.time()
        chunk = self.chunks.get(chunk_id)
        if not chunk or not chunk.is_lease_valid(uav_id, t):
            return False
        chunk.state = ChunkState.IN_PROGRESS
        chunk.updated_at_s = t
        chunk.version += 1
        return True

    def release_chunk(
        self,
        chunk_id: str,
        uav_id: str,
        reason_state: ChunkState = ChunkState.INTERRUPTED,
        reason: Optional[str] = None,
        now_s: Optional[float] = None,
    ) -> bool:
        """Release lease, clearing holder and marking state."""
        t = now_s if now_s is not None else time.time()
        chunk = self.chunks.get(chunk_id)
        if not chunk:
            return False

        if chunk.lease_holder != uav_id and not self.is_gcs_authoritative:
            logger.warning("[GlobalChunkMap] %s cannot release %s owned by %s", uav_id, chunk_id, chunk.lease_holder)
            return False

        chunk.state = reason_state
        chunk.lease_holder = None
        chunk.lease_expires_at_s = None
        chunk.assigned_uav = None
        chunk.rescan_reason = reason
        chunk.updated_at_s = t
        chunk.version += 1
        logger.info("[GlobalChunkMap] Chunk %s released by %s -> state %s (%s)", chunk_id, uav_id, reason_state, reason)
        return True

    def update_progress(
        self,
        chunk_id: str,
        uav_id: str,
        progress_fraction: float,
        subcells_scanned: int,
        discovered_markers: List[int],
        scan_quality: float = 1.0,
        now_s: Optional[float] = None,
    ) -> bool:
        """Update progress summary for a currently leased chunk."""
        t = now_s if now_s is not None else time.time()
        chunk = self.chunks.get(chunk_id)
        if not chunk:
            return False

        if chunk.lease_holder != uav_id and not self.is_gcs_authoritative:
            return False

        chunk.progress_fraction = max(chunk.progress_fraction, min(1.0, progress_fraction))
        chunk.subcells_scanned = max(chunk.subcells_scanned, subcells_scanned)
        chunk.scan_quality = scan_quality
        for mid in discovered_markers:
            if mid not in chunk.discovered_marker_ids:
                chunk.discovered_marker_ids.append(mid)

        chunk.updated_at_s = t
        chunk.version += 1
        return True

    def apply_authoritative_update(self, incoming: ChunkMetadata) -> bool:
        """
        Merge an incoming chunk update with conflict resolution.
        RULES:
        1. Higher version always wins.
        2. Equal version: newer timestamp wins.
        3. Stale packets (lower version or older timestamp) are REJECTED.
        4. GCS committed state (COMPLETED) cannot be overturned by non-authoritative stale updates.
        """
        local = self.chunks.get(incoming.chunk_id)
        if not local:
            self.chunks[incoming.chunk_id] = incoming
            return True

        # Check staleness
        if incoming.version < local.version:
            logger.debug("[GlobalChunkMap] Rejected stale update for %s: incoming v%d < local v%d",
                         incoming.chunk_id, incoming.version, local.version)
            return False

        if incoming.version == local.version:
            if incoming.updated_at_s <= local.updated_at_s:
                return False

        # Protect completed state from regression
        if local.state == ChunkState.COMPLETED and incoming.state in (ChunkState.UNSCANNED, ChunkState.IN_PROGRESS):
            if not self.is_gcs_authoritative:
                logger.warning("[GlobalChunkMap] Rejecting attempt to regress COMPLETED chunk %s", incoming.chunk_id)
                return False

        # Apply update
        local.state = incoming.state
        local.assigned_uav = incoming.assigned_uav
        local.lease_holder = incoming.lease_holder
        local.lease_expires_at_s = incoming.lease_expires_at_s
        local.progress_fraction = max(local.progress_fraction, incoming.progress_fraction)
        local.subcells_scanned = max(local.subcells_scanned, incoming.subcells_scanned)
        local.scan_quality = incoming.scan_quality
        for mid in incoming.discovered_marker_ids:
            if mid not in local.discovered_marker_ids:
                local.discovered_marker_ids.append(mid)
        local.version = incoming.version
        local.updated_at_s = incoming.updated_at_s
        local.rescan_reason = incoming.rescan_reason
        return True

    def check_lease_expirations(self, now_s: Optional[float] = None) -> List[str]:
        """Identify and expire any stale leases across the grid."""
        t = now_s if now_s is not None else time.time()
        expired: List[str] = []
        for cid, chunk in self.chunks.items():
            if chunk.state in (ChunkState.RESERVED, ChunkState.IN_PROGRESS):
                if chunk.lease_expires_at_s is not None and t > chunk.lease_expires_at_s:
                    logger.warning("[GlobalChunkMap] Lease expired for chunk %s (holder %s)", cid, chunk.lease_holder)
                    chunk.state = ChunkState.INTERRUPTED
                    chunk.lease_holder = None
                    chunk.lease_expires_at_s = None
                    chunk.assigned_uav = None
                    chunk.version += 1
                    chunk.updated_at_s = t
                    chunk.rescan_reason = "lease_expired"
                    expired.append(cid)
        return expired

    def request_lease(
        self,
        chunk_id: str,
        uav_id: str,
        lease_duration_s: Optional[float] = None,
        now_s: Optional[float] = None,
    ) -> bool:
        """Alias for reserve_chunk."""
        return self.reserve_chunk(chunk_id, uav_id, duration_s=lease_duration_s, now_s=now_s)

    def expire_stale_leases(self, now_s: Optional[float] = None) -> List[str]:
        """Alias for check_lease_expirations."""
        return self.check_lease_expirations(now_s=now_s)

    def revoke_lease(
        self,
        chunk_id: str,
        reason: Optional[str] = None,
        now_s: Optional[float] = None,
    ) -> bool:
        """Revoke an active lease on a chunk."""
        chunk = self.chunks.get(chunk_id)
        holder = chunk.lease_holder if chunk and chunk.lease_holder else (chunk.assigned_uav if chunk and chunk.assigned_uav else "")
        return self.release_chunk(
            chunk_id=chunk_id,
            uav_id=holder,
            reason_state=ChunkState.INTERRUPTED,
            reason=reason,
            now_s=now_s,
        )

    def apply_remote_update(self, update_data: Dict[str, Any] | ChunkMetadata) -> bool:
        """Apply remote dictionary update or ChunkMetadata update."""
        if isinstance(update_data, dict):
            cid = update_data["chunk_id"]
            meta = self.chunks.get(cid)
            if not meta:
                return False
            updated = ChunkMetadata(
                chunk_id=cid,
                x_min=meta.x_min,
                x_max=meta.x_max,
                y_min=meta.y_min,
                y_max=meta.y_max,
                center_x=meta.center_x,
                center_y=meta.center_y,
                state=ChunkState(update_data.get("state", meta.state.value)),
                assigned_uav=update_data.get("assigned_uav", meta.assigned_uav),
                lease_holder=update_data.get("lease_holder", meta.lease_holder),
                lease_expires_at_s=update_data.get("lease_expires_at_s", meta.lease_expires_at_s),
                progress_fraction=update_data.get("progress_fraction", meta.progress_fraction),
                subcells_scanned=update_data.get("subcells_scanned", meta.subcells_scanned),
                scan_quality=update_data.get("scan_quality", meta.scan_quality),
                discovered_marker_ids=update_data.get("discovered_marker_ids", meta.discovered_marker_ids),
                version=int(update_data.get("version", meta.version)),
                updated_at_s=float(update_data.get("updated_at_s", time.time())),
                rescan_reason=update_data.get("rescan_reason", meta.rescan_reason),
            )
            return self.apply_authoritative_update(updated)
        return self.apply_authoritative_update(update_data)


    def get_completion_summary(self) -> Dict[str, Any]:
        """Summary of grid completion for GCS reporting."""
        total = len(self.chunks)
        completed = sum(1 for c in self.chunks.values() if c.state == ChunkState.COMPLETED)
        in_progress = sum(1 for c in self.chunks.values() if c.state == ChunkState.IN_PROGRESS)
        unscanned = sum(1 for c in self.chunks.values() if c.state == ChunkState.UNSCANNED)
        markers = set()
        for c in self.chunks.values():
            markers.update(c.discovered_marker_ids)

        return {
            "total_chunks": total,
            "completed_chunks": completed,
            "in_progress_chunks": in_progress,
            "unscanned_chunks": unscanned,
            "completion_ratio": completed / max(1, total),
            "total_unique_markers_found": len(markers),
            "discovered_marker_ids": sorted(list(markers)),
        }
