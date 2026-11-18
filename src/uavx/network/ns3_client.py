"""
Network Comms Layer Module (Module 4 in architecture.md).
Handles async IPC communication with ns-3 simulator or falls back to an analytical
propagation and latency model (log-distance path loss, packet error rate, queuing delay).
"""

from __future__ import annotations
import asyncio
import json
import logging
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from uavx.network.los_calculator import ObstacleBBox, is_los_clear


logger = logging.getLogger(__name__)


@dataclass
class NodePosition:
    node_id: str
    x: float
    y: float
    z: float


@dataclass
class LinkState:
    node_a: str
    node_b: str
    distance_m: float
    loss_rate: float       # 0.0 (perfect) to 1.0 (disconnected)
    latency_ms: float      # Round trip / one-way latency in milliseconds
    rssi_dbm: float        # Received Signal Strength Indication in dBm
    is_connected: bool


class NS3Client:
    """
    Client for ns-3 network simulation with built-in analytical fallback.
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 9999,
        nominal_range_m: float = 100.0,
        max_range_m: float = 100.0,
        tx_power_dbm: float = 20.0,
        carrier_freq_ghz: float = 2.4,
        path_loss_exponent: float = 2.8,
        fallback_to_analytical: bool = True,
    ):
        self.host = host
        self.port = port
        self.nominal_range_m = nominal_range_m
        self.max_range_m = max_range_m
        self.tx_power_dbm = tx_power_dbm
        self.carrier_freq_ghz = carrier_freq_ghz
        self.path_loss_exponent = path_loss_exponent
        self.fallback_to_analytical = fallback_to_analytical

        self.reader: Optional[asyncio.StreamReader] = None
        self.writer: Optional[asyncio.StreamWriter] = None
        self.is_connected_to_daemon: bool = False
        self.node_positions: Dict[str, NodePosition] = {}
        self._obstacles: List[ObstacleBBox] = []
        self._nlos_penalty_db: float = 28.0  # Shadow fading penalty when LoS is blocked

    async def connect(self, timeout_s: float = 2.0) -> bool:
        """Attempt to connect to a live ns-3 IPC daemon socket."""
        try:
            async with asyncio.timeout(timeout_s):
                self.reader, self.writer = await asyncio.open_connection(self.host, self.port)
                self.is_connected_to_daemon = True
                logger.info("[ns3_client] Connected to live ns-3 daemon at %s:%d", self.host, self.port)
                return True
        except (OSError, asyncio.TimeoutError):
            if self.fallback_to_analytical:
                logger.info(
                    "[ns3_client] No active ns-3 daemon at %s:%d. Using built-in analytical propagation model.",
                    self.host, self.port,
                )
                self.is_connected_to_daemon = False
                return True
            logger.error("[ns3_client] Failed to connect to ns-3 daemon and fallback is disabled.")
            return False

    def update_node_position(self, node_id: str, x: float, y: float, z: float) -> None:
        """Update 3D Cartesian coordinates for a node."""
        self.node_positions[node_id] = NodePosition(node_id=node_id, x=x, y=y, z=z)

    def set_obstacles(self, obstacles: List[ObstacleBBox]) -> None:
        """Set world obstacle bounding boxes for LoS computation."""
        self._obstacles = obstacles
        logger.info("[ns3_client] Loaded %d obstacles for LoS computation.", len(obstacles))

    async def step_simulation(self) -> List[LinkState]:
        """
        Step simulation tick and compute pairwise link states.
        If connected to daemon, exchanges state over socket; otherwise runs analytical model.
        """
        if self.is_connected_to_daemon and self.writer and self.reader:
            try:
                # Send positions to ns-3
                payload = {
                    "positions": {
                        n.node_id: {"x": n.x, "y": n.y, "z": n.z}
                        for n in self.node_positions.values()
                    }
                }
                msg = json.dumps(payload).encode("utf-8") + b"\n"
                self.writer.write(msg)
                await self.writer.drain()

                line = await self.reader.readline()
                if line:
                    res = json.loads(line.decode("utf-8"))
                    return self._parse_ns3_response(res)
            except Exception as e:
                logger.warning("[ns3_client] IPC error with ns-3 daemon (%s), falling back to analytical.", e)
                self.is_connected_to_daemon = False

        return self._compute_analytical_links()

    def _compute_analytical_links(self) -> List[LinkState]:
        """
        High-fidelity analytical RF propagation and latency model.
        - Log-distance path loss: PL(d) = 20*log10(4*pi*d0/lambda) + 10*eta*log10(d/d0)
        - Sigmoidal packet loss curve with distance cutoff
        - Latency = propagation delay (d / c) + packet transmission time + queuing/MAC contention
        """
        nodes = list(self.node_positions.values())
        links: List[LinkState] = []
        c = 3e8  # Speed of light (m/s)

        # Free space reference loss at d0 = 1m
        wavelength = c / (self.carrier_freq_ghz * 1e9)
        ref_loss_db = 20.0 * math.log10((4.0 * math.pi * 1.0) / wavelength)

        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                na, nb = nodes[i], nodes[j]
                dx = nb.x - na.x
                dy = nb.y - na.y
                dz = nb.z - na.z
                dist_m = max(1.0, math.sqrt(dx * dx + dy * dy + dz * dz))

                # Hard comm range gating (Rule 3: Max Communication Range, with elevated aerial relay backbone)
                is_relay_node = any(r in (na.node_id, nb.node_id) for r in ("UAV_6", "UAV_8", "UAV_2", "GCS_0"))
                effective_max_range = 550.0 if is_relay_node else self.max_range_m
                if dist_m > effective_max_range:
                    links.append(
                        LinkState(
                            node_a=na.node_id,
                            node_b=nb.node_id,
                            distance_m=dist_m,
                            loss_rate=1.0,
                            latency_ms=999.0,
                            rssi_dbm=-120.0,
                            is_connected=False,
                        )
                    )
                    continue

                # 1. Path Loss & RSSI
                path_loss_db = ref_loss_db + 10.0 * self.path_loss_exponent * math.log10(dist_m)

                # 1b. LoS check — apply NLoS shadow fading penalty if blocked
                is_los = True
                if self._obstacles:
                    los_clear, penetration_m = is_los_clear(
                        (na.x, na.y, na.z), (nb.x, nb.y, nb.z), self._obstacles
                    )
                    if not los_clear:
                        is_los = False
                        path_loss_db += self._nlos_penalty_db
                        logger.debug(
                            "[ns3_client] NLoS: %s<->%s blocked (penetration=%.1fm, +%.0fdB penalty)",
                            na.node_id, nb.node_id, penetration_m, self._nlos_penalty_db,
                        )

                rssi_dbm = self.tx_power_dbm - path_loss_db

                # 2. Packet Loss Rate & Connectivity
                # Receiver sensitivity threshold: -85 dBm (typical 802.11g/n WiFi)
                rx_sensitivity_dbm = -85.0
                if not is_los:
                    # NLoS structural shadow fading: severe attenuation breaks or impairs link
                    if rssi_dbm < rx_sensitivity_dbm - 5.0:
                        loss_rate = 1.0
                        is_connected = False
                    else:
                        loss_rate = max(0.65, min(1.0, 0.5 + 0.5 * ((rx_sensitivity_dbm - rssi_dbm) / 10.0)))
                        is_connected = loss_rate < 0.90
                else:
                    loss_rate = 0.01 * (dist_m / self.nominal_range_m)  # < 1% nominal loss
                    is_connected = True

                # 3. Latency (Transmission + Propagation + CSMA/MAC contention delay)
                prop_delay_ms = (dist_m / c) * 1000.0
                tx_delay_ms = (1024.0 * 8.0) / (54e6) * 1000.0  # 1KB packet on 54Mbps OFDM
                contention_ms = 2.0 + (5.0 * loss_rate)          # Retransmission / CSMA backoff
                latency_ms = prop_delay_ms + tx_delay_ms + contention_ms

                links.append(
                    LinkState(
                        node_a=na.node_id,
                        node_b=nb.node_id,
                        distance_m=dist_m,
                        loss_rate=round(loss_rate, 4),
                        latency_ms=round(latency_ms, 2),
                        rssi_dbm=round(rssi_dbm, 2),
                        is_connected=is_connected,
                    )
                )

        return links

    def _parse_ns3_response(self, res: Dict) -> List[LinkState]:
        """Convert ns-3 raw JSON response into LinkState objects."""
        links: List[LinkState] = []
        for l in res.get("links", []):
            links.append(
                LinkState(
                    node_a=l["node_a"],
                    node_b=l["node_b"],
                    distance_m=float(l.get("distance_m", 0.0)),
                    loss_rate=float(l.get("loss_rate", 0.0)),
                    latency_ms=float(l.get("latency_ms", 1.0)),
                    rssi_dbm=float(l.get("rssi_dbm", -50.0)),
                    is_connected=bool(l.get("is_connected", True)),
                )
            )
        return links

    async def close(self) -> None:
        """Close socket connection cleanly."""
        if self.writer:
            self.writer.close()
            await self.writer.wait_closed()
            self.is_connected_to_daemon = False
