"""
Physical <-> Network Bridge Module (Module 5 in architecture.md).
Translates PX4/Gazebo 3D positions into ns-3 mobility updates, constructs the dynamic
connectivity graph with link weights for RelayManager, and measures comms downtime.
"""

from __future__ import annotations
import logging
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from uavx.config import MissionConfig
from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.network.ns3_client import NS3Client, LinkState
from uavx.network.los_calculator import load_obstacles_from_sdf
from uavx.relay.relay_manager import LinkQuality, RelayManager


logger = logging.getLogger(__name__)


class PhysicalNetworkBridge:
    """
    Synchronizes physical simulation domain (PX4/Gazebo) with network domain (ns-3).
    """

    def __init__(self, config: MissionConfig, ns3_client: NS3Client, relay_manager: RelayManager,
                 world_sdf_path: str = ""):
        self.config = config
        self.ns3_client = ns3_client
        self.relay_manager = relay_manager
        self.gcs = config.gcs

        # Origin reference for local Cartesian projection (GCS GPS position)
        self.origin_lat = config.gcs.latitude_deg
        self.origin_lon = config.gcs.longitude_deg
        self.origin_alt = config.gcs.altitude_m

        # Set fixed GCS position in ns-3
        self.ns3_client.update_node_position(self.gcs.id, self.gcs.local_x_m, self.gcs.local_y_m, self.gcs.local_z_m)

        # Load world obstacles for LoS-aware propagation
        if world_sdf_path:
            obstacles = load_obstacles_from_sdf(world_sdf_path)
            self.ns3_client.set_obstacles(obstacles)
            logger.info("[Bridge] Loaded %d obstacles from '%s' for LoS computation.", len(obstacles), world_sdf_path)

        # Comms downtime tracking per UAV
        # uav_id -> timestamp when disconnected; or None if currently connected
        self._disconnection_start_times: Dict[str, Optional[float]] = {}
        self.total_comms_downtime_s: float = 0.0

    def gps_to_local_cartesian(self, lat_deg: float, lon_deg: float, alt_m: float) -> Tuple[float, float, float]:
        """
        Convert WGS84 GPS latitude/longitude/altitude to local flat Cartesian (x=East, y=North, z=Up)
        relative to the arena origin coordinates.
        """
        from uavx.coordinates import gps_to_local_xy
        east_x, north_y = gps_to_local_xy(lat_deg, lon_deg)
        up_z = alt_m - self.origin_alt

        return east_x, north_y, up_z

    def local_cartesian_to_gps(self, x_m: float, y_m: float, z_m: float) -> Tuple[float, float, float]:
        """
        Convert local Cartesian (x=East, y=North, z=Up) back to WGS84 GPS latitude/longitude/altitude.
        """
        from uavx.coordinates import local_xy_to_gps
        lat_deg, lon_deg = local_xy_to_gps(x_m, y_m)
        alt_m = self.origin_alt + z_m
        return lat_deg, lon_deg, alt_m

    def update_uav_physical_state(self, uav_id: str, telemetry: UAVTelemetryState) -> Tuple[float, float, float]:
        """
        Convert live UAV telemetry into Cartesian coordinates and update ns-3 mobility model.
        """
        # If valid GPS exists, project to Cartesian; else fallback to 0.0, 0.0
        if telemetry.latitude_deg != 0.0 or telemetry.longitude_deg != 0.0:
            x, y, z = self.gps_to_local_cartesian(
                telemetry.latitude_deg,
                telemetry.longitude_deg,
                telemetry.relative_altitude_m + self.origin_alt,
            )
        else:
            # Look up configured home position if on ground/starting
            cfg_uav = next((u for u in self.config.fleet if u.id == uav_id), None)
            if cfg_uav:
                x, y, z = cfg_uav.home_position.x, cfg_uav.home_position.y, cfg_uav.home_position.z
            else:
                x, y, z = 0.0, 0.0, 0.0

        self.ns3_client.update_node_position(uav_id, x, y, z)
        return x, y, z

    async def sync_tick(self, telemetry_map: Dict[str, UAVTelemetryState], now_s: float) -> Dict[str, Dict[str, LinkQuality]]:
        """
        Execute one bridge synchronization tick:
        1. Push all latest physical positions into ns-3 mobility model.
        2. Run network propagation step in ns-3.
        3. Build the 2-way adjacency graph with LinkQuality objects.
        4. Push graph to RelayManager.
        5. Track and compute comms downtime for isolated UAVs.
        """
        # 1. Update physical positions for all known fleet UAVs
        for uav in self.config.fleet:
            telem = telemetry_map.get(uav.id)
            if telem:
                self.update_uav_physical_state(uav.id, telem)

        # 2. Step ns-3 comms simulation
        link_states: List[LinkState] = await self.ns3_client.step_simulation()

        # 3. Construct adjacency graph
        graph: Dict[str, Dict[str, LinkQuality]] = {}

        for ls in link_states:
            if ls.node_a not in graph:
                graph[ls.node_a] = {}
            if ls.node_b not in graph:
                graph[ls.node_b] = {}

            lq = LinkQuality(
                loss_rate=ls.loss_rate,
                latency_ms=ls.latency_ms,
                rssi_dbm=ls.rssi_dbm,
                is_connected=ls.is_connected,
                distance_m=ls.distance_m,
            )
            # Bidirectional symmetric channel assumption
            graph[ls.node_a][ls.node_b] = lq
            graph[ls.node_b][ls.node_a] = lq

        # 4. Feed connectivity graph to RelayManager
        self.relay_manager.update_connectivity_graph(graph)

        # 5. Track Comms Downtime
        self._update_downtime_tracking(now_s)

        return graph

    def _update_downtime_tracking(self, now_s: float) -> None:
        """
        Evaluate if any active surveyor/relay UAV is currently isolated (no route to GCS).
        Accumulate downtime duration into total_comms_downtime_s.
        """
        for uav in self.config.fleet:
            role = self.relay_manager.roles.get(uav.id)
            # Only monitor active operational UAVs (skip inactive/reserve if not airborne)
            if role in ("surveyor", "relay"):
                route = self.relay_manager.find_route_to_gcs(uav.id)
                has_route = route is not None and len(route) >= 2

                if not has_route:
                    # Node is currently isolated
                    if self._disconnection_start_times.get(uav.id) is None:
                        self._disconnection_start_times[uav.id] = now_s
                        logger.warning("[Bridge] UAV %s lost end-to-end connection to GCS!", uav.id)
                else:
                    # Node is connected
                    start_t = self._disconnection_start_times.get(uav.id)
                    if start_t is not None:
                        downtime = now_s - start_t
                        self.total_comms_downtime_s += downtime
                        self._disconnection_start_times[uav.id] = None
                        logger.info("[Bridge] UAV %s connection to GCS restored (Downtime: %.2fs)", uav.id, downtime)
