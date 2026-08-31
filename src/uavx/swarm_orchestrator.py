"""
Swarm Orchestrator Module.
Central simulation engine coordinating flight guidance, dynamic relay mesh positioning,
physical<->network bridging, failure handling, packet routing, and metrics logging.
"""

from __future__ import annotations
import asyncio
import logging
import math
import signal
import sys
import time
from typing import Dict, List, Optional, Tuple

from uavx.config import MissionConfig, PointOfInterest, UAVConfig
from uavx.flight.mavsdk_interface import MAVSDKInterface, UAVTelemetryState
from uavx.planner.mission_planner import MissionPlanner, PoITaskState
from uavx.safety.safety_monitor import SafetyMonitor, SafetyViolation
from uavx.relay.relay_manager import RelayManager, SwarmPacket
from uavx.reconfig.reconfig_handler import ReconfigurationHandler, FailureEvent
from uavx.network.ns3_client import NS3Client
from uavx.bridge.physical_network_bridge import PhysicalNetworkBridge
from uavx.telemetry.metrics_logger import MetricsLogger, SwarmMetricsSummary


logger = logging.getLogger(__name__)


class SwarmOrchestrator:
    """
    Coordinates multi-UAV mission execution across flight, comms, and safety layers.
    """

    def __init__(self, config: MissionConfig, sim_mode: str = "sitl"):
        self.config = config
        self.sim_mode = sim_mode.lower()  # "sitl" or "mock"
        self._running = False
        self._shutdown_event = asyncio.Event()

        # Core subsystem instances
        self.planner = MissionPlanner(config)
        self.safety = SafetyMonitor(config.safety)
        self.relay_manager = RelayManager(config)
        self.reconfig = ReconfigurationHandler(config, self.relay_manager, self.planner)
        self.metrics_logger = MetricsLogger(config.logging)
        self.ns3_client = NS3Client(
            nominal_range_m=config.comms.default_nominal_range_m,
            max_range_m=config.comms.default_nominal_range_m * 1.4,
            fallback_to_analytical=True,
        )
        self.bridge = PhysicalNetworkBridge(config, self.ns3_client, self.relay_manager)

        # MAVSDK interfaces per UAV
        self.drones: Dict[str, MAVSDKInterface] = {}
        self.telemetry_map: Dict[str, UAVTelemetryState] = {}
        for u in config.fleet:
            self.drones[u.id] = MAVSDKInterface(
                uav_id=u.id,
                grpc_port=u.grpc_port,
                mavlink_address=u.mavlink_address,
                mavlink_udp_port=u.mavlink_udp_port,
            )
            self.telemetry_map[u.id] = self.drones[u.id].state

        # Surveyor arrival & dwell tracking: uav_id -> arrival_timestamp_s
        self._surveyor_dwell_starts: Dict[str, float] = {}

    async def initialize(self) -> bool:
        """Connect to network simulation and all configured UAV autopilots."""
        logger.info("Initializing Swarm Orchestrator (Mode: %s)...", self.sim_mode.upper())

        # 1. Connect ns-3 client
        await self.ns3_client.connect()

        # 2. In SITL mode, connect to MAVSDK / PX4 instances
        if self.sim_mode == "sitl":
            connect_tasks = [drone.connect(timeout_s=15.0) for drone in self.drones.values()]
            results = await asyncio.gather(*connect_tasks, return_exceptions=True)
            connected_count = sum(1 for r in results if r is True)
            logger.info("Connected to %d/%d PX4 SITL instances.", connected_count, len(self.drones))
        else:
            # Mock mode: synthesize connected states from configured home positions
            logger.info("Mock mode active: initializing simulated fleet telemetry from home positions.")
            for u in self.config.fleet:
                lat, lon, alt = self.bridge.local_cartesian_to_gps(u.home_position.x, u.home_position.y, u.home_position.z)
                self.telemetry_map[u.id].connected = True
                self.telemetry_map[u.id].latitude_deg = lat
                self.telemetry_map[u.id].longitude_deg = lon
                self.telemetry_map[u.id].relative_altitude_m = 0.0
                self.telemetry_map[u.id].battery_percentage = 100.0

        # 3. Perform initial task assignment
        assignments = self.planner.assign_initial_tasks()
        logger.info("Initial surveyor assignments: %s", assignments)

        self._running = True
        return True

    async def takeoff_fleet(self, target_alt_m: float = 15.0) -> None:
        """Command active surveyors and relays to take off to mission altitude."""
        logger.info("Initiating fleet takeoff to %.1f m...", target_alt_m)
        takeoff_tasks = []

        for uav_id, drone in self.drones.items():
            role = self.relay_manager.roles.get(uav_id)
            if role in ("surveyor", "relay"):
                if self.sim_mode == "sitl":
                    takeoff_tasks.append(drone.takeoff(altitude_m=target_alt_m))
                else:
                    self.telemetry_map[uav_id].in_air = True
                    self.telemetry_map[uav_id].armed = True
                    self.telemetry_map[uav_id].relative_altitude_m = target_alt_m

        if takeoff_tasks:
            await asyncio.gather(*takeoff_tasks, return_exceptions=True)
        await asyncio.sleep(2.0)
        logger.info("Fleet takeoff sequence completed.")

    def compute_relay_waypoints(self) -> Dict[str, Tuple[float, float, float]]:
        """
        Compute dynamic intermediate mesh waypoints for relay UAVs.
        Places relays along the geometric vector between active surveyors and GCS.
        """
        relay_waypoints: Dict[str, Tuple[float, float, float]] = {}
        active_relays = [u_id for u_id, r in self.relay_manager.roles.items() if r == "relay"]
        active_surveyors = [u_id for u_id, r in self.relay_manager.roles.items() if r == "surveyor"]

        if not active_relays or not active_surveyors:
            return relay_waypoints

        # Compute average centroid of active surveyors
        surveyor_lats = [self.telemetry_map[s].latitude_deg for s in active_surveyors if self.telemetry_map[s].latitude_deg != 0.0]
        surveyor_lons = [self.telemetry_map[s].longitude_deg for s in active_surveyors if self.telemetry_map[s].longitude_deg != 0.0]

        if not surveyor_lats or not surveyor_lons:
            # Fallback to PoI centroid if telemetry not yet displaced
            target_pois = [t.poi for t in self.planner.tasks.values() if t.in_progress]
            if target_pois:
                avg_target_lat = sum(p.latitude_deg for p in target_pois) / len(target_pois)
                avg_target_lon = sum(p.longitude_deg for p in target_pois) / len(target_pois)
            else:
                avg_target_lat = self.config.gcs.latitude_deg
                avg_target_lon = self.config.gcs.longitude_deg
        else:
            avg_target_lat = sum(surveyor_lats) / len(surveyor_lats)
            avg_target_lon = sum(surveyor_lons) / len(surveyor_lons)

        gcs_lat = self.config.gcs.latitude_deg
        gcs_lon = self.config.gcs.longitude_deg

        # Distribute active relays uniformly between GCS and surveyor centroid
        num_relays = len(active_relays)
        for idx, relay_id in enumerate(active_relays):
            fraction = (idx + 1) / (num_relays + 1)
            target_lat = gcs_lat + fraction * (avg_target_lat - gcs_lat)
            target_lon = gcs_lon + fraction * (avg_target_lon - gcs_lon)
            target_alt = 20.0  # Safe relay cruise altitude
            relay_waypoints[relay_id] = (target_lat, target_lon, target_alt)

        return relay_waypoints

    async def execute_guidance_tick(self, now_s: float) -> None:
        """Direct surveyors to target PoIs and relays to mesh midpoint waypoints."""
        guidance_tasks = []

        # 1. Steer Relays to intermediate mesh waypoints
        relay_wps = self.compute_relay_waypoints()
        for relay_id, (w_lat, w_lon, w_alt) in relay_wps.items():
            if self.sim_mode == "sitl":
                drone = self.drones[relay_id]
                guidance_tasks.append(drone.goto_location(w_lat, w_lon, w_alt))
            else:
                # Mock mode: step position toward waypoint
                self._mock_step_toward(relay_id, w_lat, w_lon, w_alt, speed_mps=8.0, dt_s=0.1)

        # 2. Steer Surveyors to active PoIs and handle survey dwell
        for uav_id, role in self.relay_manager.roles.items():
            if role != "surveyor":
                continue

            # Find in-progress task for this surveyor
            assigned_task = next(
                (t for t in self.planner.tasks.values() if t.assigned_uav == uav_id and t.in_progress),
                None,
            )

            if not assigned_task:
                # Check if new task can be picked up
                pending = self.planner.get_pending_pois_by_priority()
                if pending:
                    assigned_task = pending[0]
                    assigned_task.in_progress = True
                    assigned_task.assigned_uav = uav_id
                    assigned_task.time_started_s = now_s
                    logger.info("[Orchestrator] %s assigned next POI: %s", uav_id, assigned_task.poi.id)
                else:
                    continue

            poi = assigned_task.poi
            telem = self.telemetry_map[uav_id]
            dist_to_poi = self._calc_distance_m(telem.latitude_deg, telem.longitude_deg, poi.latitude_deg, poi.longitude_deg)

            if self.sim_mode == "sitl":
                drone = self.drones[uav_id]
                guidance_tasks.append(drone.goto_location(poi.latitude_deg, poi.longitude_deg, 20.0))
            else:
                self._mock_step_toward(uav_id, poi.latitude_deg, poi.longitude_deg, 20.0, speed_mps=12.0, dt_s=0.1)

            # Check if surveyor arrived at PoI (<= 8m)
            if dist_to_poi <= 8.0:
                if uav_id not in self._surveyor_dwell_starts:
                    self._surveyor_dwell_starts[uav_id] = now_s
                    logger.info("[Orchestrator] %s arrived at %s. Starting survey dwell (%.1fs)...", uav_id, poi.id, poi.dwell_time_s)

                dwell_elapsed = now_s - self._surveyor_dwell_starts[uav_id]
                if dwell_elapsed >= poi.dwell_time_s:
                    # PoI survey completed -> generate payload packet
                    logger.info("[Orchestrator] %s completed survey at %s. Generating %d packets.", uav_id, poi.id, poi.payload_packets)
                    self.relay_manager.generate_poi_packet(uav_id, poi.id, poi.priority, poi.payload_packets * self.config.comms.packet_size_bytes)
                    self.planner.mark_poi_completed(poi.id, poi.payload_packets)
                    del self._surveyor_dwell_starts[uav_id]

        if guidance_tasks:
            await asyncio.gather(*guidance_tasks, return_exceptions=True)

    def _calc_distance_m(self, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """Equirectangular distance in meters."""
        if lat1 == 0.0 or lat2 == 0.0:
            return 9999.0
        d_lat = math.radians(lat2 - lat1) * 6371000.0
        mean_lat = math.radians((lat1 + lat2) / 2.0)
        d_lon = math.radians(lon2 - lon1) * 6371000.0 * math.cos(mean_lat)
        return math.sqrt(d_lat**2 + d_lon**2)

    def _mock_step_toward(self, uav_id: str, target_lat: float, target_lon: float, target_alt: float, speed_mps: float, dt_s: float) -> None:
        """Simulate kinematic step toward destination for dry-runs."""
        t = self.telemetry_map[uav_id]
        curr_dist = self._calc_distance_m(t.latitude_deg, t.longitude_deg, target_lat, target_lon)
        step_dist = speed_mps * dt_s

        if curr_dist <= step_dist:
            t.latitude_deg = target_lat
            t.longitude_deg = target_lon
        else:
            fraction = step_dist / curr_dist
            t.latitude_deg += fraction * (target_lat - t.latitude_deg)
            t.longitude_deg += fraction * (target_lon - t.longitude_deg)
        t.relative_altitude_m = target_alt
        t.in_air = True
        t.armed = True
        # Battery drain simulation
        t.battery_percentage = max(5.0, t.battery_percentage - (self.config.safety.battery.discharge_rate_per_min / 60.0 * dt_s))

    async def run(self, max_duration_s: Optional[float] = None) -> SwarmMetricsSummary:
        """Main simulation tick loop (10 Hz)."""
        await self.initialize()
        await self.takeoff_fleet()

        start_time = time.time()
        logger.info("=== UAV-X Swarm Mission Loop Started (Tick Rate: 10 Hz) ===")

        try:
            while self._running and not self._shutdown_event.is_set():
                now_s = time.time()
                elapsed = now_s - start_time

                # 1. Update Telemetry Map snapshot
                if self.sim_mode == "sitl":
                    for u_id, drone in self.drones.items():
                        self.telemetry_map[u_id] = drone.state

                # 2. Safety Monitor constraint checks
                for u_id, telem in self.telemetry_map.items():
                    self.safety.check_geofence(telem, now_s)
                    bat_viol = self.safety.check_battery(telem, now_s)
                    if bat_viol and bat_viol.violation_type == "BATTERY_CRITICAL":
                        self.reconfig.handle_battery_rth(u_id, now_s)
                        if self.sim_mode == "sitl":
                            asyncio.create_task(self.drones[u_id].return_to_launch())

                self.safety.check_swarm_separation(self.telemetry_map, now_s)

                # 3. Synchronize Bridge & ns-3 propagation
                await self.bridge.sync_tick(self.telemetry_map, now_s)

                # 4. Fault detection & Reconfiguration
                self.reconfig.process_tick(self.telemetry_map, self.relay_manager.connectivity_graph, now_s)

                # 5. Route pending PoI packets hop-by-hop
                self.relay_manager.route_packets_tick()

                # 6. Execute flight guidance
                await self.execute_guidance_tick(now_s)

                # 7. Check mission completion or timeout
                p_metrics = self.planner.calculate_mission_metrics()
                if p_metrics["completion_rate_percent"] >= 100.0:
                    logger.info("=== ALL POI MISSIONS COMPLETED SUCCESSFULLY! ===")
                    break

                if max_duration_s and elapsed >= max_duration_s:
                    logger.warning("=== Mission allotted time budget reached (%.1fs) ===", elapsed)
                    break

                await asyncio.sleep(self.config.mission.time_step_s)

        except asyncio.CancelledError:
            logger.info("Mission run cancelled by user.")
        finally:
            return await self.shutdown()

    async def shutdown(self) -> SwarmMetricsSummary:
        """Graceful teardown: commands landing, disconnects MAVSDK, and flushes final metrics."""
        self._running = False
        logger.info("Executing graceful swarm shutdown...")

        # 1. Command Land/Disarm across active instances
        if self.sim_mode == "sitl":
            land_tasks = [drone.land() for drone in self.drones.values() if drone.state.in_air]
            if land_tasks:
                await asyncio.gather(*land_tasks, return_exceptions=True)

            # Wait briefly and disconnect
            await asyncio.sleep(1.0)
            disconnect_tasks = [drone.disconnect() for drone in self.drones.values()]
            await asyncio.gather(*disconnect_tasks, return_exceptions=True)

        # 2. Close ns-3 client
        await self.ns3_client.close()

        # 3. Generate and export final evaluation metrics JSON
        summary = self.metrics_logger.generate_summary(
            self.planner,
            self.relay_manager,
            self.reconfig,
            self.safety,
            comms_downtime_s=self.bridge.total_comms_downtime_s,
        )
        self.metrics_logger.save_summary_json(summary)
        logger.info("=== Mission Shutdown Complete ===")
        return summary
