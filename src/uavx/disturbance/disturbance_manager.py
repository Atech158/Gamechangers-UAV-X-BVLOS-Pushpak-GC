"""
Disturbance Manager Module for UAV-X Swarm.
Centralized coordinator managing request validation, scheduling, 10 Hz tick execution,
lifecycle tracking, structured logging to disturbances.log, and scenario manifest export.
"""

from __future__ import annotations
import json
import logging
import math
import os
import time
from pathlib import Path
from typing import Dict, List, Optional, Any, Tuple, Set

from uavx.disturbance.models import (
    DisturbanceType,
    DisturbanceLifecycleState,
    DisturbanceErrorCode,
    DisturbanceRequest,
    DisturbanceEventRecord,
)
from uavx.disturbance.command_parser import DisturbanceCommandParser
from uavx.disturbance.scenario_manifest import ScenarioManifestBuilder

logger = logging.getLogger(__name__)


class DisturbanceManager:
    """
    Centralized disturbance injection manager for UAV-X missions.
    """

    def __init__(self, run_dir: Optional[str | Path] = None, run_id: str = "run_default"):
        self.run_dir = Path(run_dir) if run_dir else Path("logs")
        self.run_id = run_id
        self.log_file_path = self.run_dir / "disturbances.log"

        # Queues and State Trackers
        self.records: Dict[str, DisturbanceEventRecord] = {}
        self.scheduled_queue: List[DisturbanceRequest] = []
        self.active_events: Dict[str, DisturbanceEventRecord] = {}

        # Log file handle
        self._log_file = None
        self._ensure_log_file()

        # Link override state tracking (link_tuple -> { "orig_loss": float, "orig_conn": bool })
        self._active_link_overrides: Dict[Tuple[str, str], Dict[str, Any]] = {}

    def _ensure_log_file(self) -> None:
        """Initialize and open disturbances.log for line-buffered appending."""
        try:
            self.run_dir.mkdir(parents=True, exist_ok=True)
            self._log_file = open(self.log_file_path, mode="a", encoding="utf-8", buffering=1)
        except Exception as e:
            logger.error("[DisturbanceManager] Failed to open %s: %s", self.log_file_path, e)

    def set_run_dir(self, run_dir: str | Path, run_id: Optional[str] = None) -> None:
        """Update run directory once orchestrator initializes specific timestamped run path."""
        if self._log_file:
            try:
                self._log_file.close()
            except Exception:
                pass
        self.run_dir = Path(run_dir)
        if run_id:
            self.run_id = run_id
        self.log_file_path = self.run_dir / "disturbances.log"
        self._ensure_log_file()

    def log_event(self, record: DisturbanceEventRecord) -> None:
        """Append a disturbance event record to disturbances.log in JSON Lines format."""
        if self._log_file and not self._log_file.closed:
            try:
                line = json.dumps(record.to_dict()) + "\n"
                self._log_file.write(line)
                self._log_file.flush()
            except Exception as e:
                logger.error("[DisturbanceManager] Failed to write disturbance log: %s", e)

    # =========================================================================
    # REQUEST VALIDATION
    # =========================================================================

    def validate_request(
        self,
        request: DisturbanceRequest,
        orchestrator: Any,
        check_duplicate: bool = True
    ) -> Tuple[bool, DisturbanceErrorCode, str]:
        """
        Validate a disturbance request against fleet configuration, active state, and constraints.
        Returns: (is_valid, error_code, error_message)
        """
        # 1. Duplicate Event ID
        if check_duplicate and request.event_id in self.records:
            existing = self.records[request.event_id]
            if existing.status != DisturbanceLifecycleState.REJECTED.value:
                return False, DisturbanceErrorCode.ERR_DIST_DUPLICATE_EVENT, f"Duplicate event ID: '{request.event_id}'"

        # 2. Check Disturbance Type
        if not isinstance(request.disturbance_type, DisturbanceType):
            try:
                dtype = DisturbanceType(str(request.disturbance_type).upper())
                request.disturbance_type = dtype
            except ValueError:
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_TYPE, f"Unsupported disturbance type: '{request.disturbance_type}'"

        # 3. Type-Specific Validation
        cfg = getattr(orchestrator, "config", None)
        fleet_ids = [u.id for u in getattr(cfg, "fleet", [])] if cfg else [f"UAV_{i}" for i in range(1, 9)]
        gcs_id = getattr(getattr(cfg, "gcs", None), "id", "GCS_0")

        # A. UAV FAILURE
        if request.disturbance_type == DisturbanceType.UAV_FAILURE:
            target = request.target
            if target not in fleet_ids:
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_TARGET, f"Unknown target UAV: '{target}'. Fleet: {fleet_ids}"
            # Check if already dead
            failed_nodes = getattr(orchestrator, "failed_nodes", set())
            if target in failed_nodes:
                return False, DisturbanceErrorCode.ERR_DIST_NODE_ALREADY_FAILED, f"UAV '{target}' is already failed/killed"
            mode = request.params.get("mode", "sudden").lower()
            if mode not in ("sudden", "comm_loss", "battery_drain"):
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_PARAM, f"Unsupported failure mode: '{mode}'"

        # B. COMMS OUTAGE
        elif request.disturbance_type == DisturbanceType.COMMS_OUTAGE:
            target = request.target
            dur = float(request.params.get("duration_s", 0.0))
            if dur <= 0.0:
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_PARAM, f"Duration must be > 0s (got {dur}s)"
            # Validate target link or node
            if "-" in target:
                parts = target.split("-")
                for p in parts:
                    if p != gcs_id and p != "GCS_0" and p not in fleet_ids:
                        return False, DisturbanceErrorCode.ERR_DIST_INVALID_TARGET, f"Unknown link endpoint: '{p}'"
            elif target not in fleet_ids and target != gcs_id and target != "GCS_0":
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_TARGET, f"Unknown target node for outage: '{target}'"

        # C. PACKET LOSS
        elif request.disturbance_type == DisturbanceType.PACKET_LOSS:
            target = request.target
            rate = float(request.params.get("rate", 0.0))
            dur = float(request.params.get("duration_s", 0.0))
            if not (0.0 <= rate <= 1.0):
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_PARAM, f"Packet loss rate must be between 0.0 and 1.0 (got {rate})"
            if dur <= 0.0:
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_PARAM, f"Duration must be > 0s (got {dur}s)"
            if "-" in target:
                parts = target.split("-")
                for p in parts:
                    if p != gcs_id and p != "GCS_0" and p not in fleet_ids:
                        return False, DisturbanceErrorCode.ERR_DIST_INVALID_TARGET, f"Unknown link endpoint: '{p}'"
            elif target not in fleet_ids and target != gcs_id and target != "GCS_0":
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_TARGET, f"Unknown target node for packet loss: '{target}'"

        # D. EMERGENCY TASK
        elif request.disturbance_type == DisturbanceType.EMERGENCY_TASK:
            poi_id = request.params.get("poi_id", request.target)
            planner = getattr(orchestrator, "planner", None)
            if planner and poi_id in planner.tasks:
                return False, DisturbanceErrorCode.ERR_DIST_DUPLICATE_EVENT, f"POI ID '{poi_id}' already exists in mission tasks"
            x = float(request.params.get("local_x_m", 0.0))
            y = float(request.params.get("local_y_m", 0.0))
            priority = int(request.params.get("priority", 1))
            if priority < 1:
                return False, DisturbanceErrorCode.ERR_DIST_INVALID_PARAM, f"Priority must be >= 1 (got {priority})"
            # Geofence boundary check
            geo = getattr(getattr(cfg, "safety", None), "geofence", None)
            min_x = getattr(geo, "min_x_m", -100.0) if geo else -100.0
            max_x = getattr(geo, "max_x_m", 1020.0) if geo else 1020.0
            min_y = getattr(geo, "min_y_m", -20.0) if geo else -20.0
            max_y = getattr(geo, "max_y_m", 1020.0) if geo else 1020.0
            if not (min_x <= x <= max_x and min_y <= y <= max_y):
                return False, DisturbanceErrorCode.ERR_DIST_GEOFENCE_VIOLATION, (
                    f"Emergency task coordinate ({x}, {y}) outside geofence [{min_x}, {max_x}] x [{min_y}, {max_y}]"
                )

        return True, DisturbanceErrorCode.ERR_NONE, ""

    # =========================================================================
    # REQUEST SUBMISSION & SCHEDULING
    # =========================================================================

    def submit_request(
        self,
        request: DisturbanceRequest | str | Dict[str, Any],
        orchestrator: Any,
        now_elapsed_s: float = 0.0
    ) -> DisturbanceEventRecord:
        """
        Submit a disturbance request either interactively or via script.
        Validates the request, queues it if scheduled, or applies immediately if due.
        """
        if isinstance(request, str):
            req = DisturbanceCommandParser.parse_command_line(request)
        elif isinstance(request, dict):
            req = DisturbanceCommandParser.parse_dict(request)
        else:
            req = request

        # Validate
        is_valid, err_code, err_msg = self.validate_request(req, orchestrator)

        record = DisturbanceEventRecord(
            event_id=req.event_id,
            disturbance_type=req.disturbance_type.value,
            target=req.target,
            requested_params=dict(req.params),
            scheduled_time_s=req.scheduled_time_s,
            run_id=self.run_id,
        )

        if not is_valid:
            record.lifecycle_state = DisturbanceLifecycleState.REJECTED.value
            record.status = "REJECTED"
            record.error_code = err_code.value
            record.error_details = err_msg
            self.records[record.event_id] = record
            self.log_event(record)
            logger.warning(
                "[DisturbanceManager] ❌ Disturbance request %s REJECTED: %s (%s)",
                req.event_id, err_msg, err_code.value
            )
            return record

        self.records[record.event_id] = record

        # Check if immediate or scheduled
        if req.scheduled_time_s <= now_elapsed_s:
            # Apply immediately
            self._apply_disturbance(req, record, orchestrator, now_elapsed_s)
        else:
            # Queue for future tick
            record.lifecycle_state = DisturbanceLifecycleState.SCHEDULED.value
            record.status = "SCHEDULED"
            self.scheduled_queue.append(req)
            self.log_event(record)
            logger.info(
                "[DisturbanceManager] ⏳ Disturbance %s (%s on %s) SCHEDULED for T+%.1fs",
                req.event_id, req.disturbance_type.value, req.target, req.scheduled_time_s
            )

        return record

    def submit_multiple(
        self,
        requests: List[DisturbanceRequest | str | Dict[str, Any]],
        orchestrator: Any,
        now_elapsed_s: float = 0.0
    ) -> List[DisturbanceEventRecord]:
        """Submit a batch of disturbances."""
        records = []
        for req in requests:
            rec = self.submit_request(req, orchestrator, now_elapsed_s)
            records.append(rec)
        return records

    # =========================================================================
    # 10 HZ TICK EXECUTION & LIFECYCLE MANAGEMENT
    # =========================================================================

    def tick(self, elapsed_s: float, orchestrator: Any) -> List[DisturbanceEventRecord]:
        """
        10 Hz Guidance Tick Handler.
        1. Evaluates scheduled queue and applies due disturbances.
        2. Monitors active disturbances and restores expired link outages/packet loss.
        3. Tracks detection & recovery latencies.
        """
        processed_events: List[DisturbanceEventRecord] = []

        # 1. Process Due Scheduled Requests
        due_requests: List[DisturbanceRequest] = []
        remaining_queue: List[DisturbanceRequest] = []

        for req in self.scheduled_queue:
            if elapsed_s >= req.scheduled_time_s:
                due_requests.append(req)
            else:
                remaining_queue.append(req)
        self.scheduled_queue = remaining_queue

        for req in due_requests:
            record = self.records[req.event_id]
            # Re-validate target state at trigger time (do not check duplicate since it is already registered)
            is_valid, err_code, err_msg = self.validate_request(req, orchestrator, check_duplicate=False)
            if not is_valid:
                record.lifecycle_state = DisturbanceLifecycleState.REJECTED.value
                record.status = "REJECTED"
                record.error_code = err_code.value
                record.error_details = f"Scheduled trigger validation failed: {err_msg}"
                self.log_event(record)
                processed_events.append(record)
                continue

            self._apply_disturbance(req, record, orchestrator, elapsed_s)
            processed_events.append(record)

        # 2. Check Active Disturbance Expirations (Outages & Packet Loss)
        expired_events: List[str] = []
        for event_id, record in self.active_events.items():
            dur = float(record.requested_params.get("duration_s", 0.0))
            if dur > 0.0 and record.applied_time_s is not None:
                if elapsed_s >= (record.applied_time_s + dur):
                    expired_events.append(event_id)

        for event_id in expired_events:
            rec = self.active_events.pop(event_id)
            self._restore_disturbance(rec, orchestrator, elapsed_s)
            processed_events.append(rec)

        # 3. Track Failure Detection and Recovery
        for event_id, rec in self.records.items():
            if rec.disturbance_type == DisturbanceType.UAV_FAILURE.value and rec.status == "SUCCESS":
                target = rec.target
                # Check detection (e.g. added to failed_nodes or heartbeat failure triggered)
                if rec.detection_time_s is None:
                    if hasattr(orchestrator, "failed_nodes") and target in orchestrator.failed_nodes:
                        rec.detection_time_s = elapsed_s
                        self.log_event(rec)

                # Check recovery (e.g. all tasks reclaimed or relay replaced)
                if rec.recovery_time_s is None and rec.detection_time_s is not None:
                    planner = getattr(orchestrator, "planner", None)
                    if planner:
                        # If no pending in_progress tasks for this dead UAV
                        has_stale_tasks = any(
                            t.assigned_uav == target and t.in_progress for t in planner.tasks.values()
                        )
                        if not has_stale_tasks:
                            rec.recovery_time_s = elapsed_s
                            self.log_event(rec)

        return processed_events

    # =========================================================================
    # APPLICATION AND RESTORATION MECHANICS
    # =========================================================================

    def _apply_disturbance(
        self,
        request: DisturbanceRequest,
        record: DisturbanceEventRecord,
        orchestrator: Any,
        elapsed_s: float
    ) -> None:
        """Apply disturbance through the actual simulator and subsystem APIs."""
        record.applied_time_s = elapsed_s

        try:
            # 1. UAV FAILURE
            if request.disturbance_type == DisturbanceType.UAV_FAILURE:
                self._apply_uav_failure(request, record, orchestrator, elapsed_s)

            # 2. COMMS OUTAGE
            elif request.disturbance_type == DisturbanceType.COMMS_OUTAGE:
                self._apply_comms_outage(request, record, orchestrator, elapsed_s)

            # 3. PACKET LOSS
            elif request.disturbance_type == DisturbanceType.PACKET_LOSS:
                self._apply_packet_loss(request, record, orchestrator, elapsed_s)

            # 4. EMERGENCY TASK
            elif request.disturbance_type == DisturbanceType.EMERGENCY_TASK:
                self._apply_emergency_task(request, record, orchestrator, elapsed_s)

            # Announce via voice if available
            if hasattr(orchestrator, "voice") and getattr(orchestrator, "enable_voice", False):
                orchestrator.voice.announce(
                    f"Disturbance applied: {request.disturbance_type.value} on {request.target.replace('_', ' ')}."
                )

            # Record milestone in flight recorder
            if hasattr(orchestrator, "flight_recorder"):
                orchestrator.flight_recorder.record_milestone(
                    "DISTURBANCE",
                    f"{request.disturbance_type.value} applied to {request.target} at T+{elapsed_s:.1f}s",
                    time_s=elapsed_s,
                )

        except Exception as e:
            record.lifecycle_state = DisturbanceLifecycleState.FAILED.value
            record.status = "FAILED"
            record.error_code = DisturbanceErrorCode.ERR_DIST_APPLICATION_FAILED.value
            record.error_details = str(e)
            self.log_event(record)
            logger.error("[DisturbanceManager] Application of %s failed: %s", request.event_id, e)

    def _apply_uav_failure(
        self,
        request: DisturbanceRequest,
        record: DisturbanceEventRecord,
        orchestrator: Any,
        elapsed_s: float
    ) -> None:
        """Execute UAV failure mode."""
        uav_id = request.target
        mode = request.params.get("mode", "sudden").lower()

        # Capture previous state
        telem = orchestrator.telemetry_map.get(uav_id)
        if telem:
            record.previous_state = {
                "connected": telem.connected,
                "in_air": telem.in_air,
                "armed": telem.armed,
                "battery_pct": telem.battery_percentage,
                "role": orchestrator.relay_manager.roles.get(uav_id, "unknown"),
            }

        if mode == "sudden":
            # Total hardware kill
            orchestrator.kill_uav_node(uav_id)
            # Add to failed nodes immediately so mesh routing updates
            if hasattr(orchestrator, "failed_nodes"):
                orchestrator.failed_nodes.add(uav_id)
            if hasattr(orchestrator.relay_manager, "failed_nodes"):
                orchestrator.relay_manager.failed_nodes.add(uav_id)

        elif mode == "comm_loss":
            # Sever RF communication (Data Mule solo mode trigger)
            orchestrator.isolate_uav_rf(uav_id)

        elif mode == "battery_drain":
            # Force critical 10% battery
            if uav_id in orchestrator.telemetry_map:
                orchestrator.telemetry_map[uav_id].battery_percentage = 10.0

        record.resulting_state = {
            "connected": getattr(telem, "connected", False),
            "in_air": getattr(telem, "in_air", False),
            "armed": getattr(telem, "armed", False),
            "is_failed_node": uav_id in getattr(orchestrator, "failed_nodes", set()),
        }
        record.lifecycle_state = DisturbanceLifecycleState.COMPLETED.value
        record.status = "SUCCESS"
        self.log_event(record)
        logger.critical(
            "[DisturbanceManager] 💥 UAV Failure applied to %s (mode: %s) at T+%.1fs",
            uav_id, mode, elapsed_s
        )

    def _apply_comms_outage(
        self,
        request: DisturbanceRequest,
        record: DisturbanceEventRecord,
        orchestrator: Any,
        elapsed_s: float
    ) -> None:
        """Disable communication on target link or node."""
        target = request.target
        dur = float(request.params.get("duration_s", 30.0))

        endpoints = self._resolve_target_endpoints(target, orchestrator)
        for (node_a, node_b) in endpoints:
            # Set link override to loss_rate=1.0, is_connected=False
            orchestrator.relay_manager.set_link_override(node_a, node_b, loss_rate=1.0, is_connected=False)
            self._active_link_overrides[(node_a, node_b)] = {"loss_rate": 1.0, "is_connected": False}

        record.lifecycle_state = DisturbanceLifecycleState.ACTIVE.value
        record.status = "ACTIVE"
        record.resulting_state = {"affected_links": [f"{a}-{b}" for a, b in endpoints], "is_connected": False, "loss_rate": 1.0}
        self.active_events[record.event_id] = record
        self.log_event(record)
        logger.warning(
            "[DisturbanceManager] 📡 Comms Outage applied to %s for %.1fs at T+%.1fs (%d links disabled)",
            target, dur, elapsed_s, len(endpoints)
        )

    def _apply_packet_loss(
        self,
        request: DisturbanceRequest,
        record: DisturbanceEventRecord,
        orchestrator: Any,
        elapsed_s: float
    ) -> None:
        """Inject packet loss on target link or node."""
        target = request.target
        rate = float(request.params.get("rate", 0.20))
        dur = float(request.params.get("duration_s", 60.0))

        endpoints = self._resolve_target_endpoints(target, orchestrator)
        for (node_a, node_b) in endpoints:
            orchestrator.relay_manager.set_link_override(node_a, node_b, loss_rate=rate, is_connected=True)
            self._active_link_overrides[(node_a, node_b)] = {"loss_rate": rate, "is_connected": True}

        record.lifecycle_state = DisturbanceLifecycleState.ACTIVE.value
        record.status = "ACTIVE"
        record.resulting_state = {"affected_links": [f"{a}-{b}" for a, b in endpoints], "loss_rate": rate}
        self.active_events[record.event_id] = record
        self.log_event(record)
        logger.warning(
            "[DisturbanceManager] 📉 Packet Loss %.0f%% applied to %s for %.1fs at T+%.1fs",
            rate * 100.0, target, dur, elapsed_s
        )

    def _apply_emergency_task(
        self,
        request: DisturbanceRequest,
        record: DisturbanceEventRecord,
        orchestrator: Any,
        elapsed_s: float
    ) -> None:
        """Inject emergency POI into mission planner."""
        poi_id = request.params.get("poi_id", request.target)
        lx = float(request.params.get("local_x_m", 500.0))
        ly = float(request.params.get("local_y_m", 500.0))
        prio = int(request.params.get("priority", 10))
        dwell = float(request.params.get("dwell_time_s", 3.0))
        pkts = int(request.params.get("payload_packets", 30))
        alt = float(request.params.get("relative_altitude_m", 20.0))

        poi_dict = {
            "id": poi_id,
            "name": f"Emergency Task {poi_id}",
            "local_x_m": lx,
            "local_y_m": ly,
            "relative_altitude_m": alt,
            "priority": prio,
            "dwell_time_s": dwell,
            "payload_packets": pkts,
            "spawn_time_s": elapsed_s,
        }

        # Build surveyor coordinate map for priority preemption
        surveyor_coords: Dict[str, Tuple[float, float]] = {}
        for s_id, r in orchestrator.relay_manager.roles.items():
            if r == "surveyor":
                st = orchestrator.telemetry_map.get(s_id)
                if st:
                    surveyor_coords[s_id] = (st.local_x_m, st.local_y_m)

        replan_res = orchestrator.planner.inject_dynamic_poi(poi_dict, surveyor_coords)
        assigned_uav = replan_res.get("uav_id", "PENDING") if replan_res else "PENDING"

        record.lifecycle_state = DisturbanceLifecycleState.COMPLETED.value
        record.status = "SUCCESS"
        record.resulting_state = {"assigned_uav": assigned_uav, "priority": prio, "coordinates": (lx, ly)}
        self.log_event(record)
        logger.warning(
            "[DisturbanceManager] 🚨 Emergency Task %s (Priority %d, at %.0fm, %.0fm) injected at T+%.1fs -> Dispatched to %s",
            poi_id, prio, lx, ly, elapsed_s, assigned_uav
        )

    def _restore_disturbance(self, record: DisturbanceEventRecord, orchestrator: Any, elapsed_s: float) -> None:
        """Restore link quality and clear overrides when a temporary disturbance expires."""
        target = record.target
        endpoints = self._resolve_target_endpoints(target, orchestrator)

        for (node_a, node_b) in endpoints:
            orchestrator.relay_manager.clear_link_override(node_a, node_b)
            if (node_a, node_b) in self._active_link_overrides:
                del self._active_link_overrides[(node_a, node_b)]

        record.completed_time_s = elapsed_s
        record.lifecycle_state = DisturbanceLifecycleState.COMPLETED.value
        record.status = "SUCCESS"
        self.log_event(record)
        logger.info(
            "[DisturbanceManager] ✦ Disturbance %s (%s on %s) RESTORED/COMPLETED at T+%.1fs",
            record.event_id, record.disturbance_type, target, elapsed_s
        )

    def _resolve_target_endpoints(self, target: str, orchestrator: Any) -> List[Tuple[str, str]]:
        """Resolve link target string like 'UAV_1-GCS_0' or single node 'UAV_1' into list of (node_a, node_b) tuples."""
        cfg = getattr(orchestrator, "config", None)
        fleet_ids = [u.id for u in getattr(cfg, "fleet", [])] if cfg else [f"UAV_{i}" for i in range(1, 9)]
        gcs_id = getattr(getattr(cfg, "gcs", None), "id", "GCS_0")
        all_nodes = fleet_ids + [gcs_id]

        if "-" in target:
            parts = target.split("-")
            n1 = parts[0]
            n2 = parts[1]
            return [(n1, n2), (n2, n1)]
        else:
            # Single node: outage on all its links
            links = []
            for other in all_nodes:
                if other != target:
                    links.append((target, other))
                    links.append((other, target))
            return links

    # =========================================================================
    # FINALIZATION & MANIFEST EXPORT
    # =========================================================================

    def finalize(
        self,
        mission_summary: Optional[Dict[str, Any]] = None,
        custom_run_dir: Optional[str | Path] = None,
        orchestrator: Optional[Any] = None
    ) -> Path:
        """Export scenario.json and flush disturbances.log."""
        target_dir = Path(custom_run_dir) if custom_run_dir else self.run_dir
        target_dir.mkdir(parents=True, exist_ok=True)

        # Close log file
        if self._log_file and not self._log_file.closed:
            try:
                self._log_file.flush()
                self._log_file.close()
            except Exception:
                pass

        # Build and save scenario manifest
        manifest = ScenarioManifestBuilder.build(
            run_id=self.run_id,
            orchestrator=orchestrator,
            event_records=list(self.records.values()),
            mission_summary=mission_summary or {},
        )
        manifest_path = target_dir / "scenario.json"
        manifest.save_json(manifest_path)
        return manifest_path
