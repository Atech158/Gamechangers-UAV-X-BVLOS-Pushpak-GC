"""
Telemetry & Metrics Logger Module (Module 9 in architecture.md).
Captures, structures, and exports all Stage 1 evaluation metrics to JSON/CSV logs.
"""

from __future__ import annotations
import json
import logging
import os
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Any

from uavx.config import LoggingConfig
from uavx.relay.relay_manager import SwarmPacket, RelayManager
from uavx.reconfig.reconfig_handler import ReconfigurationHandler
from uavx.safety.safety_monitor import SafetyViolation, SafetyMonitor
from uavx.planner.mission_planner import MissionPlanner


logger = logging.getLogger(__name__)


@dataclass
class SwarmMetricsSummary:
    timestamp_s: float
    # Mission Completion (25%)
    mission_completion_rate_pct: float
    completed_pois: int
    total_pois: int
    priority_weighted_score: float
    mission_elapsed_time_s: float
    
    # Communication Resilience (25%)
    total_packets_generated: int
    total_packets_delivered: int
    packet_delivery_ratio: float
    average_latency_ms: float
    comms_downtime_s: float
    
    # Autonomous Relay & Role Management (20%)
    relay_reallocations: int
    active_relays_count: int
    active_surveyors_count: int
    
    # Fault Recovery & Swarm Reconfiguration (15%)
    total_failure_events: int
    resolved_failure_events: int
    average_recovery_time_s: float
    
    # Safety & Collision Avoidance (10%)
    total_safety_violations: int
    geofence_violations: int
    collision_risks: int
    battery_critical_events: int


class MetricsLogger:
    """
    Structured metrics aggregator and exporter for challenge evaluation.
    """

    def __init__(self, config: LoggingConfig):
        self.config = config
        self.output_dir = Path(config.output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.summary_file = self.output_dir / config.summary_file
        self.history: List[SwarmMetricsSummary] = []
        self.start_time_s: float = time.time()

    def generate_summary(
        self,
        planner: MissionPlanner,
        relay_mgr: RelayManager,
        reconfig: ReconfigurationHandler,
        safety: SafetyMonitor,
        comms_downtime_s: float = 0.0,
    ) -> SwarmMetricsSummary:
        """Compute the full set of evaluation metrics."""
        now_s = time.time()
        p_metrics = planner.calculate_mission_metrics()

        # Comms metrics
        gen_pkts = len(relay_mgr.pending_packets) + len(relay_mgr.delivered_packets)
        del_pkts = len(relay_mgr.delivered_packets)
        pdr = (del_pkts / gen_pkts) if gen_pkts > 0 else 1.0

        latencies = [
            (p.delivered_at_s - p.created_at_s) * 1000.0
            for p in relay_mgr.delivered_packets
            if p.delivered_at_s is not None
        ]
        avg_latency = (sum(latencies) / len(latencies)) if latencies else 0.0

        # Role counts
        active_relays = sum(1 for r in relay_mgr.roles.values() if r == "relay")
        active_surveyors = sum(1 for r in relay_mgr.roles.values() if r == "surveyor")

        # Fault recovery metrics
        all_failures = len(reconfig.active_failures) + len(reconfig.resolved_failures)
        rec_times = [
            f.recovery_time_s for f in reconfig.resolved_failures
            if f.recovery_time_s is not None
        ]
        avg_recovery = (sum(rec_times) / len(rec_times)) if rec_times else 0.0

        # Safety metrics
        gf_v = sum(1 for v in safety.violations if v.violation_type == "GEOFENCE")
        col_v = sum(1 for v in safety.violations if v.violation_type == "COLLISION_RISK")
        bat_v = sum(1 for v in safety.violations if v.violation_type == "BATTERY_CRITICAL")

        summary = SwarmMetricsSummary(
            timestamp_s=now_s,
            mission_completion_rate_pct=p_metrics["completion_rate_percent"],
            completed_pois=int(p_metrics["completed_pois"]),
            total_pois=int(p_metrics["total_pois"]),
            priority_weighted_score=p_metrics["priority_weighted_score"],
            mission_elapsed_time_s=now_s - self.start_time_s,
            total_packets_generated=gen_pkts,
            total_packets_delivered=del_pkts,
            packet_delivery_ratio=pdr,
            average_latency_ms=avg_latency,
            comms_downtime_s=comms_downtime_s,
            relay_reallocations=relay_mgr.relay_reallocations_count,
            active_relays_count=active_relays,
            active_surveyors_count=active_surveyors,
            total_failure_events=all_failures,
            resolved_failure_events=len(reconfig.resolved_failures),
            average_recovery_time_s=avg_recovery,
            total_safety_violations=len(safety.violations),
            geofence_violations=gf_v,
            collision_risks=col_v,
            battery_critical_events=bat_v,
        )

        self.history.append(summary)
        return summary

    def save_summary_json(self, summary: SwarmMetricsSummary) -> None:
        """Write structured summary to JSON file."""
        with open(self.summary_file, "w", encoding="utf-8") as f:
            json.dump(asdict(summary), f, indent=2)
        logger.info("[Logger] Saved mission metrics summary to %s", self.summary_file)
