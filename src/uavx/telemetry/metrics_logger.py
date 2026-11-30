"""
Telemetry & Metrics Logger Module (Module 9 in architecture.md).
Captures, structures, and exports all Stage 1 & Stage 2 evaluation metrics to JSON/CSV logs.
"""

from __future__ import annotations
import json
import logging
import os
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Any

from uavx.config import LoggingConfig, MISSION_MAX_DURATION_S, UAV_MAX_FLIGHT_TIME_S
from uavx.relay.relay_manager import SwarmPacket, RelayManager
from uavx.reconfig.reconfig_handler import ReconfigurationHandler
from uavx.safety.safety_monitor import SafetyViolation, SafetyMonitor
from uavx.planner.mission_planner import MissionPlanner
from uavx.telemetry.pdr import PDR_UNDEFINED, format_pdr, pdr_ratio, pdr_status


logger = logging.getLogger(__name__)


@dataclass
class SwarmMetricsSummary:
    timestamp_s: float = 0.0
    # Mission Completion (25%)
    mission_completion_rate_pct: float = 0.0
    completed_pois: int = 0
    total_pois: int = 0
    priority_weighted_score: float = 0.0
    mission_elapsed_time_s: float = 0.0
    wall_clock_duration_s: float = 0.0
    termination_reason: str = "COMPLETED"
    search_not_performed: bool = False

    # Communication Resilience (25%)
    total_packets_generated: int = 0
    total_packets_delivered: int = 0
    packet_delivery_ratio: Optional[float] = None   # None: no packets generated, so there is no ratio
    packet_delivery_status: str = PDR_UNDEFINED
    average_latency_ms: float = 0.0
    comms_downtime_s: float = 0.0

    # Autonomous Relay & Role Management (20%)
    relay_reallocations: int = 0
    active_relays_count: int = 0
    active_surveyors_count: int = 0

    # Fault Recovery & Swarm Reconfiguration (15%)
    total_failure_events: int = 0
    resolved_failure_events: int = 0
    average_recovery_time_s: float = 0.0

    # Safety & Collision Avoidance (Rule 5: 20m min separation & 100m max height)
    total_safety_violations: int = 0
    geofence_violations: int = 0
    collision_risks: int = 0
    battery_critical_events: int = 0
    min_inter_uav_separation_m: float = 20.0
    min_separation_limit_m: float = 20.0
    max_height_recorded_m: float = 0.0
    max_height_limit_m: float = 100.0
    safety_violation_count: int = 0

    # Operational Arena & Geofence (Rule 7: 1000m x 1000m area & GCS at X = -75m)
    operational_area_m2: float = 1000000.0
    gcs_standoff_distance_m: float = 75.0
    no_geofence_breach: bool = True

    # Flight speed (team limit, not official) and legacy internal routing latency (see the warning below)
    max_flight_speed_limit_mps: float = 5.0
    max_speed_recorded_mps: float = 0.0
    speed_violation_count: int = 0
    # Phase 2D: speed evidence and an explicit compliance verdict
    speed_noise_tolerance_mps: float = 0.0
    speed_commanded_mps: Optional[float] = None
    speed_governor_status: str = "NOT_APPLICABLE"
    speed_violation_episodes: int = 0
    speed_over_limit_samples: int = 0
    speed_samples_evaluated: int = 0
    max_vertical_speed_recorded_mps: float = 0.0
    max_3d_speed_recorded_mps: float = 0.0
    safety_compliance: str = "UNVERIFIED"
    # Phase 2D: simulation time vs wall time
    mission_clock_source: str = "wall_clock"
    sim_mission_duration_s: float = 0.0
    rtf_mean: Optional[float] = None
    rtf_min: Optional[float] = None
    rtf_max: Optional[float] = None
    sim_stall_events: int = 0
    # Phase 2D: failsafe outcome
    rts_outcome: Optional[str] = None
    failsafe_events: List[str] = field(default_factory=list)
    failsafe_audit: Optional[Dict[str, Any]] = None
    competition_config_findings: List[str] = field(default_factory=list)
    # WARNING: despite the names, these five fields are INTERNAL PACKET ROUTING latency in the legacy relay layer. No
    # detection, image or GCS is involved, so they are not evidence of the 10 s requirement. Names kept for old readers.
    max_reporting_latency_limit_s: float = 10.0
    max_reporting_latency_recorded_s: float = 0.0
    reporting_latency_breach_count: int = 0
    max_reporting_latency_ms: float = 0.0
    reporting_latency_breaches: int = 0
    # Phase 2E: the real measure. None when the camera pipeline did not run: not measured, so never "compliant".
    frame_coverage: Optional[Dict[str, Any]] = None
    detection_to_gcs: Optional[Dict[str, Any]] = None
    # Phase 2F (multi-UAV, ArduPilot): connection report, per-vehicle MAVLink isolation counters, layers, launch,
    # recovery and short-hop results. None for single-UAV and legacy modes.
    fleet_diagnostics: Optional[Dict[str, Any]] = None
    wall_watchdog_budget_s: Optional[float] = None
    wall_watchdog_source: Optional[str] = None
    sim_pause_episodes: int = 0

    # Mission Operation Timing (Rule 1: 45 min ceiling)
    mission_duration_limit_s: float = 2700.0
    completed_within_45_min_limit: bool = True

    # UAV Endurance & Battery Tracking (Rule 2: 20 min ceiling)
    uav_max_flight_time_s: float = 1200.0
    battery_critical_rth_count: int = 0
    task_handoff_count: int = 0
    no_uav_zero_charge_violation: bool = True

    # Communication Range Limit (Rule 3: 100m ceiling)
    max_comm_range_limit_m: float = 100.0
    range_gate_breach_count: int = 0
    range_gate_breaches: int = 0
    max_hop_distance_recorded_m: float = 0.0

    # Dynamic Emergent POIs (Rule: 10 POIs with real-time emergent spawning)
    dynamic_pois_spawned_count: int = 0

    # Multi-hop & Buffer Telemetry (Phase 2 DTN)
    hop_1_packets_count: int = 0
    hop_2_packets_count: int = 0
    hop_3_packets_count: int = 0
    hop_1_packets: int = 0
    hop_2_packets: int = 0
    hop_3_packets: int = 0
    max_buffer_queue_size: int = 0
    max_buffer_depth: int = 0
    origin_cache_cleared_count: int = 0

    # Phase 3: Data Mule Metrics
    mule_sessions_initiated: int = 0
    mule_sessions_completed: int = 0
    mule_sessions_failed: int = 0
    mule_packets_transferred: int = 0
    mule_transfer_duration_total_s: float = 0.0
    mule_transfer_duration_max_s: float = 0.0
    mule_avg_chunk_transfer_rate_kbps: float = 0.0
    mule_resume_count: int = 0

    # Phase 3: RF Jamming Metrics
    jamming_events_detected: int = 0
    jamming_events_by_severity: Dict[str, int] = field(default_factory=dict)
    channel_hops_total: int = 0
    channels_used: List[int] = field(default_factory=lambda: [76])
    average_per_pre_hop: float = 0.0
    average_per_post_hop: float = 0.0

    # Phase 3: Isolation Mode Metrics
    isolation_mode_entries: int = 0
    isolation_mode_exits: int = 0
    total_isolation_duration_s: float = 0.0
    max_isolation_duration_s: float = 0.0
    isolation_exit_reason_distribution: Dict[str, int] = field(default_factory=dict)
    beacon_transmissions_during_isolation: int = 0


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
        now_s: Optional[float] = None,
        duration_limit_s: float = MISSION_MAX_DURATION_S,
        uav_max_flight_time_s: float = UAV_MAX_FLIGHT_TIME_S,
        battery_critical_rth_count: Optional[int] = None,
        battery_safety_events: Optional[list] = None,
        task_handoff_count: Optional[int] = None,
        no_uav_zero_charge_violation: bool = True,
        max_comm_range_limit_m: float = 100.0,
        range_gate_breach_count: Optional[int] = None,
        max_hop_distance_recorded_m: Optional[float] = None,
        dynamic_pois_spawned_count: Optional[int] = None,
        min_inter_uav_separation_m: Optional[float] = None,
        max_height_recorded_m: Optional[float] = None,
        safety_violation_count: Optional[int] = None,
        max_speed_recorded_mps: Optional[float] = None,
        speed_violation_count: Optional[int] = None,
        max_reporting_latency_recorded_s: Optional[float] = None,
        reporting_latency_breach_count: Optional[int] = None,
        operational_area_m2: float = 1000000.0,
        gcs_standoff_distance_m: float = 75.0,
        origin_cache_cleared_count: Optional[int] = None,
        # Phase 3 Metrics Injection
        mule_sessions_initiated: int = 0,
        mule_sessions_completed: int = 0,
        mule_sessions_failed: int = 0,
        mule_packets_transferred: int = 0,
        mule_transfer_duration_total_s: float = 0.0,
        mule_transfer_duration_max_s: float = 0.0,
        mule_avg_chunk_transfer_rate_kbps: float = 0.0,
        mule_resume_count: int = 0,
        jamming_events_detected: int = 0,
        jamming_events_by_severity: Optional[Dict[str, int]] = None,
        channel_hops_total: int = 0,
        channels_used: Optional[List[int]] = None,
        average_per_pre_hop: float = 0.0,
        average_per_post_hop: float = 0.0,
        isolation_mode_entries: int = 0,
        isolation_mode_exits: int = 0,
        total_isolation_duration_s: float = 0.0,
        max_isolation_duration_s: float = 0.0,
        isolation_exit_reason_distribution: Optional[Dict[str, int]] = None,
        beacon_transmissions_during_isolation: int = 0,
        wall_clock_duration_s: float = 0.0,
        termination_reason: str = "COMPLETED",
    ) -> SwarmMetricsSummary:
        """Compute the full set of evaluation metrics."""
        if now_s is None:
            now_s = time.time()
        p_metrics = planner.calculate_mission_metrics()

        # Comms metrics
        gen_pkts = len(relay_mgr.pending_packets) + len(relay_mgr.delivered_packets)
        del_pkts = len(relay_mgr.delivered_packets)
        pdr = pdr_ratio(del_pkts, gen_pkts)

        # Calculate latency
        latencies = []
        for p in relay_mgr.delivered_packets:
            if hasattr(p, "latency_ms") and p.latency_ms > 0:
                latencies.append(p.latency_ms)
            elif p.delivered_at_s is not None:
                latencies.append((p.delivered_at_s - p.created_at_s) * 1000.0)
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
        bat_v = (sum(1 for e in battery_safety_events if e.get("kind") == "BATTERY_CRITICAL_BATTERY")
                 if battery_safety_events is not None else
                 sum(1 for v in safety.violations if v.violation_type == "BATTERY_CRITICAL"))
        if battery_critical_rth_count is None:
            battery_critical_rth_count = bat_v
        if task_handoff_count is None:
            task_handoff_count = len(reconfig.resolved_failures)

        if range_gate_breach_count is None:
            range_gate_breach_count = getattr(relay_mgr, "range_gate_breach_count", 0)
        if max_hop_distance_recorded_m is None:
            max_hop_distance_recorded_m = getattr(relay_mgr, "max_hop_distance_recorded_m", 0.0)
        if dynamic_pois_spawned_count is None:
            dynamic_pois_spawned_count = getattr(planner, "dynamic_pois_spawned_count", 0)

        min_sep = getattr(safety, "min_separation_recorded_m", 20.0)
        if min_sep == 999.0:
            min_sep = 20.0
        if min_inter_uav_separation_m is None:
            min_inter_uav_separation_m = min_sep
        if max_height_recorded_m is None:
            max_height_recorded_m = getattr(safety, "max_height_recorded_m", 0.0)
        if safety_violation_count is None:
            safety_violation_count = len(safety.violations)

        if max_speed_recorded_mps is None:
            max_speed_recorded_mps = getattr(safety, "max_speed_recorded_mps", 0.0)
        if speed_violation_count is None:
            speed_violation_count = getattr(safety, "speed_violation_count", 0)

        if max_reporting_latency_recorded_s is None:
            max_reporting_latency_recorded_s = getattr(relay_mgr, "max_reporting_latency_recorded_s", 0.0)
        if reporting_latency_breach_count is None:
            reporting_latency_breach_count = getattr(relay_mgr, "reporting_latency_breach_count", 0)

        completed_pois = int(p_metrics.get("completed_pois", 0))
        total_pois = int(p_metrics.get("total_pois", 10))
        comp_pct = p_metrics.get("completion_rate_percent", p_metrics.get("mission_completion_rate_pct", 0.0))
        if comp_pct == 0.0 and completed_pois > 0 and total_pois > 0:
            comp_pct = (float(completed_pois) / float(total_pois)) * 100.0

        elapsed_s = now_s - self.start_time_s
        within_45_limit = (elapsed_s <= MISSION_MAX_DURATION_S)

        hop1 = getattr(relay_mgr, "hop_1_packets_count", 0)
        hop2 = getattr(relay_mgr, "hop_2_packets_count", 0)
        hop3 = getattr(relay_mgr, "hop_3_packets_count", 0)
        max_buf = getattr(relay_mgr, "max_buffer_queue_size", 0)
        cleared_origin = origin_cache_cleared_count if origin_cache_cleared_count is not None else del_pkts

        summary = SwarmMetricsSummary(
            timestamp_s=now_s,
            mission_completion_rate_pct=comp_pct if total_pois else None,
            completed_pois=completed_pois,
            total_pois=total_pois,
            priority_weighted_score=p_metrics.get("priority_weighted_score", 0.0) if total_pois else None,
            mission_elapsed_time_s=elapsed_s,
            wall_clock_duration_s=wall_clock_duration_s,
            termination_reason=termination_reason,
            search_not_performed=termination_reason == "NO_SEARCH_ROUTE_OWN_PAD_RECOVERY",
            mission_duration_limit_s=duration_limit_s,
            completed_within_45_min_limit=within_45_limit,
            uav_max_flight_time_s=uav_max_flight_time_s,
            battery_critical_rth_count=battery_critical_rth_count,
            task_handoff_count=task_handoff_count,
            no_uav_zero_charge_violation=no_uav_zero_charge_violation,
            operational_area_m2=operational_area_m2,
            gcs_standoff_distance_m=gcs_standoff_distance_m,
            no_geofence_breach=(gf_v == 0),
            max_comm_range_limit_m=max_comm_range_limit_m,
            range_gate_breach_count=range_gate_breach_count,
            range_gate_breaches=range_gate_breach_count,
            max_hop_distance_recorded_m=round(max_hop_distance_recorded_m, 2),
            dynamic_pois_spawned_count=dynamic_pois_spawned_count,
            total_packets_generated=gen_pkts,
            total_packets_delivered=del_pkts,
            packet_delivery_ratio=pdr,
            packet_delivery_status=pdr_status(gen_pkts),
            average_latency_ms=avg_latency,
            comms_downtime_s=comms_downtime_s,
            hop_1_packets_count=hop1,
            hop_2_packets_count=hop2,
            hop_3_packets_count=hop3,
            hop_1_packets=hop1,
            hop_2_packets=hop2,
            hop_3_packets=hop3,
            max_buffer_queue_size=max_buf,
            max_buffer_depth=max_buf,
            origin_cache_cleared_count=cleared_origin,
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
            min_inter_uav_separation_m=round(min_inter_uav_separation_m, 2),
            min_separation_limit_m=20.0,
            max_height_recorded_m=round(max_height_recorded_m, 2),
            max_height_limit_m=100.0,
            safety_violation_count=safety_violation_count,
            max_flight_speed_limit_mps=float(getattr(safety.config, "max_flight_speed_mps", 5.0)),
            max_speed_recorded_mps=round(max_speed_recorded_mps, 2),
            speed_violation_count=speed_violation_count,
            speed_noise_tolerance_mps=float(getattr(safety.config, "speed_noise_tolerance_mps", 0.0)),
            speed_violation_episodes=int(getattr(safety, "speed_violation_episodes", 0)),
            speed_over_limit_samples=int(getattr(safety, "speed_over_limit_samples", 0)),
            speed_samples_evaluated=int(getattr(safety, "speed_samples_evaluated", 0)),
            max_vertical_speed_recorded_mps=round(float(getattr(safety, "max_vertical_speed_recorded_mps", 0.0)), 2),
            # An emptied battery is a recorded safety violation even though the safety monitor does not count it.
            safety_compliance=("VIOLATIONS_RECORDED" if not no_uav_zero_charge_violation
                               else safety.compliance_status() if hasattr(safety, "compliance_status") else "UNVERIFIED"),
            max_reporting_latency_limit_s=10.0,
            max_reporting_latency_recorded_s=round(max_reporting_latency_recorded_s, 2),
            max_reporting_latency_ms=round(max_reporting_latency_recorded_s * 1000.0, 2),
            reporting_latency_breach_count=reporting_latency_breach_count,
            reporting_latency_breaches=reporting_latency_breach_count,
            # Phase 3 Metrics
            mule_sessions_initiated=mule_sessions_initiated,
            mule_sessions_completed=mule_sessions_completed,
            mule_sessions_failed=mule_sessions_failed,
            mule_packets_transferred=mule_packets_transferred,
            mule_transfer_duration_total_s=round(mule_transfer_duration_total_s, 2),
            mule_transfer_duration_max_s=round(mule_transfer_duration_max_s, 2),
            mule_avg_chunk_transfer_rate_kbps=round(mule_avg_chunk_transfer_rate_kbps, 2),
            mule_resume_count=mule_resume_count,
            jamming_events_detected=jamming_events_detected,
            jamming_events_by_severity=jamming_events_by_severity or {},
            channel_hops_total=channel_hops_total,
            channels_used=channels_used or [76],
            average_per_pre_hop=round(average_per_pre_hop, 2),
            average_per_post_hop=round(average_per_post_hop, 2),
            isolation_mode_entries=isolation_mode_entries,
            isolation_mode_exits=isolation_mode_exits,
            total_isolation_duration_s=round(total_isolation_duration_s, 2),
            max_isolation_duration_s=round(max_isolation_duration_s, 2),
            isolation_exit_reason_distribution=isolation_exit_reason_distribution or {},
            beacon_transmissions_during_isolation=beacon_transmissions_during_isolation,
        )

        self.history.append(summary)
        return summary

    def log_summary(self, summary: SwarmMetricsSummary) -> None:
        """Print formatted Stage 1, Stage 2, & Phase 3 evaluation results to logger."""
        comp_rate = getattr(summary, "mission_completion_rate_pct", getattr(summary, "completion_rate_percent", 0.0))
        if comp_rate == 0.0 and summary.completed_pois > 0 and summary.total_pois > 0:
            comp_rate = (float(summary.completed_pois) / float(summary.total_pois)) * 100.0
        logger.info("\n==========================================================")
        logger.info("       STAGE 2 & PHASE 3 EVALUATION & MULE RESULTS        ")
        logger.info("==========================================================")
        logger.info("Mission Completion Rate:      %s (%d/%d PoIs)", f"{comp_rate:.1f}%" if comp_rate is not None else "N/A", summary.completed_pois, summary.total_pois)
        logger.info("Dynamic POIs Spawned:         %d", summary.dynamic_pois_spawned_count)
        logger.info("Priority-Weighted Score:      %s", f"{summary.priority_weighted_score:.2f} / 100.0" if summary.priority_weighted_score is not None else "N/A")
        logger.info("Operational Area:             %.0f m² (GCS Standoff: %.1fm)", summary.operational_area_m2, summary.gcs_standoff_distance_m)
        logger.info("Packet Delivery Ratio (PDR):  %s", format_pdr(summary.total_packets_delivered, summary.total_packets_generated))
        logger.info("Average End-to-End Latency:   %.2f ms", summary.average_latency_ms)
        logger.info("Hop Distribution:             1-hop: %d, 2-hop: %d, 3-hop: %d", summary.hop_1_packets, summary.hop_2_packets, summary.hop_3_packets)
        logger.info("Peak Buffer Depth:            %d pkts (Origin cleared: %d)", summary.max_buffer_depth, summary.origin_cache_cleared_count)
        logger.info("Data Mule Sessions:           %d initiated, %d completed, %d failed (Resumes: %d)",
                    summary.mule_sessions_initiated, summary.mule_sessions_completed, summary.mule_sessions_failed, summary.mule_resume_count)
        logger.info("Mule Packets Transferred:     %d packets (Total duration: %.2fs)", summary.mule_packets_transferred, summary.mule_transfer_duration_total_s)
        logger.info("RF Jamming Events:            %d detected (Hops: %d, Channels: %s)",
                    summary.jamming_events_detected, summary.channel_hops_total, summary.channels_used)
        logger.info("Solo Mode / Isolation:        %d entries, %d exits (Total: %.2fs)",
                    summary.isolation_mode_entries, summary.isolation_mode_exits, summary.total_isolation_duration_s)
        logger.info("Comms Downtime:               %.2f s", summary.comms_downtime_s)
        logger.info("Operational Duration Limit:   %.1f s (45.0 min)", summary.mission_duration_limit_s)
        logger.info("Mission Elapsed Time:         %.2f s (Within 45-min limit: %s)", summary.mission_elapsed_time_s, summary.completed_within_45_min_limit)
        logger.info("UAV Max Flight Time:          %.1f s (20.0 min)", summary.uav_max_flight_time_s)
        logger.info("Battery Critical Recalls:     %d (Task handoffs: %d)", summary.battery_critical_rth_count, summary.task_handoff_count)
        logger.info("Zero-Charge Violation Free:   %s", summary.no_uav_zero_charge_violation)
        logger.info("Max Comm Range Limit:         %.1f m", summary.max_comm_range_limit_m)
        logger.info("Range Gate Breaches:          %d (Max hop dist: %.2fm)", summary.range_gate_breaches, summary.max_hop_distance_recorded_m)
        logger.info("Min Inter-UAV Separation:     %.2f m (Safety limit: >= 20.0m)", summary.min_inter_uav_separation_m)
        logger.info("Max Operational Altitude:     %.2f m (Ceiling: <= 100.0m)", summary.max_height_recorded_m)
        logger.info("Max Flight Speed Limit:       %.1f m/s (Recorded: %.2fm/s, Violations: %d)", summary.max_flight_speed_limit_mps, summary.max_speed_recorded_mps, summary.speed_violation_count)
        logger.info("Internal Routing Latency:     %.2fs, %d over %.1fs (legacy relay only, NOT detection-to-GCS)", summary.max_reporting_latency_recorded_s, summary.reporting_latency_breaches, summary.max_reporting_latency_limit_s)
        logger.info("Relay Role Reallocations:     %d", summary.relay_reallocations)
        logger.info("Fault Recovery Events:        %d (Avg recovery: %.2fs)", summary.resolved_failure_events, summary.average_recovery_time_s)
        logger.info("Safety Violations (Target 0): %d (Geofence: %d, Collisions: %d, Speed: %d, No Breach: %s)", summary.safety_violation_count, summary.geofence_violations, summary.collision_risks, summary.speed_violation_count, summary.no_geofence_breach)
        logger.info("Summary JSON Log:             %s", self.summary_file)
        logger.info("==========================================================")

    def save_summary_json(self, summary: SwarmMetricsSummary) -> None:
        """Write structured summary to JSON file matching Phase 3 Section 10 requirements."""
        data = asdict(summary)
        
        # Structure nested sections per Section 10 specification
        data["phase_1_heartbeat"] = {
            "total_failure_events": summary.total_failure_events,
            "resolved_failure_events": summary.resolved_failure_events,
            "average_recovery_time_s": summary.average_recovery_time_s
        }
        data["phase_2_dtn_routing"] = {
            "total_packets_generated": summary.total_packets_generated,
            "total_packets_delivered": summary.total_packets_delivered,
            "packet_delivery_ratio": summary.packet_delivery_ratio,
            "packet_delivery_status": summary.packet_delivery_status,
            "average_latency_ms": summary.average_latency_ms,
            "hop_1_packets": summary.hop_1_packets,
            "hop_2_packets": summary.hop_2_packets,
            "hop_3_packets": summary.hop_3_packets,
            "max_buffer_queue_size": summary.max_buffer_queue_size,
            "origin_cache_cleared_count": summary.origin_cache_cleared_count
        }
        data["phase_3_mule_and_jamming"] = {
            "data_mule_protocol": {
                "sessions": {
                    "initiated": summary.mule_sessions_initiated,
                    "completed": summary.mule_sessions_completed,
                    "failed": summary.mule_sessions_failed,
                    "active": max(0, summary.mule_sessions_initiated - summary.mule_sessions_completed - summary.mule_sessions_failed)
                },
                "packets_transferred": summary.mule_packets_transferred,
                "average_transfer_time_s": round(summary.mule_transfer_duration_total_s / max(1, summary.mule_sessions_completed), 2),
                "resume_count": summary.mule_resume_count
            },
            "rf_jamming": {
                "jamming_events": summary.jamming_events_detected,
                "severity_distribution": summary.jamming_events_by_severity,
                "channel_hops": summary.channel_hops_total,
                "channels_used": list(summary.channels_used),
                "per_improvement": {
                    "before_hop": summary.average_per_pre_hop,
                    "after_hop": summary.average_per_post_hop
                }
            },
            "isolation_mode": {
                "entries": summary.isolation_mode_entries,
                "exits": summary.isolation_mode_exits,
                "total_duration_s": summary.total_isolation_duration_s,
                "max_duration_s": summary.max_isolation_duration_s,
                "exit_reasons": summary.isolation_exit_reason_distribution,
                "beacons_transmitted": summary.beacon_transmissions_during_isolation
            }
        }

        with open(self.summary_file, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
        logger.info("[Logger] Saved mission metrics summary to %s", self.summary_file)

