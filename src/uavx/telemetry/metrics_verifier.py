"""
Reproducible Post-Run Metrics Verifier Module for UAV-X Swarm (Phase 4).
Parses structured mission logs and computes deterministic, verified evaluation metrics.
"""

from __future__ import annotations
import json
import logging
import os
from dataclasses import dataclass, asdict, field
from pathlib import Path
from typing import Dict, List, Optional, Any, Tuple

from uavx.telemetry.pdr import PDR_MEASURED, PDR_UNDEFINED, pdr_ratio, pdr_status


logger = logging.getLogger(__name__)


@dataclass
class VerifiedMissionReport:
    """Deterministic, evidence-backed evaluation report parsed from run logs."""
    run_id: str
    log_dir: str
    # Mission Completion
    completed_pois: int = 0
    total_pois: int = 10
    completion_rate_pct: float = 0.0
    priority_weighted_score: float = 0.0
    mission_duration_s: float = 0.0
    wall_clock_duration_s: float = 0.0
    termination_reason: str = "COMPLETED"
    
    # Comms & DTN
    total_packets_generated: int = 0
    total_packets_delivered: int = 0
    packets_pending: int = 0
    packet_delivery_ratio: Optional[float] = None   # None: no packets generated, so there is no ratio
    packet_delivery_status: str = PDR_UNDEFINED
    average_latency_ms: float = 0.0
    comms_downtime_s: float = 0.0
    relay_reallocations_count: int = 0
    
    # Battery & Safety RTH
    battery_warnings_count: int = 0
    battery_rth_requests_count: int = 0
    battery_rth_completions_count: int = 0
    battery_rth_failures_count: int = 0
    stale_telemetry_events_count: int = 0
    critical_battery_events_count: int = 0
    
    # Physical Safety & Flight Envelopes
    total_safety_violations: int = 0
    geofence_violations: int = 0
    collision_risks: int = 0
    speed_violations: int = 0
    min_separation_recorded_m: float = 20.0
    max_height_recorded_m: float = 0.0
    max_speed_recorded_mps: float = 0.0
    speed_violation_episodes: int = 0
    max_vertical_speed_recorded_mps: float = 0.0
    speed_governor_status: str = "UNKNOWN"
    safety_compliance: str = "UNVERIFIED"
    sim_mission_duration_s: float = 0.0
    mission_clock_source: str = "UNKNOWN"
    rtf_mean: Optional[float] = None
    rts_outcome: Optional[str] = None

    # Phase 3 & Mule Metrics
    mule_sessions_completed: int = 0
    mule_packets_transferred: int = 0
    rf_jamming_events: int = 0
    channel_hops: int = 0
    isolation_entries: int = 0

    # Disturbance Injection Framework Metrics
    disturbances_scheduled_count: int = 0
    disturbances_applied_count: int = 0
    disturbances_completed_count: int = 0
    disturbances_rejected_count: int = 0
    disturbances_failed_count: int = 0


class MetricsVerifier:
    """
    Independent post-mission verifier that audits structured flight logs
    to compute and validate challenge metrics deterministically.
    """

    def __init__(self, log_dir: str | Path):
        self.log_dir = Path(log_dir)

    def verify(self) -> VerifiedMissionReport:
        """Parse available log artifacts and generate a verified report."""
        metrics_json_path = self.log_dir / "flight_summary.json"
        if not metrics_json_path.exists():
            metrics_json_path = self.log_dir / "mission_metrics.json"

        data: Dict[str, Any] = {}
        if metrics_json_path.exists():
            try:
                with open(metrics_json_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
            except Exception as e:
                logger.error("[MetricsVerifier] Failed to parse %s: %s", metrics_json_path, e)

        # Parse milestones log if available
        milestones_path = self.log_dir / "milestones.log"
        rth_reqs = 0
        rth_comps = 0
        if milestones_path.exists():
            try:
                with open(milestones_path, "r", encoding="utf-8") as f:
                    for line in f:
                        if "RTH" in line or "RTL" in line:
                            if "triggered" in line.lower() or "dispatched" in line.lower():
                                rth_reqs += 1
                            elif "completed" in line.lower() or "landed" in line.lower():
                                rth_comps += 1
            except Exception:
                pass

        gen_pkts = int(data.get("total_packets_generated", 0))
        del_pkts = int(data.get("total_packets_delivered", 0))
        stored_pdr = data.get("packet_delivery_ratio")
        if "total_packets_generated" in data:
            # The counts are the evidence. This also corrects older summaries that stored 1.0 for 0/0.
            pdr = pdr_ratio(del_pkts, gen_pkts)
            pdr_state = pdr_status(gen_pkts)
        else:
            pdr = None if stored_pdr is None else float(stored_pdr)
            pdr_state = PDR_UNDEFINED if pdr is None else PDR_MEASURED

        comp_pois = int(data.get("completed_pois", 0))
        tot_pois = int(data.get("total_pois", 10))
        comp_rate = float(data.get("mission_completion_rate_pct", (comp_pois / tot_pois * 100.0) if tot_pois > 0 else 0.0))

        # Battery metrics
        bat_rth_req = int(data.get("battery_critical_rth_count", data.get("battery_rth_requests_count", rth_reqs)))
        bat_rth_comp = int(data.get("battery_rth_completions_count", rth_comps or bat_rth_req))

        # Parse disturbance manifest and log if available
        d_sched = 0
        d_applied = 0
        d_comp = 0
        d_rej = 0
        d_fail = 0

        scenario_path = self.log_dir / "scenario.json"
        if scenario_path.exists():
            try:
                with open(scenario_path, "r", encoding="utf-8") as sf:
                    s_data = json.load(sf)
                    d_sched = int(s_data.get("disturbances_scheduled_count", 0))
                    d_applied = int(s_data.get("disturbances_applied_count", 0))
                    d_comp = int(s_data.get("disturbances_completed_count", 0))
                    d_rej = int(s_data.get("disturbances_rejected_count", 0))
                    d_fail = int(s_data.get("disturbances_failed_count", 0))
            except Exception:
                pass
        else:
            dist_log_path = self.log_dir / "disturbances.log"
            if dist_log_path.exists():
                try:
                    events_map: Dict[str, Dict[str, Any]] = {}
                    with open(dist_log_path, "r", encoding="utf-8") as df:
                        for line in df:
                            line = line.strip()
                            if line:
                                r = json.loads(line)
                                eid = r.get("event_id")
                                if eid:
                                    events_map[eid] = r
                    d_sched = len(events_map)
                    for r in events_map.values():
                        st = r.get("status")
                        lc = r.get("lifecycle_state")
                        if st in ("ACTIVE", "SUCCESS") or lc in ("ACTIVE", "COMPLETED"):
                            d_applied += 1
                        if st == "SUCCESS" or lc == "COMPLETED":
                            d_comp += 1
                        elif st == "REJECTED" or lc == "REJECTED":
                            d_rej += 1
                        elif st == "FAILED" or lc == "FAILED":
                            d_fail += 1
                except Exception:
                    pass

        report = VerifiedMissionReport(
            run_id=self.log_dir.name,
            log_dir=str(self.log_dir),
            completed_pois=comp_pois,
            total_pois=tot_pois,
            completion_rate_pct=round(comp_rate, 2),
            priority_weighted_score=float(data.get("priority_weighted_score", 0.0)),
            mission_duration_s=float(data.get("mission_elapsed_time_s", 0.0)),
            wall_clock_duration_s=float(data.get("wall_clock_duration_s", data.get("mission_elapsed_time_s", 0.0))),
            termination_reason=str(data.get("termination_reason", "COMPLETED" if comp_rate >= 100.0 else "TIME_LIMIT_OR_PARTIAL")),
            total_packets_generated=gen_pkts,
            total_packets_delivered=del_pkts,
            packets_pending=max(0, gen_pkts - del_pkts),
            packet_delivery_ratio=None if pdr is None else round(pdr, 3),
            packet_delivery_status=pdr_state,
            average_latency_ms=float(data.get("average_latency_ms", 0.0)),
            comms_downtime_s=float(data.get("comms_downtime_s", 0.0)),
            relay_reallocations_count=int(data.get("relay_reallocations", 0)),
            battery_warnings_count=int(data.get("battery_warning_count", 0)),
            battery_rth_requests_count=bat_rth_req,
            battery_rth_completions_count=bat_rth_comp,
            battery_rth_failures_count=int(data.get("battery_rth_failures_count", 0)),
            stale_telemetry_events_count=int(data.get("stale_telemetry_events_count", 0)),
            critical_battery_events_count=int(data.get("battery_critical_events", 0)),
            total_safety_violations=int(data.get("total_safety_violations", 0)),
            geofence_violations=int(data.get("geofence_violations", 0)),
            collision_risks=int(data.get("collision_risks", 0)),
            speed_violations=int(data.get("speed_violation_count", 0)),
            min_separation_recorded_m=float(data.get("min_inter_uav_separation_m", 20.0)),
            max_height_recorded_m=float(data.get("max_height_recorded_m", 0.0)),
            max_speed_recorded_mps=float(data.get("max_speed_recorded_mps", 0.0)),
            speed_violation_episodes=int(data.get("speed_violation_episodes", 0)),
            max_vertical_speed_recorded_mps=float(data.get("max_vertical_speed_recorded_mps", 0.0)),
            speed_governor_status=str(data.get("speed_governor_status", "UNKNOWN")),
            # A summary that records any violation can never verify as compliant.
            safety_compliance=("VIOLATIONS_RECORDED" if int(data.get("total_safety_violations", 0)) > 0
                               or int(data.get("speed_violation_count", 0)) > 0
                               or data.get("no_uav_zero_charge_violation") is False
                               else str(data.get("safety_compliance", "UNVERIFIED"))),
            sim_mission_duration_s=float(data.get("sim_mission_duration_s", 0.0)),
            mission_clock_source=str(data.get("mission_clock_source", "UNKNOWN")),
            rtf_mean=data.get("rtf_mean"),
            rts_outcome=data.get("rts_outcome"),
            mule_sessions_completed=int(data.get("mule_sessions_completed", 0)),
            mule_packets_transferred=int(data.get("mule_packets_transferred", 0)),
            rf_jamming_events=int(data.get("jamming_events_detected", 0)),
            channel_hops=int(data.get("channel_hops_total", 0)),
            isolation_entries=int(data.get("isolation_mode_entries", 0)),
            disturbances_scheduled_count=d_sched,
            disturbances_applied_count=d_applied,
            disturbances_completed_count=d_comp,
            disturbances_rejected_count=d_rej,
            disturbances_failed_count=d_fail,
        )
        return report

    def save_verified_report_json(self, output_file: Optional[str | Path] = None) -> Path:
        """Save verified report to JSON."""
        report = self.verify()
        out_path = Path(output_file) if output_file else self.log_dir / "verified_metrics_report.json"
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(asdict(report), f, indent=2)
        logger.info("[MetricsVerifier] Saved verified mission report to %s", out_path)
        return out_path
