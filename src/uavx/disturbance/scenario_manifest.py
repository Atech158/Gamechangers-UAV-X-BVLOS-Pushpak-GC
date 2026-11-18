"""
Scenario Manifest Generator for UAV-X Disturbance Framework.
Generates structured, reproducible scenario.json manifests linking run configuration,
injected disturbance lifecycles, and output log references.
"""

from __future__ import annotations
import json
import logging
from dataclasses import dataclass, asdict, field
from datetime import datetime, timezone, timedelta
from pathlib import Path
from typing import Dict, List, Optional, Any

from uavx.disturbance.models import DisturbanceEventRecord

logger = logging.getLogger(__name__)

IST = timezone(timedelta(hours=5, minutes=30), name="IST")


def get_ist_now() -> datetime:
    return datetime.now(IST)


@dataclass
class ScenarioManifest:
    """
    Structured metadata manifest documenting mission initial conditions,
    scheduled and applied disturbances, log references, and final outcomes.
    """
    scenario_id: str
    run_id: str
    created_at_ist: str = field(default_factory=lambda: get_ist_now().strftime("%Y-%m-%d %H:%M:%S IST"))
    created_at_epoch: float = field(default_factory=lambda: get_ist_now().timestamp())
    software_version: str = "Phase 4 / Stage 2 Disturbance Integration v1.0"
    source_revision: str = "5378402e1f9294f33978a8462f11589eef6af6ad"
    seed_policy: str = "Deterministic explicit scenario parameters. Internal seeds are reserved for stress testing."
    
    # Initial Mission Conditions
    initial_conditions: Dict[str, Any] = field(default_factory=dict)
    
    # Disturbance Accounting
    total_disturbances_count: int = 0
    disturbances_scheduled_count: int = 0
    disturbances_applied_count: int = 0
    disturbances_completed_count: int = 0
    disturbances_rejected_count: int = 0
    disturbances_failed_count: int = 0
    
    # Full Event Records
    events: List[Dict[str, Any]] = field(default_factory=list)
    
    # Associated Log References
    log_references: Dict[str, str] = field(default_factory=lambda: {
        "disturbances_log": "disturbances.log",
        "flight_summary_json": "flight_summary.json",
        "milestones_log": "milestones.log",
        "actions_csv": "actions.csv",
        "telemetry_csv": "telemetry.csv",
        "verified_metrics_report_json": "verified_metrics_report.json",
    })
    
    # Mission Outcome Summary
    mission_outcome: Dict[str, Any] = field(default_factory=dict)

    def save_json(self, output_path: str | Path) -> Path:
        """Write scenario manifest to JSON."""
        p = Path(output_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2)
        logger.info("[ScenarioManifest] Saved scenario manifest to %s", p)
        return p


class ScenarioManifestBuilder:
    """Helper to assemble ScenarioManifest from orchestrator runtime state."""

    @staticmethod
    def build(
        run_id: str,
        orchestrator: Any,
        event_records: List[DisturbanceEventRecord],
        mission_summary: Optional[Dict[str, Any]] = None,
    ) -> ScenarioManifest:
        cfg = getattr(orchestrator, "config", None)
        init_cond: Dict[str, Any] = {}
        if cfg:
            init_cond = {
                "mission_name": getattr(getattr(cfg, "mission", None), "name", "UAVX_Mission"),
                "allotted_time_s": getattr(getattr(cfg, "mission", None), "allotted_time_s", 2700.0),
                "fleet_size": len(getattr(cfg, "fleet", [])),
                "fleet_ids": [u.id for u in getattr(cfg, "fleet", [])],
                "initial_roles": {u.id: u.initial_role for u in getattr(cfg, "fleet", [])},
                "gcs_position": (
                    getattr(getattr(cfg, "gcs", None), "local_x_m", -75.0),
                    getattr(getattr(cfg, "gcs", None), "local_y_m", 500.0),
                    getattr(getattr(cfg, "gcs", None), "local_z_m", 1.5),
                ),
                "geofence": {
                    "min_x_m": getattr(getattr(getattr(cfg, "safety", None), "geofence", None), "min_x_m", -100.0),
                    "max_x_m": getattr(getattr(getattr(cfg, "safety", None), "geofence", None), "max_x_m", 1020.0),
                    "min_y_m": getattr(getattr(getattr(cfg, "safety", None), "geofence", None), "min_y_m", -20.0),
                    "max_y_m": getattr(getattr(getattr(cfg, "safety", None), "geofence", None), "max_y_m", 1020.0),
                    "max_alt_m": getattr(getattr(getattr(cfg, "safety", None), "geofence", None), "max_alt_m", 100.0),
                },
            }

        events_dict = [rec.to_dict() for rec in event_records]
        applied_cnt = sum(1 for r in event_records if r.status in ("ACTIVE", "SUCCESS"))
        completed_cnt = sum(1 for r in event_records if r.lifecycle_state == "COMPLETED" or r.status == "SUCCESS")
        rejected_cnt = sum(1 for r in event_records if r.lifecycle_state == "REJECTED" or r.status == "REJECTED")
        failed_cnt = sum(1 for r in event_records if r.lifecycle_state == "FAILED" or r.status == "FAILED")
        scheduled_cnt = len(event_records)

        manifest = ScenarioManifest(
            scenario_id=f"scenario_{run_id}",
            run_id=run_id,
            initial_conditions=init_cond,
            total_disturbances_count=len(event_records),
            disturbances_scheduled_count=scheduled_cnt,
            disturbances_applied_count=applied_cnt,
            disturbances_completed_count=completed_cnt,
            disturbances_rejected_count=rejected_cnt,
            disturbances_failed_count=failed_cnt,
            events=events_dict,
            mission_outcome=mission_summary or {},
        )
        return manifest
