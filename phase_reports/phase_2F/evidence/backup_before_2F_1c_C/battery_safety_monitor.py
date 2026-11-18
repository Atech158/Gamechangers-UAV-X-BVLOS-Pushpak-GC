"""
Battery Safety Monitor Module for UAV-X Swarm (Phase 4).
Maintains per-UAV timestamped battery states, lifecycle state machines,
stale telemetry detection, hysteresis latching, and RTH safety triggers.
"""

from __future__ import annotations
import enum
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from uavx.config import BatteryConfig, SafetyConfig, BATTERY_RTH_THRESHOLD_PCT


logger = logging.getLogger(__name__)


class BatterySafetyState(enum.Enum):
    """Lifecycle states for UAV battery safety."""
    NORMAL = "NORMAL"
    LOW_BATTERY_WARNING = "LOW_BATTERY_WARNING"
    RTH_REQUESTED = "RTH_REQUESTED"
    RTH_IN_PROGRESS = "RTH_IN_PROGRESS"
    RTH_COMPLETED = "RTH_COMPLETED"
    CRITICAL_BATTERY = "CRITICAL_BATTERY"
    BATTERY_TELEMETRY_STALE = "BATTERY_TELEMETRY_STALE"
    RTH_FAILED = "RTH_FAILED"


@dataclass
class UAVBatteryRecord:
    """Authoritative timestamped battery telemetry snapshot for a single UAV."""
    uav_id: str
    battery_remaining_pct: float = 100.0
    voltage_v: float = 16.8
    current_a: Optional[float] = None
    last_update_s: float = field(default_factory=time.time)
    state: BatterySafetyState = BatterySafetyState.NORMAL
    rth_trigger_time_s: Optional[float] = None
    rth_completion_time_s: Optional[float] = None
    rth_trigger_reason: Optional[str] = None
    rth_command_accepted: bool = False
    home_position: Optional[Tuple[float, float, float]] = None
    initial_rth_distance_m: Optional[float] = None
    distance_to_home_m: float = 0.0
    is_stale: bool = False
    warning_logged: bool = False


@dataclass
class BatteryMonitorConfig:
    """Configurable and validated thresholds for battery safety monitoring."""
    warning_percent: float = 25.0
    rth_threshold_percent: float = BATTERY_RTH_THRESHOLD_PCT  # 20.0%
    critical_threshold_percent: float = 10.0
    emergency_cutoff_percent: float = 5.0
    stale_telemetry_timeout_s: float = 5.0
    rth_completion_distance_m: float = 3.0
    rth_completion_altitude_m: float = 1.0
    rth_timeout_s: float = 180.0
    hysteresis_pct: float = 1.0

    def validate(self) -> None:
        """Ensure threshold hierarchy is strictly valid."""
        if not (0.0 <= self.emergency_cutoff_percent < self.critical_threshold_percent
                < self.rth_threshold_percent < self.warning_percent <= 100.0):
            raise ValueError(
                f"Invalid battery thresholds order: cutoff({self.emergency_cutoff_percent}%) < "
                f"critical({self.critical_threshold_percent}%) < rth({self.rth_threshold_percent}%) < "
                f"warning({self.warning_percent}%)"
            )
        if self.stale_telemetry_timeout_s <= 0:
            raise ValueError("stale_telemetry_timeout_s must be positive")
        if self.rth_timeout_s <= 0:
            raise ValueError("rth_timeout_s must be positive")


class BatterySafetyMonitor:
    """
    Centralized Battery Safety Monitor managing continuous telemetry evaluation,
    hysteresis latching, stale data watchdog, and RTH initiation/completion tracking.
    """

    def __init__(
        self,
        config: Optional[BatteryMonitorConfig] = None,
        safety_config: Optional[SafetyConfig] = None
    ):
        if config is None:
            if safety_config and hasattr(safety_config, "battery"):
                b = safety_config.battery
                self.config = BatteryMonitorConfig(
                    warning_percent=b.warning_percent,
                    rth_threshold_percent=b.critical_rth_percent,
                    critical_threshold_percent=10.0,
                )
            else:
                self.config = BatteryMonitorConfig()
        else:
            self.config = config

        self.config.validate()
        self.records: Dict[str, UAVBatteryRecord] = {}
        self.rth_requests_count: int = 0
        self.rth_completions_count: int = 0
        self.rth_failures_count: int = 0
        self.stale_events_count: int = 0
        self.critical_events_count: int = 0

    def register_uav(
        self,
        uav_id: str,
        home_pos: Optional[Tuple[float, float, float]] = None,
        now_s: Optional[float] = None
    ) -> UAVBatteryRecord:
        """Register a UAV under active battery monitoring."""
        now = now_s if now_s is not None else time.time()
        record = UAVBatteryRecord(
            uav_id=uav_id,
            home_position=home_pos,
            last_update_s=now,
            state=BatterySafetyState.NORMAL
        )
        self.records[uav_id] = record
        return record

    def update_telemetry(
        self,
        uav_id: str,
        battery_pct: float,
        voltage_v: float = 16.8,
        current_a: Optional[float] = None,
        now_s: Optional[float] = None
    ) -> None:
        """Update authoritative battery telemetry for a UAV."""
        now = now_s if now_s is not None else time.time()
        if uav_id not in self.records:
            self.register_uav(uav_id, now_s=now)

        rec = self.records[uav_id]
        rec.battery_remaining_pct = max(0.0, min(100.0, battery_pct))
        rec.voltage_v = voltage_v
        rec.current_a = current_a
        rec.last_update_s = now
        rec.is_stale = False

    def evaluate_uav(
        self,
        uav_id: str,
        current_pos: Tuple[float, float, float],
        in_air: bool = True,
        landed_state: str = "IN_AIR",
        now_s: Optional[float] = None
    ) -> Tuple[BatterySafetyState, Optional[str]]:
        """
        Evaluate a single UAV's battery safety status and state machine transitions.
        Returns (current_state, event_description_if_transitioned).
        """
        now = now_s if now_s is not None else time.time()
        if uav_id not in self.records:
            self.register_uav(uav_id, now_s=now)

        rec = self.records[uav_id]
        prev_state = rec.state
        event_msg: Optional[str] = None

        # 1. Check Telemetry Freshness
        telemetry_age_s = now - rec.last_update_s
        if telemetry_age_s > self.config.stale_telemetry_timeout_s:
            if not rec.is_stale:
                rec.is_stale = True
                self.stale_events_count += 1
                logger.warning(
                    "[BatteryMonitor] %s battery telemetry STALE (age=%.2fs > %.1fs)",
                    uav_id, telemetry_age_s, self.config.stale_telemetry_timeout_s
                )
            # If not already committed to RTH, transition to STALE
            if rec.state not in (BatterySafetyState.RTH_IN_PROGRESS, BatterySafetyState.RTH_COMPLETED):
                rec.state = BatterySafetyState.BATTERY_TELEMETRY_STALE
                if prev_state != BatterySafetyState.BATTERY_TELEMETRY_STALE:
                    event_msg = f"Battery telemetry stale (age={telemetry_age_s:.1f}s)"
                return rec.state, event_msg

        # Update distance to home
        if rec.home_position:
            dx = current_pos[0] - rec.home_position[0]
            dy = current_pos[1] - rec.home_position[1]
            dz = current_pos[2] - rec.home_position[2]
            rec.distance_to_home_m = (dx**2 + dy**2 + dz**2)**0.5
        else:
            rec.distance_to_home_m = 0.0

        pct = rec.battery_remaining_pct

        # 2. State Machine Transitions

        # Critical threshold (< critical_threshold_percent)
        if pct <= self.config.critical_threshold_percent:
            if rec.state != BatterySafetyState.CRITICAL_BATTERY and rec.state != BatterySafetyState.RTH_COMPLETED:
                rec.state = BatterySafetyState.CRITICAL_BATTERY
                self.critical_events_count += 1
                event_msg = f"Critical battery ({pct:.1f}% <= {self.config.critical_threshold_percent}%). Emergency response active."
                logger.critical("[BatteryMonitor] %s %s", uav_id, event_msg)
                return rec.state, event_msg
            # Stay critical. Falling through to the RTH trigger below made the state alternate every tick (found
            # live, Phase 2D-FIX flight L4), repeating the transition and inflating the event counters.
            if rec.state == BatterySafetyState.CRITICAL_BATTERY:
                if (rec.distance_to_home_m <= self.config.rth_completion_distance_m
                        and (landed_state in ("ON_GROUND", "LANDED") or not in_air)):
                    rec.state = BatterySafetyState.RTH_COMPLETED
                    rec.rth_completion_time_s = now
                    self.rth_completions_count += 1
                    event_msg = f"RTH completed on critical battery (dist={rec.distance_to_home_m:.1f}m)."
                    logger.info("[BatteryMonitor] %s %s", uav_id, event_msg)
                    return rec.state, event_msg
                return rec.state, None

        # RTH In Progress: Check completion or timeout
        if rec.state == BatterySafetyState.RTH_IN_PROGRESS:
            elapsed_rth = now - (rec.rth_trigger_time_s or now)
            # Check completion: near home and on ground/low altitude
            is_near_home = rec.distance_to_home_m <= self.config.rth_completion_distance_m
            is_landed = (landed_state in ("ON_GROUND", "LANDED") or not in_air or
                         current_pos[2] <= self.config.rth_completion_altitude_m)

            if is_near_home and is_landed:
                rec.state = BatterySafetyState.RTH_COMPLETED
                rec.rth_completion_time_s = now
                self.rth_completions_count += 1
                event_msg = f"RTH completed successfully in {elapsed_rth:.1f}s (dist={rec.distance_to_home_m:.1f}m)."
                logger.info("[BatteryMonitor] %s %s", uav_id, event_msg)
                return rec.state, event_msg

            # Check timeout
            if elapsed_rth > self.config.rth_timeout_s:
                rec.state = BatterySafetyState.RTH_FAILED
                self.rth_failures_count += 1
                event_msg = f"RTH timed out after {elapsed_rth:.1f}s (dist={rec.distance_to_home_m:.1f}m)."
                logger.error("[BatteryMonitor] %s %s", uav_id, event_msg)
                return rec.state, event_msg

            return rec.state, None

        # RTH Completed or Failed: Latched terminal states
        if rec.state in (BatterySafetyState.RTH_COMPLETED, BatterySafetyState.RTH_FAILED):
            return rec.state, None

        # RTH Trigger Threshold (pct <= rth_threshold_percent)
        if pct <= self.config.rth_threshold_percent:
            if rec.state != BatterySafetyState.RTH_REQUESTED and rec.state != BatterySafetyState.RTH_IN_PROGRESS:
                rec.state = BatterySafetyState.RTH_REQUESTED
                rec.rth_trigger_time_s = now
                rec.rth_trigger_reason = f"Battery charge {pct:.1f}% <= {self.config.rth_threshold_percent}%"
                rec.initial_rth_distance_m = rec.distance_to_home_m
                self.rth_requests_count += 1
                event_msg = f"Battery RTH triggered ({pct:.1f}% <= {self.config.rth_threshold_percent}%)."
                logger.warning("[BatteryMonitor] %s %s", uav_id, event_msg)
                return rec.state, event_msg

        # Low Battery Warning (pct <= warning_percent)
        elif pct <= self.config.warning_percent:
            if rec.state == BatterySafetyState.NORMAL:
                rec.state = BatterySafetyState.LOW_BATTERY_WARNING
                if not rec.warning_logged:
                    rec.warning_logged = True
                    event_msg = f"Low battery warning ({pct:.1f}% <= {self.config.warning_percent}%)."
                    logger.warning("[BatteryMonitor] %s %s", uav_id, event_msg)
                return rec.state, event_msg

        # Normal State (above warning + hysteresis)
        elif pct > (self.config.warning_percent + self.config.hysteresis_pct):
            if rec.state == BatterySafetyState.LOW_BATTERY_WARNING:
                rec.state = BatterySafetyState.NORMAL
                rec.warning_logged = False
                event_msg = f"Battery restored to normal ({pct:.1f}%)."
                return rec.state, event_msg

        return rec.state, None

    def mark_rth_in_progress(self, uav_id: str, command_accepted: bool = True) -> None:
        """Mark that the RTH command has been dispatched and accepted."""
        if uav_id in self.records:
            rec = self.records[uav_id]
            rec.rth_command_accepted = command_accepted
            rec.state = BatterySafetyState.RTH_IN_PROGRESS
            logger.info("[BatteryMonitor] %s RTH transitioned to IN_PROGRESS (command_accepted=%s).",
                        uav_id, command_accepted)

    def is_uav_eligible_for_tasks(self, uav_id: str) -> bool:
        """Check if UAV is healthy and eligible for new survey/relay tasks."""
        if uav_id not in self.records:
            return True
        rec = self.records[uav_id]
        # Ineligible if in RTH, critical, stale, or failed
        ineligible_states = {
            BatterySafetyState.RTH_REQUESTED,
            BatterySafetyState.RTH_IN_PROGRESS,
            BatterySafetyState.RTH_COMPLETED,
            BatterySafetyState.CRITICAL_BATTERY,
            BatterySafetyState.BATTERY_TELEMETRY_STALE,
            BatterySafetyState.RTH_FAILED,
        }
        return (rec.state not in ineligible_states) and not rec.is_stale

    def get_summary_metrics(self) -> Dict[str, float]:
        """Return summary metrics for verification."""
        return {
            "rth_requests_count": float(self.rth_requests_count),
            "rth_completions_count": float(self.rth_completions_count),
            "rth_failures_count": float(self.rth_failures_count),
            "stale_events_count": float(self.stale_events_count),
            "critical_events_count": float(self.critical_events_count),
        }
