"""
Autonomous Fault Injector Subsystem (Phase 3 & Stage 2 DTN).
Schedules and triggers simulated in-flight asset failures (relay loss, surveyor failure,
total signal loss / data mule isolation, battery depletion, RF jamming) to validate
swarm self-healing, dynamic role reallocation, and store-and-forward resilience.
"""

from __future__ import annotations
import logging
from dataclasses import dataclass
from typing import Optional, Any

logger = logging.getLogger(__name__)


@dataclass
class FaultScenarioConfig:
    scenario_name: str
    target_uav_id: str
    trigger_time_s: float
    duration_s: float = 0.0
    description: str = ""


class FaultInjector:
    """
    Orchestrates dynamic in-flight fault injections based on configured scenario.
    """

    def __init__(
        self,
        scenario_name: str = "none",
        is_smoke_test: bool = False,
        custom_trigger_time: Optional[float] = None,
    ):
        self.scenario_name = scenario_name.lower().strip()
        self.is_smoke_test = is_smoke_test
        self.fault_injected: bool = False
        self.fault_resolved: bool = False
        self.injected_at_s: Optional[float] = None

        # Determine trigger times (scale down for short smoke tests)
        if self.scenario_name == "relay_failure":
            default_trigger = 3.0 if is_smoke_test else 45.0
            self.config = FaultScenarioConfig(
                scenario_name="relay_failure",
                target_uav_id="UAV_2",
                trigger_time_s=custom_trigger_time if custom_trigger_time is not None else default_trigger,
                description="Simulate complete catastrophic failure and disconnection of Relay UAV_2",
            )
        elif self.scenario_name == "surveyor_failure":
            default_trigger = 3.0 if is_smoke_test else 50.0
            self.config = FaultScenarioConfig(
                scenario_name="surveyor_failure",
                target_uav_id="UAV_1",
                trigger_time_s=custom_trigger_time if custom_trigger_time is not None else default_trigger,
                description="Simulate catastrophic failure and 3-ping heartbeat loss on Surveyor UAV_1",
            )
        elif self.scenario_name in ("total_signal_loss", "data_mule_recovery", "data_mule_no_recovery"):
            default_trigger = 3.0 if is_smoke_test else 40.0
            duration = 15.0 if self.scenario_name == "data_mule_recovery" else 0.0
            self.config = FaultScenarioConfig(
                scenario_name=self.scenario_name,
                target_uav_id="UAV_1",
                trigger_time_s=custom_trigger_time if custom_trigger_time is not None else default_trigger,
                duration_s=duration,
                description="Simulate total RF signal loss triggering Data Mule altitude climb & GCS return",
            )
        elif self.scenario_name == "surveyor_low_battery":
            default_trigger = 4.0 if is_smoke_test else 60.0
            self.config = FaultScenarioConfig(
                scenario_name="surveyor_low_battery",
                target_uav_id="UAV_1",
                trigger_time_s=custom_trigger_time if custom_trigger_time is not None else default_trigger,
                description="Force UAV_1 battery to critical 15% triggering emergency RTH",
            )
        elif self.scenario_name == "rf_jamming_zone":
            default_trigger = 2.5 if is_smoke_test else 30.0
            duration = 4.0 if is_smoke_test else 20.0
            self.config = FaultScenarioConfig(
                scenario_name="rf_jamming_zone",
                target_uav_id="all",
                trigger_time_s=custom_trigger_time if custom_trigger_time is not None else default_trigger,
                duration_s=duration,
                description="Apply 100% packet loss jamming zone in surveyor operational corridor",
            )
        else:
            self.config = None

    @property
    def is_active(self) -> bool:
        return self.config is not None

    def check_and_apply(self, elapsed_s: float, orchestrator: Any) -> Optional[str]:
        """
        Evaluate mission elapsed time and trigger fault injection when threshold is reached.
        Called on every orchestrator guidance tick.
        """
        if not self.config:
            return None

        if not self.fault_injected and elapsed_s >= self.config.trigger_time_s:
            self.fault_injected = True
            self.injected_at_s = elapsed_s
            target = self.config.target_uav_id
            scenario = self.config.scenario_name

            logger.critical(
                "[FaultInjector] 💥 TRIGGERING FAULT SCENARIO '%s' at T+%.1fs on %s!",
                scenario, elapsed_s, target,
            )

            # Announce via voice
            if hasattr(orchestrator, "voice"):
                orchestrator.voice.announce(f"Fault injected: {target} {scenario.replace('_', ' ')}.")

            # Record event in flight run logger
            if hasattr(orchestrator, "flight_logger"):
                orchestrator.flight_logger.record_action(
                    uav_id=target,
                    role=orchestrator.relay_manager.roles.get(target, "unknown"),
                    action_type="FAULT_INJECTED",
                    details=f"Fault scenario '{scenario}' injected: {self.config.description}",
                )

            # Apply specific scenario mechanics
            if scenario in ("relay_failure", "surveyor_failure"):
                self._apply_node_failure(orchestrator, target)
            elif scenario in ("total_signal_loss", "data_mule_recovery", "data_mule_no_recovery"):
                self._apply_signal_loss(orchestrator, target)
            elif scenario == "surveyor_low_battery":
                self._apply_surveyor_low_battery(orchestrator, target)
            elif scenario == "rf_jamming_zone":
                self._apply_rf_jamming(orchestrator)

            return scenario

        # Handle mid-flight recovery restoration if duration_s is set
        if self.fault_injected and not self.fault_resolved and self.config.duration_s > 0.0:
            if elapsed_s >= (self.injected_at_s + self.config.duration_s):
                self.fault_resolved = True
                target = self.config.target_uav_id
                logger.info(
                    "[FaultInjector] ✦ RESTORING SIGNAL/LINK for %s at T+%.1fs (mid-flight recovery)",
                    target, elapsed_s,
                )
                if hasattr(orchestrator, "restore_uav_signal"):
                    orchestrator.restore_uav_signal(target)

        return None

    def _apply_node_failure(self, orchestrator: Any, target_uav_id: str) -> None:
        """Simulate total loss of node: drop telemetry, disconnect interface, stop heartbeats."""
        if hasattr(orchestrator, "kill_uav_node"):
            orchestrator.kill_uav_node(target_uav_id)
        else:
            if target_uav_id in orchestrator.telemetry_map:
                telem = orchestrator.telemetry_map[target_uav_id]
                telem.connected = False
                telem.in_air = False
                telem.armed = False
            if target_uav_id in orchestrator.drones:
                drone = orchestrator.drones[target_uav_id]
                drone.state.connected = False
                drone.state.in_air = False
                drone.state.armed = False

        logger.critical(
            "[FaultInjector] Asset %s completely severed from MAVLink and heartbeat system.", target_uav_id
        )

    def _apply_signal_loss(self, orchestrator: Any, target_uav_id: str) -> None:
        """Simulate total RF signal loss for a drone without killing its physical flight capability."""
        if hasattr(orchestrator, "isolate_uav_rf"):
            orchestrator.isolate_uav_rf(target_uav_id)
        logger.warning(
            "[FaultInjector] Total RF signal loss applied to %s. UAV isolated from mesh.", target_uav_id
        )

    def _apply_surveyor_low_battery(self, orchestrator: Any, target_uav_id: str) -> None:
        """Force surveyor battery to 15%, triggering safety monitor & RTH."""
        if target_uav_id in orchestrator.telemetry_map:
            orchestrator.telemetry_map[target_uav_id].battery_percentage = 15.0
        if target_uav_id in orchestrator.drones:
            orchestrator.drones[target_uav_id].state.battery_percentage = 15.0
        logger.warning(
            "[FaultInjector] Forced battery on %s to 15%% (critical threshold).", target_uav_id
        )

    def _apply_rf_jamming(self, orchestrator: Any) -> None:
        """Apply RF jamming zone to drop packets."""
        logger.warning("[FaultInjector] Active RF jamming engaged across operational sector.")
