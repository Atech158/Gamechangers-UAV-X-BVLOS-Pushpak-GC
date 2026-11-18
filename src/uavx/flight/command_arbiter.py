"""
Command Arbiter Module for UAV-X Swarm (Phase 4).
Enforces strict command priority hierarchy and prevents conflicting flight commands.
"""

from __future__ import annotations
import enum
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple


logger = logging.getLogger(__name__)


class CommandPriority(enum.IntEnum):
    """
    Strict 6-level safety priority hierarchy. Lower integer = Higher priority.
    """
    FAILSAFE_EMERGENCY = 1       # Vehicle failsafes, emergency land/disarm
    BATTERY_RTH = 2              # Mandatory battery-triggered return-to-home
    OPERATOR_OVERRIDE = 3        # Explicit ground operator intervention
    CONNECTIVITY_RECOVERY = 4    # Isolation data mule climb and return
    MISSION_POI_NAV = 5          # Normal surveyor POI transit and dwell
    RELAY_OPTIMIZATION = 6       # Intermediate relay positioning and loiter


@dataclass
class ActiveCommand:
    """Record of currently active arbitrated command for a UAV."""
    uav_id: str
    priority: CommandPriority
    command_type: str            # "RTL", "LAND", "GOTO", "HOLD", "TAKEOFF"
    target_lat: Optional[float] = None
    target_lon: Optional[float] = None
    target_alt_m: Optional[float] = None
    issuer: str = "orchestrator"
    reason: str = "normal_mission"
    timestamp_s: float = field(default_factory=time.time)


class CommandArbiter:
    """
    Centralized flight command arbiter ensuring safety-critical commands (e.g. Battery RTH)
    lock out lower-priority mission or relay navigation commands.
    """

    def __init__(self):
        self.active_commands: Dict[str, ActiveCommand] = {}
        self.rejections_count: int = 0
        self.overrides_count: int = 0

    def request_command(
        self,
        uav_id: str,
        priority: CommandPriority,
        command_type: str,
        target_lat: Optional[float] = None,
        target_lon: Optional[float] = None,
        target_alt_m: Optional[float] = None,
        issuer: str = "orchestrator",
        reason: str = "",
        now_s: Optional[float] = None
    ) -> bool:
        """
        Request flight command execution for a UAV.
        Returns True if command is permitted and granted ownership; False if rejected.
        """
        now = now_s if now_s is not None else time.time()
        current_cmd = self.active_commands.get(uav_id)

        if current_cmd is not None:
            # If current command has strictly higher priority (lower integer value), reject
            if int(priority) > int(current_cmd.priority):
                self.rejections_count += 1
                logger.debug(
                    "[CommandArbiter] Rejected %s request for %s (priority %s < active %s: %s)",
                    command_type, uav_id, priority.name, current_cmd.priority.name, current_cmd.reason
                )
                return False

            if int(priority) < int(current_cmd.priority):
                self.overrides_count += 1
                logger.info(
                    "[CommandArbiter] Higher-priority %s (%s) overriding %s (%s) for %s",
                    command_type, priority.name, current_cmd.command_type, current_cmd.priority.name, uav_id
                )

        # Grant and update active command
        self.active_commands[uav_id] = ActiveCommand(
            uav_id=uav_id,
            priority=priority,
            command_type=command_type,
            target_lat=target_lat,
            target_lon=target_lon,
            target_alt_m=target_alt_m,
            issuer=issuer,
            reason=reason,
            timestamp_s=now
        )
        return True

    def can_issue_mission_nav(self, uav_id: str) -> bool:
        """Check if ordinary mission navigation (Priority 5) is permitted for UAV."""
        current_cmd = self.active_commands.get(uav_id)
        if current_cmd is None:
            return True
        # If currently under Priority 1, 2, 3, or 4, mission nav is locked out
        return int(current_cmd.priority) >= int(CommandPriority.MISSION_POI_NAV)

    def is_in_rth(self, uav_id: str) -> bool:
        """Check if UAV is actively committed to Return-To-Home."""
        current_cmd = self.active_commands.get(uav_id)
        if current_cmd is None:
            return False
        return current_cmd.priority == CommandPriority.BATTERY_RTH or current_cmd.command_type == "RTL"

    def release_command(self, uav_id: str) -> None:
        """Clear active command for UAV upon completion or disarm."""
        if uav_id in self.active_commands:
            del self.active_commands[uav_id]
