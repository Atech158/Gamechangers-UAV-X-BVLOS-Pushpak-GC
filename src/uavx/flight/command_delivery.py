"""
Phase 2F-1c-D: command delivery evidence and command ownership for the multi-UAV orchestrator.

A call to a backend method is not proof that the vehicle received anything. Each command the orchestrator dispatches
on the 2-UAV mission path is recorded with exactly one delivery status:

  COMMAND_REQUESTED     a procedure was started (e.g. a background guarded return); its outcome is tracked elsewhere
  COMMAND_SENT          the message was written to a link that was fresh before AND after the call, and the protocol
                        has no acknowledgement for it (SET_POSITION_TARGET_LOCAL_NED)
  COMMAND_ACKNOWLEDGED  the vehicle itself reported the outcome (mode seen in its HEARTBEAT, disarm seen, altitude
                        reached, return confirmed landed and disarmed)
  COMMAND_FAILED        nothing was dispatched (gate refused) or the vehicle reported failure on a still-fresh link
  DELIVERY_UNKNOWN      the link was not fresh after the call, the call raised, or it was cancelled

Ownership: once an EMERGENCY landing may have reached a vehicle, no other owner may command it again; emergency and
scheduled-landing commands are therefore never interleaved on one vehicle. Pure logic, no I/O.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple

AUTOPILOT_COMPONENT_ID = 1   # MAV_COMP_ID_AUTOPILOT1, as ardupilot_interface.AUTOPILOT_COMPONENT_ID


class Delivery(str, Enum):
    REQUESTED = "COMMAND_REQUESTED"
    SENT = "COMMAND_SENT"
    ACKNOWLEDGED = "COMMAND_ACKNOWLEDGED"
    FAILED = "COMMAND_FAILED"
    UNKNOWN = "DELIVERY_UNKNOWN"


class Owner(str, Enum):
    EMERGENCY = "EMERGENCY"     # failsafe / emergency landing (land_if_open_ground, forced_land)
    FAILSAFE = "FAILSAFE"       # failsafe hold or return request
    SEPARATION_GUARD = "SEPARATION_GUARD"
    SCHEDULER = "SCHEDULER"     # staggered recovery (hold while queued, guarded return when released)
    CLIMB = "CLIMB"             # takeoff and climb interruption
    MISSION = "MISSION"         # short-hop legs


# A True result from these is the vehicle's own report (HEARTBEAT mode, disarm, altitude, landed+disarmed).
CONFIRMED_BY_VEHICLE = frozenset({"land", "land_if_open_ground", "forced_land", "takeoff", "return_to_spawn"})
# SET_POSITION_TARGET_LOCAL_NED has no MAVLink acknowledgement: at best SENT.
NO_ACK_PROTOCOL = frozenset({"hold", "goto_location"})
# Starts a background procedure and returns at once.
PROCEDURE_START = frozenset({"return_to_launch"})
# Mode-change commands need a live HEARTBEAT (their confirmation arrives in it), not a fresh position.
HEARTBEAT_ONLY = frozenset({"land", "forced_land"})


def classify(op: str, result: bool, link_fresh_after: bool, raised: bool) -> Delivery:
    """Delivery status of one dispatched command. Never better than the evidence."""
    if raised:
        return Delivery.UNKNOWN
    if op in PROCEDURE_START:
        return Delivery.REQUESTED if result else (Delivery.FAILED if link_fresh_after else Delivery.UNKNOWN)
    if result and op in CONFIRMED_BY_VEHICLE:
        return Delivery.ACKNOWLEDGED
    if not link_fresh_after:
        return Delivery.UNKNOWN
    if result:
        return Delivery.SENT
    return Delivery.FAILED


@dataclass
class CommandRecord:
    uav: str
    op: str
    owner: str
    status: str
    detail: str = ""
    epoch_s: float = field(default_factory=lambda: round(time.time(), 3))

    def as_dict(self) -> Dict[str, Any]:
        return {"uav": self.uav, "op": self.op, "owner": self.owner, "status": self.status, "detail": self.detail,
                "epoch_s": self.epoch_s}


class CommandLedger:
    """Every dispatch decision, and which owner controls each vehicle."""

    def __init__(self) -> None:
        self.records: List[CommandRecord] = []
        self.owners: Dict[str, Owner] = {}

    def owner_allows(self, uav: str, owner: Owner) -> Tuple[bool, str]:
        current = self.owners.get(uav)
        if current == Owner.EMERGENCY and owner != Owner.EMERGENCY:
            return False, f"ownership: {uav} is under EMERGENCY landing control; {owner.value} may not command it"
        return True, ""

    def claim(self, uav: str, owner: Owner) -> None:
        if self.owners.get(uav) != Owner.EMERGENCY:
            self.owners[uav] = owner

    def record(self, uav: str, op: str, owner: Owner, status: Delivery, detail: str = "") -> CommandRecord:
        rec = CommandRecord(uav, op, owner.value, status.value, detail)
        self.records.append(rec)
        return rec

    def last(self, uav: str, op: Optional[str] = None) -> Optional[CommandRecord]:
        for rec in reversed(self.records):
            if rec.uav == uav and (op is None or rec.op == op):
                return rec
        return None

    def for_vehicle(self, uav: str) -> List[CommandRecord]:
        return [r for r in self.records if r.uav == uav]

    def as_list(self) -> List[Dict[str, Any]]:
        return [r.as_dict() for r in self.records]
