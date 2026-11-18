"""
Phase 2F-1c-E: recovery supervisor building blocks. Pure logic plus one atomic file write; no MAVLink, no commands.

* assess_final_state(): is ONE vehicle provably landed and disarmed? Fresh, finite, consistent evidence only.
  Stale, missing, non-finite or contradictory state is never counted as landed.
* RecoveryWatch: detects that the in-process recovery loop raised or stopped making progress. It is a detector
  inside the mission process; it cannot do anything once that process is gone.
* LivenessRecord / classify_liveness(): the mission writes a small JSON record every second. A SEPARATE, read-only
  reader (scripts/check_mission_liveness.py) can then tell an operator that the mission process stopped updating
  it, i.e. that the vehicles may be hovering with nobody supervising them. It has NO command authority.
"""

from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Mapping, Optional

LINK_FRESH_WALL_S = 5.0          # same rule as the command gate (swarm_orchestrator.LINK_FRESH_WALL_S)
AIRBORNE_ALT_M = 0.5
LIVENESS_SCHEMA = 1


class FinalStatus(str, Enum):
    CONFIRMED_LANDED_DISARMED = "CONFIRMED_LANDED_DISARMED"
    ARMED_OR_AIRBORNE = "ARMED_OR_AIRBORNE"
    STALE_UNCONFIRMED = "STALE_UNCONFIRMED"           # last report says down, but it is too old to be evidence
    CONTRADICTORY = "CONTRADICTORY"                   # e.g. disarmed but airborne, non-finite altitude
    MISSING = "MISSING"                               # no backend / no state at all


@dataclass(frozen=True)
class FinalAssessment:
    status: FinalStatus
    detail: str = ""

    @property
    def confirmed(self) -> bool:
        return self.status == FinalStatus.CONFIRMED_LANDED_DISARMED


def _finite(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def assess_final_state(state: Any, ages: Optional[Mapping[str, Optional[float]]], fresh_s: float = LINK_FRESH_WALL_S
                       ) -> FinalAssessment:
    """
    `ages` = message ages for 'heartbeat' and 'position' (None: this backend has no age evidence, a test stand-in).
    Armed or airborne is reported first: that is never a success, whatever the age of the data.
    """
    if state is None:
        return FinalAssessment(FinalStatus.MISSING, "no vehicle state")
    alt = getattr(state, "relative_altitude_m", None)
    armed = getattr(state, "armed", None)
    if not _finite(alt):
        return FinalAssessment(FinalStatus.CONTRADICTORY, f"altitude {alt!r} is not a finite number")
    if not isinstance(armed, bool):
        return FinalAssessment(FinalStatus.CONTRADICTORY, f"armed state {armed!r} unknown")
    if armed or alt > AIRBORNE_ALT_M:
        if not armed and alt > AIRBORNE_ALT_M:
            return FinalAssessment(FinalStatus.CONTRADICTORY, f"disarmed but {alt:.1f} m above ground")
        return FinalAssessment(FinalStatus.ARMED_OR_AIRBORNE, f"armed={armed}, alt={alt:.1f} m")
    if ages is not None:
        for kind in ("heartbeat", "position"):
            age = ages.get(kind)
            if age is None or not _finite(age) or age > fresh_s:
                return FinalAssessment(FinalStatus.STALE_UNCONFIRMED,
                                       f"last report says landed+disarmed, but {kind} age is {age}")
    return FinalAssessment(FinalStatus.CONFIRMED_LANDED_DISARMED, "")


class WatchStatus(str, Enum):
    NOT_STARTED = "NOT_STARTED"
    RUNNING = "RUNNING"
    COMPLETED = "COMPLETED"
    FAULT = "FAULT"          # the recovery loop raised
    STALLED = "STALLED"      # no progress for stall_wall_s; the loop was cancelled so confirmation can still run


@dataclass
class RecoveryWatch:
    """Progress stamps from the recovery loop; one verdict at the end. Clock injectable for tests."""
    stall_wall_s: float = 120.0
    clock: Any = time.monotonic
    status: WatchStatus = WatchStatus.NOT_STARTED
    detail: str = ""
    last_progress: Optional[float] = None
    last_step: str = ""
    steps: int = 0

    def start(self) -> None:
        self.status, self.last_progress, self.last_step = WatchStatus.RUNNING, self.clock(), "start"

    def progress(self, step: str) -> None:
        self.last_progress, self.last_step = self.clock(), step
        self.steps += 1

    def stalled_for(self) -> float:
        return 0.0 if self.last_progress is None else self.clock() - self.last_progress

    def is_stalled(self) -> bool:
        return self.status == WatchStatus.RUNNING and self.stalled_for() >= self.stall_wall_s

    def finish(self, status: WatchStatus, detail: str = "") -> None:
        if self.status in (WatchStatus.FAULT, WatchStatus.STALLED):
            return                                           # the first abnormal verdict stands
        self.status, self.detail = status, detail

    @property
    def healthy(self) -> bool:
        return self.status in (WatchStatus.NOT_STARTED, WatchStatus.COMPLETED)

    def as_dict(self) -> Dict[str, Any]:
        return {"status": self.status.value, "detail": self.detail, "last_step": self.last_step,
                "steps": self.steps, "stall_wall_s": self.stall_wall_s}


# ----------------------------------------------------------------------------------------------- liveness record

class Liveness(str, Enum):
    ALIVE = "ALIVE"                    # updated recently by a running mission
    FINISHED = "FINISHED"              # the mission wrote its final record (see its recovery_status)
    STALE = "STALE"                    # not updated for longer than allowed: the mission may be dead or frozen
    MISSING = "MISSING"
    CORRUPT = "CORRUPT"


def write_liveness(path: str, record: Mapping[str, Any]) -> bool:
    """Atomic replace (write temp, fsync, rename). Never raises: evidence must not break a flight."""
    tmp = f"{path}.tmp"
    try:
        with open(tmp, "w") as fh:
            json.dump(dict(record, schema=LIVENESS_SCHEMA), fh, sort_keys=True, default=str)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
        return True
    except (OSError, TypeError, ValueError):
        return False


@dataclass
class LivenessVerdict:
    state: Liveness
    age_s: Optional[float] = None
    detail: str = ""
    record: Dict[str, Any] = field(default_factory=dict)
    airborne: List[str] = field(default_factory=list)


def classify_liveness(path: str, now_epoch: Optional[float] = None, stale_after_s: float = 10.0) -> LivenessVerdict:
    """Read-only. A FINISHED record still lists the vehicles it last saw airborne; ALIVE is not a safety verdict."""
    now = time.time() if now_epoch is None else now_epoch
    try:
        with open(path) as fh:
            rec = json.load(fh)
    except FileNotFoundError:
        return LivenessVerdict(Liveness.MISSING, detail=f"{path} not found")
    except (OSError, ValueError) as exc:
        return LivenessVerdict(Liveness.CORRUPT, detail=repr(exc))
    if not isinstance(rec, dict) or not _finite(rec.get("epoch_s")):
        return LivenessVerdict(Liveness.CORRUPT, detail="no finite epoch_s", record=rec if isinstance(rec, dict) else {})
    age = now - float(rec["epoch_s"])
    vehicles = rec.get("vehicles") if isinstance(rec.get("vehicles"), dict) else {}
    airborne = sorted(u for u, v in vehicles.items()
                      if isinstance(v, dict) and (v.get("armed") is not False or not _finite(v.get("alt_m"))
                                                  or v.get("alt_m") > AIRBORNE_ALT_M))
    if rec.get("final"):
        return LivenessVerdict(Liveness.FINISHED, age, f"final record, recovery {rec.get('recovery_status')}", rec,
                               airborne)
    if age < -1.0:
        return LivenessVerdict(Liveness.CORRUPT, age, "record is from the future (clock problem)", rec, airborne)
    if age > stale_after_s:
        return LivenessVerdict(Liveness.STALE, age, f"not updated for {age:.1f} s (> {stale_after_s:.0f} s)", rec,
                               airborne)
    return LivenessVerdict(Liveness.ALIVE, age, "", rec, airborne)
