"""Pluggable live separation guard interface."""
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class LiveUavState:
    id: str
    sysid: Optional[int]
    x: float
    y: float
    z: float
    velocity_ned: Tuple[float, float, float]  # north, east, down; position is east, north, up
    armed: bool
    airborne: bool
    finite: bool = True
    protected: bool = False


@dataclass(frozen=True)
class OverrideCommand:
    command: str  # HOLD or BACKOFF
    x: float
    y: float
    z: float
    reason: str


@dataclass(frozen=True)
class InterventionLog:
    time_s: float
    ids: Tuple[str, str]
    yielded: str
    distance_m: float
    closing_speed_mps: float
    command: str


class _NoOp:
    def __init__(self):
        self.log = []

    def evaluate(self, states, now_s):
        return {}


def get_guard(name):
    if name == 'none':
        return _NoOp()
    if name == 'brake_backoff':
        from .brake_backoff import BrakeBackoff
        return BrakeBackoff()
    raise ValueError(f'unknown separation guard: {name!r}')
