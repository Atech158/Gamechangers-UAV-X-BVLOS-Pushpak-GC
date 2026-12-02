"""Offline safety decisions for the unfinished L-chain flight executor.

This module deliberately does not issue flight commands.  Mission execution stays
refused until the launch, recovery, and live supervision integration is complete.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from uavx.strategy.l_chain import ordered_rotation_decision, recovery_deadline


@dataclass(frozen=True)
class RotationChoice:
    index: int | None
    reason: str
    worst_margin_s: float
    individual_margins_s: tuple[float, ...]


def select_rotation(airtimes_s: Sequence[float], recovery_s: Sequence[float], *,
                    cycle_s: float, endurance_s: float, reserve_fraction: float,
                    critical_fraction: float, inflation: float = 1.35,
                    next_index: int = 0, in_transit: bool = False) -> RotationChoice:
    """Apply individual deadline overrides before the preferred ordered queue.

    During a handover a second release is not authorized by this decision; a
    non-positive individual margin is surfaced for the safety supervisor.
    """
    decision = ordered_rotation_decision(airtimes_s, recovery_s, cycle_s, endurance_s,
                                         reserve_fraction, critical_fraction,
                                         inflation=inflation, next_index=next_index,
                                         in_transit=in_transit)
    margins = tuple(recovery_deadline(endurance_s, estimate, reserve_fraction,
                                      critical_fraction, inflation) - age
                    for age, estimate in zip(airtimes_s, recovery_s))
    due = [(margin, i) for i, margin in enumerate(margins) if margin <= 0]
    if due:
        _, index = min(due)
        return RotationChoice(index, 'individual_deadline', decision.remaining_s, margins)
    if in_transit:
        return RotationChoice(None, 'handover_in_progress', decision.remaining_s, margins)
    if decision.action in ('rotate', 'recover'):
        return RotationChoice(next_index, 'ordered', decision.remaining_s, margins)
    return RotationChoice(None, decision.action, decision.remaining_s, margins)


def measured_separation_holds(positions: Sequence[tuple[float, float, float]],
                              minimum_m: float) -> tuple[set[int], float]:
    """Identify every aircraft in a measured 3-D separation violation."""
    if not math.isfinite(minimum_m) or minimum_m < 20:
        raise ValueError('invalid minimum separation')
    if any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in positions):
        raise ValueError('invalid measured position')
    hold: set[int] = set()
    closest = math.inf
    for i, a in enumerate(positions):
        for j in range(i + 1, len(positions)):
            distance = math.dist(a, positions[j])
            closest = min(closest, distance)
            if distance < minimum_m:
                hold.update((i, j))
    return hold, closest


def root_can_reach_extent(root: tuple[float, float, float],
                          extent: tuple[float, float, float, float],
                          altitude_m: float, range_m: float) -> bool:
    """Whether any point at altitude in a rectangular extent is in root range."""
    xmin, xmax, ymin, ymax = extent
    if (not all(math.isfinite(x) for x in (*root, *extent, altitude_m, range_m))
            or xmin > xmax or ymin > ymax or range_m <= 0):
        raise ValueError('invalid root, extent, altitude or range')
    x = min(max(root[0], xmin), xmax)
    y = min(max(root[1], ymin), ymax)
    return math.dist(root, (x, y, altitude_m)) <= range_m
