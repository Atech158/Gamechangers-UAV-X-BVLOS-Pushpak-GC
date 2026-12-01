"""Proposal-only strategy interfaces; execution and safety remain with the orchestrator.

Plugins must not send flight commands, change modes or parameters, or bypass safety gates.
The current flight path does not automatically execute any proposal.
"""
from abc import ABC
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from uavx.flight.search_sweep import LaneLastSeen, SearchSweep


@dataclass(frozen=True)
class SearchRequest:
    sweep: SearchSweep
    fleet: Sequence[Any]
    altitude_of: Mapping[str, float]
    manifest_roi: Optional[Mapping[str, Any]]
    geofence: Any
    lane_last_seen: Optional[LaneLastSeen] = None


@dataclass(frozen=True)
class SearchProposal:
    plans: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    problems: Sequence[str] = ()


@dataclass(frozen=True)
class ProposalRequest:
    """Snapshot of data relevant to tasking, verification, or relay selection."""
    data: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Proposal:
    items: tuple = ()


class StrategyPlugin(ABC):
    """Pure planning hooks. Results are suggestions, never flight commands."""

    def select_search_waypoints(self, request: SearchRequest) -> SearchProposal:
        return SearchProposal()

    def allocate_tasks(self, request: ProposalRequest) -> Proposal:
        return Proposal()

    def order_verification(self, request: ProposalRequest) -> Proposal:
        return Proposal()

    def propose_relay_roles(self, request: ProposalRequest) -> Proposal:
        return Proposal()
