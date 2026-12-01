"""Adapter for the existing sweep planner; the orchestrator retains its current flight path."""
from .base import SearchProposal, SearchRequest, StrategyPlugin


class LawnmowerStrategy(StrategyPlugin):
    def select_search_waypoints(self, request: SearchRequest) -> SearchProposal:
        plans, problems = request.sweep.plan(request.fleet, request.altitude_of, request.manifest_roi,
                                             request.geofence, request.lane_last_seen)
        return SearchProposal(plans, tuple(problems))
