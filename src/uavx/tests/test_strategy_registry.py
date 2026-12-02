from dataclasses import asdict

import pytest

from uavx.config import load_mission_config
from uavx.flight.search_sweep import SearchSweep
from uavx.strategy import (LawnmowerStrategy, Proposal, ProposalRequest, SearchRequest,
                           StrategyPlugin, StrategyRegistry, get_strategy, list_strategies,
                           register_strategy)
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_registry():
    r = StrategyRegistry()
    r.register_strategy('custom', LawnmowerStrategy)
    assert isinstance(r.get_strategy('custom'), LawnmowerStrategy)
    assert r.list_strategies() == ('custom', 'l_chain', 'lawnmower')
    with pytest.raises(ValueError, match='unknown strategy'):
        r.get_strategy('missing')
    assert 'lawnmower' in list_strategies()


def test_lawnmower_adapts_existing_sweep():
    cfg = load_mission_config('config/p1_10_ten_uav_1km.yaml')
    sweep = SearchSweep()
    request = SearchRequest(sweep, [], {}, None, cfg.safety.geofence)
    proposal = get_strategy(cfg.strategy.name).select_search_waypoints(request)
    plans, problems = sweep.plan([], {}, None, cfg.safety.geofence)
    assert proposal.plans == plans and list(proposal.problems) == problems
    assert asdict(proposal) == {'plans': {}, 'problems': ('no vehicle to search with',)}
    assert get_strategy('lawnmower').allocate_tasks(ProposalRequest()) == Proposal()


def test_custom_strategy_selected_by_orchestrator():
    class Dummy(StrategyPlugin):
        def propose_relay_roles(self, request):
            return Proposal((('vehicle', 'relay'),))
    register_strategy('test_dummy_strategy', Dummy)
    cfg = load_mission_config('config/default_mission.yaml')
    cfg.strategy.name = 'test_dummy_strategy'
    orchestrator = SwarmOrchestrator(cfg)
    assert isinstance(orchestrator.strategy, Dummy)
    assert asdict(orchestrator.strategy.propose_relay_roles(ProposalRequest())) == {'items': (('vehicle', 'relay'),)}
