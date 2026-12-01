"""Strategy registration and proposal-only extension points."""
from .base import Proposal, ProposalRequest, SearchProposal, SearchRequest, StrategyPlugin
from .lawnmower import LawnmowerStrategy
from .registry import StrategyRegistry, get_strategy, list_strategies, register_strategy


__all__ = ["Proposal", "ProposalRequest", "SearchProposal", "SearchRequest", "StrategyPlugin",
           "LawnmowerStrategy", "StrategyRegistry", "get_strategy", "list_strategies", "register_strategy"]
