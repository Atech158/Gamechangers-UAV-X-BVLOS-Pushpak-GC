"""Registry of strategy factories, independent of flight control."""
from typing import Callable, Dict

from .base import StrategyPlugin


class StrategyRegistry:
    def __init__(self) -> None:
        from .lawnmower import LawnmowerStrategy
        from .l_chain import LChainStrategy
        self._factories: Dict[str, Callable[..., StrategyPlugin]] = {"lawnmower": LawnmowerStrategy, "l_chain": LChainStrategy}

    def register_strategy(self, name: str, factory_or_class: Callable[..., StrategyPlugin]) -> None:
        if not isinstance(name, str) or not name.strip() or not callable(factory_or_class):
            raise ValueError("strategy needs a nonempty name and callable factory")
        if name in self._factories:
            raise ValueError(f"strategy already registered: {name}")
        self._factories[name] = factory_or_class

    def get_strategy(self, name: str, *args, **kwargs) -> StrategyPlugin:
        try:
            factory = self._factories[name]
        except KeyError:
            raise ValueError(f"unknown strategy: {name}") from None
        return factory(*args, **kwargs)

    def list_strategies(self) -> tuple[str, ...]:
        return tuple(sorted(self._factories))


registry = StrategyRegistry()
register_strategy = registry.register_strategy
get_strategy = registry.get_strategy
list_strategies = registry.list_strategies
