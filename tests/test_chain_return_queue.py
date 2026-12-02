import math

import pytest

from uavx.flight.chain_executor import return_queue_slack


def test_return_queue_uses_earliest_deadline_and_cumulative_durations():
    # Input order differs from deadline order: 100/20, 150/80, 180/10.
    assert return_queue_slack([180, 100, 150], [10, 20, 80]) == 50
    assert return_queue_slack([100, 150, 180], [20, 80, 10]) == 50


def test_return_queue_empty_and_mismatched():
    assert math.isinf(return_queue_slack([], []))
    with pytest.raises(ValueError):
        return_queue_slack([1], [])
