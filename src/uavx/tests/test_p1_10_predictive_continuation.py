from uavx.flight.fleet_search_plan import validate_routes, validate_interrupted_returns


def test_search_prediction_warns_and_continues(caplog):
    routes = {"a": [(0, 0), (10, 10)], "b": [(0, 10), (10, 0)]}
    assert validate_routes(routes, 1, 0)
    assert validate_interrupted_returns(routes, 1, 0)
    assert "clearance 0.00 m" in caplog.text
