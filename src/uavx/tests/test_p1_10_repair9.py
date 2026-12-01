"""Regression checks for Stage B pre-arm and endurance accounting."""
import asyncio

from uavx.tests.test_p1_10_fanout_planning import make_plan


def test_route_exception_warns_before_takeoff(tmp_path, monkeypatch, caplog):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    def refuse(*args, **kwargs):
        raise ValueError('no route')
    monkeypatch.setattr(orch, '_plan_fleet_frame_routes', refuse)
    failures = orch._run_fleet_preflight()
    assert not failures
    assert 'FANOUT_ROUTE_PLAN_UNAVAILABLE_WARNING' in caplog.text
    assert orch.fleet_frame_routes is None


def test_ten_aircraft_queue_is_charged(tmp_path):
    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    orch._run_fleet_preflight()
    budgets = orch.safety_timeline['departure_budget']
    waits = sorted(v['recovery_queue_s'] for v in budgets.values())
    assert min(waits) > 0
    assert all(v['recovery_queue_s'] > 0 for v in budgets.values())


def test_summary_uses_safety_timeline_battery_events(tmp_path):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    summary = orch.metrics_logger.generate_summary(
        orch.planner, orch.relay_manager, orch.reconfig, orch.safety,
        battery_safety_events=[{'kind': 'BATTERY_CRITICAL_BATTERY'},
                               {'kind': 'BATTERY_CRITICAL_BATTERY'},
                               {'kind': 'BATTERY_RTH_REQUESTED'}])
    assert summary.battery_critical_events == 2


