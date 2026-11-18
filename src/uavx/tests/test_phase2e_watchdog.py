"""Phase 2E: wall-clock watchdog and simulation-time handling. Mocked, with scripted clocks and no simulator."""

import asyncio
import math

import pytest

from uavx.tests.test_phase2d_compliance import SimBackend, VALIDATION_CONFIG, orch_mod, sim_backend, test_manifest  # noqa: F401
from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.timebase import (
    DEFAULT_FLOOR_RTF, LEGACY_WALL_WATCHDOG_S, MissionClock, SimProgressMonitor, WALL_BUDGET_MARGIN_S,
    projected_wall_remaining_s, resolve_wall_budget,
)

THIRTY_MIN = 1800.0


def test_sim_mission_budget_comes_from_its_length_not_a_fixed_twenty_minutes():
    budget = resolve_wall_budget(THIRTY_MIN, None, uses_sim_time=True)
    assert budget.source == "FROM_SIM_DURATION"
    assert budget.seconds == pytest.approx(THIRTY_MIN / DEFAULT_FLOOR_RTF + WALL_BUDGET_MARGIN_S)


@pytest.mark.parametrize("rtf", [0.06, 0.15, 0.3, 1.0, 4.0])
def test_thirty_minute_scenario_fits_the_budget_at_every_supported_rtf(rtf):
    assert THIRTY_MIN / rtf < resolve_wall_budget(THIRTY_MIN, None, uses_sim_time=True).seconds


def test_old_fixed_watchdog_would_have_stopped_a_thirty_minute_run_at_three_simulated_minutes():
    assert LEGACY_WALL_WATCHDOG_S * 0.15 == pytest.approx(180.0)     # the defect this phase fixes


def test_wall_time_modes_keep_the_original_twenty_minutes():
    budget = resolve_wall_budget(2700.0, None, uses_sim_time=False)
    assert (budget.seconds, budget.source) == (1200.0, "LEGACY_DEFAULT")


def test_explicit_timeout_wins_and_zero_disables():
    assert resolve_wall_budget(THIRTY_MIN, 500.0, True).seconds == 500.0
    assert resolve_wall_budget(THIRTY_MIN, 500.0, True).source == "EXPLICIT"
    off = resolve_wall_budget(THIRTY_MIN, 0.0, True)
    assert off.source == "DISABLED" and not off.enabled and math.isinf(off.seconds)


def test_hard_cap_bounds_the_budget_for_a_paid_machine():
    assert resolve_wall_budget(THIRTY_MIN, None, True, hard_cap_wall_s=7200.0).seconds == 7200.0


class Scripted:
    """A wall clock and simulation source advanced by hand."""

    def __init__(self):
        self.wall = 0.0
        self.sim = 0.0
        self.source_alive = True

    def clock(self, stall_after=10.0):
        return MissionClock(sim_source=lambda: self.sim if self.source_alive else None, wall_source=lambda: self.wall,
                            stall_after_wall_s=stall_after)

    def run(self, clock, monitor, wall_seconds, rtf, step=1.0):
        state = None
        for _ in range(int(wall_seconds / step)):
            self.wall += step
            self.sim += rtf * step
            clock.update()
            state = monitor.update(self.wall, clock.sim_elapsed_s, clock.stalled_for_wall_s)
        return state


@pytest.mark.parametrize("rtf", [0.06, 0.15, 0.3, 1.0])
def test_slow_but_advancing_simulation_is_never_a_hang(rtf):
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor()
    clock.start()
    assert s.run(clock, monitor, 1800.0, rtf) == "RUNNING"
    assert clock.stall_events == 0 and monitor.pause_episodes == 0
    assert clock.sim_elapsed_s == pytest.approx(1800.0 * rtf, abs=rtf * 2)


def test_coarse_simulation_clock_at_low_rtf_is_not_a_stall():
    """At RTF 0.06 a 0.25 s telemetry step arrives about every 4 wall seconds, well inside the stall threshold."""
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor()
    clock.start()
    for _ in range(100):
        s.wall += 4.1
        s.sim += 0.25
        clock.update()
        assert monitor.update(s.wall, clock.sim_elapsed_s, clock.stalled_for_wall_s) == "RUNNING"
    assert clock.stall_events == 0


def test_rtf_below_the_floor_warns_but_never_hangs():
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor(floor_rtf=0.05, crawl_window_wall_s=300.0)
    clock.start()
    assert s.run(clock, monitor, 301.0, 0.02) == "CRAWLING"
    assert monitor.crawl_windows == 1
    assert s.run(clock, monitor, 301.0, 0.2) == "RUNNING"       # recovers when the rate does


def test_pause_then_resume_keeps_mission_time_and_counts_one_episode():
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor(hang_after_wall_s=120.0)
    clock.start()
    s.run(clock, monitor, 100.0, 0.15)
    before = clock.sim_elapsed_s
    assert s.run(clock, monitor, 60.0, 0.0) == "STALLED"       # paused for a minute: reported, not a hang
    assert clock.sim_elapsed_s == pytest.approx(before)        # mission time does not count a pause
    assert monitor.pause_episodes == 1
    assert s.run(clock, monitor, 100.0, 0.15) == "RUNNING"
    assert clock.sim_elapsed_s == pytest.approx(before + 15.0, abs=0.2)
    assert monitor.pause_episodes == 1


def test_a_pause_does_not_count_as_a_crawl():
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor(crawl_window_wall_s=300.0, hang_after_wall_s=10000.0)
    clock.start()
    s.run(clock, monitor, 200.0, 0.15)
    s.run(clock, monitor, 200.0, 0.0)
    assert s.run(clock, monitor, 299.0, 0.15) == "RUNNING"
    assert monitor.crawl_windows == 0


def test_genuine_hang_is_detected_on_wall_time():
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor(hang_after_wall_s=120.0)
    clock.start()
    s.run(clock, monitor, 50.0, 0.15)
    assert s.run(clock, monitor, 121.0, 0.0) == "HUNG"


def test_loss_of_the_clock_source_is_treated_as_a_stall():
    s = Scripted()
    clock, monitor = s.clock(), SimProgressMonitor(hang_after_wall_s=120.0)
    clock.start()
    s.run(clock, monitor, 50.0, 0.15)
    s.source_alive = False
    assert s.run(clock, monitor, 121.0, 0.15) == "HUNG"


def test_projection_is_an_estimate_only_and_handles_unknown_rtf():
    assert projected_wall_remaining_s(150.0, 0.15) == pytest.approx(1000.0)
    assert projected_wall_remaining_s(150.0, None) is None
    assert projected_wall_remaining_s(150.0, 0.0) is None
    assert projected_wall_remaining_s(-5.0, 0.15) == 0.0


def run_mission(tmp_path, max_duration=120.0, explicit=None, ctor_explicit=None, stall_abort=120.0, floor=None):
    cfg = load_mission_config(VALIDATION_CONFIG)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.flight_backend.sim_stall_abort_wall_s = stall_abort
    if floor is not None:
        cfg.flight_backend.wall_watchdog_floor_rtf = floor
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             flight_backend="ardupilot", uavsim_manifest=test_manifest(), uavsim_vehicle="v",
                             wall_clock_timeout_s=ctor_explicit)
    return orch, asyncio.run(orch.run(max_duration_s=max_duration, wall_clock_timeout_s=explicit))


def test_orchestrator_default_on_simulation_time_uses_the_derived_budget(tmp_path, sim_backend):
    orch, summary = run_mission(tmp_path, max_duration=120.0)
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    assert summary.wall_watchdog_source == "FROM_SIM_DURATION"
    assert summary.wall_watchdog_budget_s == pytest.approx(120.0 / DEFAULT_FLOOR_RTF + WALL_BUDGET_MARGIN_S)


def test_orchestrator_constructor_timeout_still_counts_as_explicit(tmp_path, sim_backend):
    sim_backend.sim_rate = 0.5
    orch, summary = run_mission(tmp_path, ctor_explicit=1.0)
    assert summary.termination_reason == "WALL_CLOCK_WATCHDOG_EXPIRED"
    assert summary.wall_watchdog_source == "EXPLICIT"


def test_orchestrator_rides_through_a_pause_shorter_than_the_abort(tmp_path, sim_backend):
    state = {"frozen_at": None}

    def pause(backend, sim):
        import time
        if sim > 2.0 and state["frozen_at"] is None:
            state["frozen_at"] = time.monotonic()
            backend.frozen_sim = backend.sim_time_s
        elif state["frozen_at"] is not None and backend.frozen_sim is not None \
                and time.monotonic() - state["frozen_at"] > 1.2:
            backend.frozen_sim = None
    sim_backend.script = pause
    # A stall is flagged at min(10 s, abort), so an abort of 2 s flags it almost at once and allows the 1.2 s pause.
    orch, summary = run_mission(tmp_path, stall_abort=2.0)
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    assert state["frozen_at"] is not None


def test_stalled_simulation_still_ends_the_mission_with_the_derived_budget(tmp_path, sim_backend):
    def pause(backend, sim):
        if sim > 2.0 and backend.frozen_sim is None:
            backend.frozen_sim = backend.sim_time_s
    sim_backend.script = pause
    orch, summary = run_mission(tmp_path, stall_abort=1.0)
    assert summary.termination_reason == "SIM_CLOCK_STALLED"
    assert summary.wall_watchdog_source == "FROM_SIM_DURATION"       # the hang was not left to a very long wall budget


def test_mission_deadline_is_simulated_time_regardless_of_the_wall_budget(tmp_path, sim_backend):
    sim_backend.sim_rate = 2.0
    orch, summary = run_mission(tmp_path, max_duration=3.0)
    assert summary.termination_reason == "MISSION_DURATION_CEILING_REACHED"
    assert summary.mission_elapsed_time_s == pytest.approx(3.0, abs=0.6)


def test_wall_time_mode_keeps_the_legacy_watchdog_value():
    cfg = load_mission_config(VALIDATION_CONFIG)
    cfg.logging.output_dir = "/tmp"
    budget = resolve_wall_budget(cfg.mission.allotted_time_s, None, uses_sim_time=False)
    assert budget.seconds == LEGACY_WALL_WATCHDOG_S


# ---------------------------------------------------------------- found live in session S3: a hover read as a stall
def nav_inputs(sim_s, distance):
    from uavx.safety.failsafe_policy import FailsafeInputs
    return FailsafeInputs(wall_s=sim_s / 0.15, sim_s=sim_s, airborne=True, armed=True, mode="GUIDED", link_age_wall_s=0.1, gps_fix=6,
                          gps_age_wall_s=0.1, battery_pct=90.0, battery_age_wall_s=0.1, rts_active=False,
                          distance_to_target_m=distance, heartbeat_age_wall_s=0.1, position_valid=True)


def nav_events(distances, step=1.0):
    from uavx.safety.failsafe_policy import FailsafeEvent, FailsafeSupervisor
    supervisor = FailsafeSupervisor()
    fired = False
    for i, distance in enumerate(distances):
        fired = fired or FailsafeEvent.NAV_STALLED in supervisor.evaluate(nav_inputs(float(i) * step, distance)).events
    return fired


def test_long_hover_on_station_is_not_a_navigation_stall():
    assert not nav_events([40.0, 20.0, 5.0] + [0.2] * 300)


def test_stuck_short_of_the_target_is_still_a_stall():
    assert nav_events([40.0, 20.0] + [15.0] * 70)


def test_drifting_off_station_and_stuck_is_still_a_stall():
    assert nav_events([0.2] * 30 + [15.0] * 70)
