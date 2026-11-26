"""Harness finding 3: the navigation-progress window restarts on a NEW leg; a real stall still trips."""
from uavx.safety.failsafe_policy import FailsafeEvent, FailsafeSupervisor
from uavx.tests.test_phase2d_fix_failsafe import inputs


def kinds(sup, i):
    return list(sup.evaluate(i).events)


def fly(sup, legs, speed=0.0):
    """legs: [(target_xy, start_dist, duration_s)], one tick per second; returns every event kind seen."""
    seen, t = [], 0.0
    for target, d0, dur in legs:
        for k in range(int(dur)):
            seen += kinds(sup, inputs(sim_s=t, wall_s=t, distance_to_target_m=max(d0 - speed * k, 0.0),
                                      target_xy=target))
            t += 1.0
    return seen


def test_arrival_then_new_far_leg_with_progress_does_not_stall():
    sup = FailsafeSupervisor(uav_id="u")
    # arrive at leg 1 (hover on station 30 s), then a 400 m leg flown at 5 m/s: progress, no stall
    seen = fly(sup, [((0.0, 0.0), 2.0, 30), ((400.0, 0.0), 400.0, 75)], speed=5.0)
    assert FailsafeEvent.NAV_STALLED not in seen


def test_real_stall_on_a_new_leg_still_trips():
    sup = FailsafeSupervisor(uav_id="u")
    seen = fly(sup, [((0.0, 0.0), 2.0, 30), ((400.0, 0.0), 400.0, 75)], speed=0.0)
    assert FailsafeEvent.NAV_STALLED in seen


def test_resending_the_same_target_does_not_restart_the_window():
    sup = FailsafeSupervisor(uav_id="u")
    seen, t = [], 0.0
    for k in range(75):   # stuck 200 m out while the target jitters by < nav_arrived_m every tick
        seen += kinds(sup, inputs(sim_s=t, wall_s=t, distance_to_target_m=200.0,
                                  target_xy=(400.0 + (k % 2) * 0.5, 0.0)))
        t += 1.0
    assert FailsafeEvent.NAV_STALLED in seen


def test_without_a_target_position_behaviour_is_unchanged():
    sup = FailsafeSupervisor(uav_id="u")
    seen = []
    for k in range(75):
        seen += kinds(sup, inputs(sim_s=float(k), wall_s=float(k), distance_to_target_m=200.0))
    assert FailsafeEvent.NAV_STALLED in seen
