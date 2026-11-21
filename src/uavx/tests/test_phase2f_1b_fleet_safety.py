"""Phase 2F-1b: altitude layers, launch sequencing, staggered landing, fleet camera routing, preflight. Mocked only."""

import asyncio
from dataclasses import dataclass

import pytest

from uavx.flight.fleet_safety import (AltitudePlan, AltitudePlanError, FleetSafetyConfig, LandingScheduler,
                                      RecoveryState, VehicleIdentity, horizontal_release, paths_conflict, plan_launch)
from uavx.perception.camera_pipeline import RawCameraFrame
from uavx.perception.camera_router import FleetCameraRouter
from uavx.tests.test_phase2f_multi_uav import (FLEET_SIZES, FleetFakeBackend, by_id, cfg, fleet_fake,  # noqa: F401
                                               fleet_manifest, make_orch)

CFG = FleetSafetyConfig()


def ids(n, names=None, sysids=None, spacing=6.0):
    names = names or [f"ardupilot_iris_gimbal_{i}" for i in range(n)]
    sysids = sysids or list(range(1, n + 1))
    return [VehicleIdentity(nm, s, (-356.0, -15.0 + spacing * i), f"/{nm}/gimbal_cam/image_raw")
            for i, (nm, s) in enumerate(zip(names, sysids))]


# =============================================================================
# Task 1: altitude assignment
# =============================================================================

@pytest.mark.parametrize("n", FLEET_SIZES)
def test_layers_unique_spaced_and_within_ceiling(n):
    plan = AltitudePlan(CFG, ids(n), ceiling_m=100.0)
    alts = [plan.altitude(v.name) for v in ids(n)]
    assert alts == [20.0 + 5.0 * i for i in range(n)]
    assert len(set(alts)) == n and max(alts) <= CFG.max_layer_alt_m
    assert CFG.layer_spacing_m >= CFG.required_vertical_separation_m  # 5.0 >= 2*1.0 + 0.4 + 1.5 = 3.9


def test_nonstandard_names_and_arbitrary_subset_ranked_by_verified_sysid():
    fleet = ids(3, names=["zeta", "Alpha-7", "drone#3"], sysids=[6, 2, 4])
    plan = AltitudePlan(CFG, fleet, ceiling_m=100.0)
    assert plan.altitudes == {"Alpha-7": 20.0, "drone#3": 25.0, "zeta": 30.0}


def test_overrides_by_name_or_sysid_and_automatic_layers_flow_around_them():
    cfg = FleetSafetyConfig(altitude_overrides={"ardupilot_iris_gimbal_1": 20.0, "3": 40.0})
    plan = AltitudePlan(cfg, ids(4), ceiling_m=100.0)
    assert plan.altitudes == {"ardupilot_iris_gimbal_1": 20.0, "ardupilot_iris_gimbal_2": 40.0,
                              "ardupilot_iris_gimbal_0": 25.0, "ardupilot_iris_gimbal_3": 30.0}


@pytest.mark.parametrize("cfg_kwargs, message", [
    ({"altitude_overrides": {"1": 30.0, "2": 30.0}}, "closer than the required"),          # duplicate altitude
    ({"altitude_overrides": {"1": 30.0, "2": 32.0}}, "closer than the required"),          # conflicting spacing
    ({"altitude_overrides": {"ardupilot_iris_gimbal_9": 30.0}}, "not in the fleet"),       # incorrect UAV id
    ({"altitude_overrides": {"7": 30.0}}, "not in the fleet"),                             # unknown sysid
    ({"altitude_overrides": {"1": 30.0, "ardupilot_iris_gimbal_0": 35.0}}, "Conflicting overrides"),
    ({"altitude_overrides": {"1": 10.0}}, "outside"),                                      # below tree floor
    ({"layer_spacing_m": 3.0}, "below the required vertical separation"),
    ({"max_layer_alt_m": 30.0}, "outside"),                                                # 4 layers do not fit
    ({"altitude_overrides": {"1": float("nan")}}, "Non-finite|outside|closer"),
])
def test_invalid_altitude_configurations_rejected(cfg_kwargs, message):
    with pytest.raises(AltitudePlanError, match=message):
        AltitudePlan(FleetSafetyConfig(**cfg_kwargs), ids(4), ceiling_m=100.0)


def test_missing_altitude_and_unknown_settings_rejected():
    plan = AltitudePlan(CFG, ids(2), ceiling_m=100.0)
    with pytest.raises(AltitudePlanError, match="No altitude assigned"):
        plan.altitude("UAV_1")
    with pytest.raises(ValueError, match="Unknown fleet_safety setting"):
        FleetSafetyConfig.from_dict({"layer_spacing": 5})


def test_removal_before_takeoff_recomputes_but_never_moves_a_locked_vehicle():
    plan = AltitudePlan(CFG, ids(4), ceiling_m=100.0)
    assert plan.lock("ardupilot_iris_gimbal_2") == 30.0
    plan.remove_before_takeoff("ardupilot_iris_gimbal_0")
    assert plan.altitudes["ardupilot_iris_gimbal_2"] == 30.0                      # airborne: unchanged
    assert plan.altitudes == {"ardupilot_iris_gimbal_2": 30.0, "ardupilot_iris_gimbal_1": 20.0,
                              "ardupilot_iris_gimbal_3": 25.0}
    with pytest.raises(AltitudePlanError, match="airborne"):
        plan.remove_before_takeoff("ardupilot_iris_gimbal_2")


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_orchestrator_uses_plan_for_cruise_return_and_relay_altitudes(cfg, tmp_path, fleet_fake, n):
    orch = make_orch(cfg, tmp_path, n=n)
    expected = {f"ardupilot_iris_gimbal_{i}": 20.0 + 5.0 * i for i in range(n)}
    assert {u: orch._get_cruise_altitude(u) for u in expected} == expected
    assert {u: orch._get_data_mule_climb_altitude(u) for u in expected} == expected   # no +15 m into another layer
    assert asyncio.run(orch.initialize()) is True
    assert {u: d.return_alt_m for u, d in orch.drones.items()} == expected
    with pytest.raises(AltitudePlanError):
        orch._get_cruise_altitude("UAV_1")                                           # legacy names are not guessed


def test_invalid_override_rejected_before_any_connection(cfg, tmp_path, fleet_fake):
    cfg.flight_backend.fleet_safety = {"altitude_overrides": {"1": 25.0, "2": 25.0}}
    with pytest.raises(AltitudePlanError):
        make_orch(cfg, tmp_path, n=2)
    assert fleet_fake.instances == []


def test_partial_fleet_recomputes_layers_of_remaining_vehicles(cfg, tmp_path, fleet_fake):
    fleet_fake.connect_behaviour = {1: False}
    orch = make_orch(cfg, tmp_path, n=4, min_connected=3)
    assert asyncio.run(orch.initialize()) is True
    assert orch.altitude_plan.altitudes == {"ardupilot_iris_gimbal_1": 20.0, "ardupilot_iris_gimbal_2": 25.0,
                                            "ardupilot_iris_gimbal_3": 30.0}
    assert {u: d.return_alt_m for u, d in orch.drones.items()} == orch.altitude_plan.altitudes


def test_single_uav_altitude_behaviour_unchanged(cfg, tmp_path, fleet_fake):
    orch = make_orch(cfg, tmp_path, n=None)
    assert orch.altitude_plan is None and orch._get_cruise_altitude("ardupilot_iris_gimbal_0") == 20.0
    assert orch._get_data_mule_climb_altitude("ardupilot_iris_gimbal_0") == 35.0
    assert asyncio.run(orch.initialize()) is True
    assert orch.drones["ardupilot_iris_gimbal_0"].calls[0] == ("connect",)


# =============================================================================
# Task 2: launch sequencing
# =============================================================================

def test_launch_waves_6m_pads_one_wave_close_pads_sequenced_too_close_blocked():
    plan = AltitudePlan(CFG, ids(4), ceiling_m=100.0)
    assert plan_launch(ids(4), plan, CFG).waves == [[f"ardupilot_iris_gimbal_{i}" for i in range(4)]]
    close = ids(4, spacing=3.0)            # 3 m: above the 2.7 m hard floor, below the 4.2 m budget
    lp = plan_launch(close, AltitudePlan(CFG, close, 100.0), CFG)
    assert lp.ok and lp.waves == [["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_2"],
                                  ["ardupilot_iris_gimbal_1", "ardupilot_iris_gimbal_3"]]
    tight = ids(2, spacing=2.0)
    assert not plan_launch(tight, AltitudePlan(CFG, tight, 100.0), CFG).ok


def test_parked_deselected_vehicle_next_to_a_pad_blocks_launch():
    fleet = ids(2)
    parked = [VehicleIdentity("parked_9", 9, (-356.0, -14.0))]
    lp = plan_launch(fleet, AltitudePlan(CFG, fleet, 100.0), CFG, parked=parked)
    assert not lp.ok and "parked_9" in lp.problems[0]


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_each_vehicle_gets_only_its_own_takeoff_at_its_own_layer(cfg, tmp_path, fleet_fake, n):
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    assert orch.preflight_failures == [] and orch._termination_reason != "TAKEOFF_FAILED"
    for u_id, b in by_id(fleet_fake).items():
        takeoffs = [c for c in b.calls if c[0] == "takeoff"]
        assert takeoffs == [("takeoff", orch.altitude_plan.altitude(u_id))]
    assert set(orch.altitude_plan.locked) == set(orch.drones)


@pytest.mark.parametrize("mutate, expect", [
    (lambda o: setattr(o.drones["ardupilot_iris_gimbal_1"].state, "battery_percentage", 20.0), "battery"),
    (lambda o: setattr(o.drones["ardupilot_iris_gimbal_0"].state, "armed", True), "already armed"),
    (lambda o: setattr(o.config.fleet[1].home_position, "x", 0.0), "recovery destination"),
    (lambda o: setattr(o.drones["ardupilot_iris_gimbal_1"].iface, "_target_system", 1), "bound sysid"),
    (lambda o: setattr(o.config.safety.geofence, "max_x_m", -400.0), "outside the geofence"),
    (lambda o: setattr(o, "fleet_connection_verified", False), None),
])
def test_preflight_fails_closed_with_no_takeoff(cfg, tmp_path, fleet_fake, mutate, expect):
    orch = make_orch(cfg, tmp_path, n=2)
    assert asyncio.run(orch.initialize()) is True
    mutate(orch)
    asyncio.run(orch.takeoff_fleet())
    assert orch._termination_reason in ("FLEET_PREFLIGHT_FAILED", "FLEET_NOT_VERIFIED")
    if expect:
        assert any(expect in f for f in orch.preflight_failures), orch.preflight_failures
    assert all("takeoff" not in b.names() for b in fleet_fake.instances)


def test_preflight_requires_attributable_camera_topics_when_camera_enabled(cfg, tmp_path, fleet_fake):
    # 2G-1: the parser derives /<name>/gimbal_cam/image_raw when a manifest lists no camera sensor, so this test now uses
    # an explicit manifest topic that does NOT name its vehicle (before the 2G-1 fix it passed only through the bug).
    orch = make_orch(cfg, tmp_path, n=2, manifest=fleet_manifest(overrides={1: {"capabilities": {"sensors": [
        {"id": "camera", "ros": {"topic": "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"}}]}}}))
    orch.perception_config.camera_pipeline_enabled = True
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED"
    assert any("camera topic" in f for f in orch.preflight_failures)
    assert all("takeoff" not in b.names() for b in fleet_fake.instances)


class SlowClimb(FleetFakeBackend):
    async def takeoff(self, altitude_m=15.0):
        if int(self.vehicle.sysid) == 2:
            self.calls.append(("takeoff", altitude_m))
            await asyncio.sleep(5.0)
        return await super().takeoff(altitude_m)


def test_climb_timeout_lands_and_isolates_only_that_vehicle(cfg, tmp_path, fleet_fake, monkeypatch):
    import uavx.swarm_orchestrator as orch_mod
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", SlowClimb)
    cfg.flight_backend.fleet_safety = {"climb_timeout_wall_s": 0.3}
    orch = make_orch(cfg, tmp_path, n=4)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    assert orch.vehicle_outcomes == {"ardupilot_iris_gimbal_1": "CLIMB_TIMEOUT"}
    slow = by_id(fleet_fake)["ardupilot_iris_gimbal_1"]
    assert slow.names()[-1] == "land"
    others = [b for u, b in by_id(fleet_fake).items() if u != "ardupilot_iris_gimbal_1"]
    assert all("land" not in b.names() for b in others)          # no fallback command reaches another vehicle
    assert orch._termination_reason not in ("TAKEOFF_FAILED", "FLEET_PREFLIGHT_FAILED", "LAUNCH_SEPARATION_NOT_CONFIRMED")


class LowClimb(FleetFakeBackend):
    async def takeoff(self, altitude_m=15.0):
        ok = await super().takeoff(altitude_m)
        if int(self.vehicle.sysid) == 3:
            self.state.relative_altitude_m = 4.0                 # "succeeded" but never reached its layer
        return ok


def test_layer_not_reached_blocks_horizontal_release_then_isolates(cfg, tmp_path, fleet_fake, monkeypatch):
    import uavx.swarm_orchestrator as orch_mod
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", LowClimb)
    cfg.flight_backend.fleet_safety = {"climb_timeout_wall_s": 0.2}
    orch = make_orch(cfg, tmp_path, n=4)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    assert orch.vehicle_outcomes == {"ardupilot_iris_gimbal_2": "LAYER_NOT_REACHED"}
    assert by_id(fleet_fake)["ardupilot_iris_gimbal_2"].names()[-1] == "land"
    assert orch._termination_reason not in ("TAKEOFF_FAILED", "FLEET_PREFLIGHT_FAILED", "LAUNCH_SEPARATION_NOT_CONFIRMED")


def test_horizontal_release_rule():
    plan = AltitudePlan(CFG, ids(3), ceiling_m=100.0)
    at_layer = {"ardupilot_iris_gimbal_0": (20.3, True), "ardupilot_iris_gimbal_1": (24.0, True)}
    assert horizontal_release(at_layer, plan, CFG) == (True, [])
    climbing = dict(at_layer, ardupilot_iris_gimbal_2=(12.0, True))
    assert horizontal_release(climbing, plan, CFG) == (False, ["ardupilot_iris_gimbal_2"])
    failed_still_flying = dict(at_layer, ardupilot_iris_gimbal_2=(3.0, True))
    assert not horizontal_release(failed_still_flying, plan, CFG, retired=["ardupilot_iris_gimbal_2"])[0]
    failed_landed = dict(at_layer, ardupilot_iris_gimbal_2=(0.0, False))
    assert horizontal_release(failed_landed, plan, CFG, retired=["ardupilot_iris_gimbal_2"])[0]


@pytest.mark.parametrize("a, b, conflict", [
    (((0, 0), (100, 0), 20, 20), ((50, -50), (50, 50), 20, 20), True),    # crossing tracks, same layer
    (((0, 0), (100, 0), 20, 20), ((50, -50), (50, 50), 25, 25), False),   # crossing, one layer apart
    (((0, 0), (100, 0), 20, 20), ((0, 10), (100, 10), 20, 20), False),    # parallel, 10 m apart
    (((0, 0), (100, 0), 20, 20), ((0, 3), (100, 3), 20, 20), True),       # parallel, 3 m apart
    (((50, 0), (50, 0), 0, 30), ((0, 0), (100, 0), 25, 25), True),        # descent column under a transit
    (((50, 0), (50, 0), 0, 18), ((0, 0), (100, 0), 25, 25), False),       # column ends below the transit layer
])
def test_crossing_flight_paths(a, b, conflict):
    assert paths_conflict(a, b, CFG) is conflict


# =============================================================================
# Task 3: fleet camera routing
# =============================================================================

def frame(uav, seq, stamp, topic=None):
    return RawCameraFrame(uav, topic or f"/{uav}/gimbal_cam/image_raw", seq, stamp, 2, 2, "bgr8", 6, b"\0" * 12)


def router(n, wall=lambda: 0.0, **kw):
    return FleetCameraRouter({f"u{i}": f"/u{i}/gimbal_cam/image_raw" for i in range(n)}, wall=wall, **kw)


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_independent_frames_accepted_with_observation_ids(n):
    r = router(n)
    frames = [frame(f"u{i}", s, 10.0 + 0.1 * s + 0.01 * i) for s in range(1, 4) for i in range(n)]
    out = r.route(frames)
    assert len(out) == 3 * n
    assert {f.observation_id for f in out} == {f"u{i}:{s}" for i in range(n) for s in range(1, 4)}
    assert all(f.observation_id.split(":")[0] == f.uav_id for f in out)
    assert all(r.status(f"u{i}") == "OK" for i in range(n))


def test_swapped_bridge_identity_is_rejected_not_reattributed():
    r = router(2)
    out = r.route([frame("u0", 1, 10.0, topic="/u1/gimbal_cam/image_raw"),   # bridge for u1 labelled u0
                   frame("u1", 1, 10.0, topic="/u0/gimbal_cam/image_raw")])
    assert out == []
    assert r.health["u0"].rejected["TOPIC_MISMATCH"] == 1 and r.health["u1"].rejected["CLAIMED_BY_OTHER_ID"] == 1
    assert r.status("u0") == "IDENTITY_FAULT" or r.status("u0") == "WAITING"
    r.route([frame("u0", 2, 10.5)])
    assert r.status("u0") == "IDENTITY_FAULT"


def test_unknown_or_deselected_vehicle_frames_dropped():
    r = router(2)
    assert r.route([frame("u5", 1, 10.0), frame("u5", 2, 10.1, topic="/u0/gimbal_cam/image_raw")]) == []
    assert r.unknown_vehicle_frames == 2 and r.health["u0"].rejected["CLAIMED_BY_OTHER_ID"] == 1


def test_stale_delayed_replayed_and_untimestamped_frames():
    r = router(2, stale_after_sim_s=2.0)
    assert len(r.route([frame("u0", 1, 100.0), frame("u1", 1, 100.0)])) == 2
    assert r.route([frame("u1", 2, 97.0)]) == []                      # older than its own last frame
    assert r.route([frame("u1", 1, 100.5)]) == []                     # replayed sequence number
    assert r.route([frame("u0", 2, float("nan"))]) == []
    assert len(r.route([frame("u0", 3, 105.0)])) == 1
    assert r.route([frame("u1", 3, 101.0)]) == []                     # 4 s behind the fleet: stale
    h = r.health["u1"].rejected
    assert h == {"OUT_OF_ORDER": 1, "DUPLICATE_OR_REPLAYED": 1, "STALE": 1}
    assert r.health["u0"].rejected == {"NO_TIMESTAMP": 1}


def test_stream_loss_and_vehicle_disconnection():
    now = [0.0]
    r = router(3, wall=lambda: now[0], no_stream_after_wall_s=30.0)
    r.route([frame("u0", 1, 1.0), frame("u1", 1, 1.0)])
    now[0] = 31.0
    r.route([frame("u0", 2, 2.0)])
    assert (r.status("u0"), r.status("u1"), r.status("u2")) == ("OK", "STREAM_LOST", "NO_STREAM")
    r.isolate("u0")
    assert r.route([frame("u0", 3, 3.0)]) == [] and r.status("u0") == "ISOLATED"


def test_router_rejects_missing_or_shared_topics():
    with pytest.raises(ValueError, match="needs a camera topic"):
        FleetCameraRouter({"a": "/a/cam", "b": None})
    with pytest.raises(ValueError, match="share a camera topic"):
        FleetCameraRouter({"a": "/x/cam", "b": "/x/cam"})


def test_single_uav_has_no_router(cfg, tmp_path, fleet_fake):
    assert make_orch(cfg, tmp_path, n=None).camera_router is None


# =============================================================================
# Task 4: staggered landing
# =============================================================================

def airborne(fleet, plan, over=None):
    """Everyone holding at its layer over its own pad unless placed elsewhere."""
    pos = {v.name: (v.pad[0], v.pad[1], plan.altitude(v.name)) for v in fleet}
    pos.update(over or {})
    return pos


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_staggered_landing_one_at_a_time_lowest_layer_first(n):
    fleet = ids(n)
    plan = AltitudePlan(CFG, fleet, 100.0)
    s = LandingScheduler(fleet, plan, CFG)
    pos, order = airborne(fleet, plan), []
    while not s.done:
        u = s.next_release(pos)
        assert u is not None
        assert s.next_release(pos) is None          # no second simultaneous descent
        order.append(u)
        pos[u] = (pos[u][0], pos[u][1], 0.0)
        s.mark_landed(u, disarmed=True)
    assert order == [v.name for v in fleet]


def test_zone_released_only_when_landed_and_disarmed():
    fleet = ids(2)
    s = LandingScheduler(fleet, AltitudePlan(CFG, fleet, 100.0), CFG)
    u = s.next_release({})
    with pytest.raises(ValueError, match="disarming"):
        s.mark_landed(u, disarmed=False)
    assert s.recs[u].state == RecoveryState.RECOVERING and s.next_release({}) is None


def test_recovery_pad_conflict_waits_for_vehicle_in_descent_column():
    fleet = ids(2)
    plan = AltitudePlan(CFG, fleet, 100.0)
    s = LandingScheduler(fleet, plan, CFG)
    pad0 = fleet[0].pad
    pos = airborne(fleet, plan, {"ardupilot_iris_gimbal_1": (pad0[0] + 1.0, pad0[1], 15.0)})
    assert s.next_release(pos) == "ardupilot_iris_gimbal_1"  # 0 is blocked by 1 hovering low in its column
    pos["ardupilot_iris_gimbal_1"] = (fleet[1].pad[0], fleet[1].pad[1], 0.0)
    s.mark_landed("ardupilot_iris_gimbal_1", disarmed=True)
    assert s.next_release(pos) == "ardupilot_iris_gimbal_0"


@pytest.mark.parametrize("reason", ["RECOVERY_TIMEOUT", "RECOVERY_TELEMETRY_LOST", "RECOVERY_UNREACHABLE"])
def test_failure_during_recovery_locks_zone_and_queue_continues(reason):
    fleet = ids(4)
    plan = AltitudePlan(CFG, fleet, 100.0)
    s = LandingScheduler(fleet, plan, CFG)
    pos = airborne(fleet, plan)
    first = s.next_release(pos)
    s.mark_blocked(first, reason, position=(-356.0, -15.0))
    landed = []
    while not s.done:
        u = s.next_release(pos)
        assert u is not None, s.summary()           # no deadlock
        s.mark_landed(u, disarmed=True)
        landed.append(u)
    assert landed == [v.name for v in fleet[1:]] and s.recs[first].state == RecoveryState.BLOCKED


def test_blocked_zone_over_a_close_pad_is_reported_stuck_for_emergency():
    fleet = ids(2, spacing=3.0)
    plan = AltitudePlan(CFG, fleet, 100.0)
    s = LandingScheduler(fleet, plan, CFG)
    pos = airborne(fleet, plan)
    s.mark_blocked(s.next_release(pos), "RECOVERY_TELEMETRY_LOST")
    assert s.next_release(pos) is None and s.stuck(pos) == ["ardupilot_iris_gimbal_1"]
    s.declare_emergency("ardupilot_iris_gimbal_1", (0.0, 0.0), "PAD_BLOCKED")
    assert s.done


def test_emergency_is_separate_from_the_queue():
    fleet = ids(3)
    plan = AltitudePlan(CFG, fleet, 100.0)
    s = LandingScheduler(fleet, plan, CFG)
    pos = airborne(fleet, plan)
    s.declare_emergency("ardupilot_iris_gimbal_2", (-300.0, 50.0), "BATTERY_CRITICAL")
    assert s.next_release(pos) == "ardupilot_iris_gimbal_0"     # queue unaffected away from the emergency
    assert s.recs["ardupilot_iris_gimbal_2"].state == RecoveryState.EMERGENCY


class Recovering(FleetFakeBackend):
    active, peak, order = 0, 0, []
    stall_sysid = None

    async def return_to_spawn(self):
        Recovering.active += 1
        Recovering.peak = max(Recovering.peak, Recovering.active)
        Recovering.order.append(self.uav_id)
        try:
            if int(self.vehicle.sysid) == Recovering.stall_sysid:
                await asyncio.sleep(5.0)
            await asyncio.sleep(0.01)
            self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
            return True
        finally:
            Recovering.active -= 1

    async def land_if_open_ground(self):
        self.calls.append(("land_if_open_ground",))
        return True


@pytest.mark.parametrize("n", FLEET_SIZES)
@pytest.mark.parametrize("stall", [None, 2])
def test_orchestrator_staggered_recovery(cfg, tmp_path, fleet_fake, monkeypatch, n, stall):
    import uavx.swarm_orchestrator as orch_mod
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", Recovering)
    Recovering.active, Recovering.peak, Recovering.order, Recovering.stall_sysid = 0, 0, [], stall
    cfg.flight_backend.fleet_safety = {"recovery_timeout_wall_s": 0.3}
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    asyncio.run(orch._recover_fleet_staggered(list(orch.drones)))
    assert Recovering.peak == 1                                   # never two returns at once
    assert Recovering.order == [f"ardupilot_iris_gimbal_{i}" for i in range(n)]
    summary = orch.landing_scheduler.summary()
    for i in range(n):
        expected = "BLOCKED" if stall == i + 1 else "LANDED"
        assert summary[f"ardupilot_iris_gimbal_{i}"]["state"] == expected
