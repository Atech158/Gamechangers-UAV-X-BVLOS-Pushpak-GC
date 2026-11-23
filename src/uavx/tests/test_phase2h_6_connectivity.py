"""
Phase 2H-6: report-network connectivity monitor and relay recovery. Pure logic plus one mocked orchestrator mission.

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Ledger: reports/DEFERRED_TESTS.md DT-150..DT-154.

Hand-derived geometry, GCS (-365, 0, 1.5), range 100 m:
  relay R (-277, 0, 20): sqrt(88^2 + 18.5^2) = 89.9 m to the GCS -> in range.
  searcher S (-200, 0, 25): 166 m to the GCS (out), sqrt(77^2 + 5^2) = 77.2 m to R (in) -> connected via R.
"""
import asyncio

import pytest

from uavx.connectivity_monitor import ConnectivityConfig, ConnectivityMonitor, VehicleSample
from uavx.coordinates import gps_to_local_xy

GCS = (-365.0, 0.0, 1.5)
R_POS = (-277.0, 0.0, 20.0)
S_POS = (-200.0, 0.0, 25.0)


def cfg(**kw):
    return ConnectivityConfig.from_dict(kw, 100.0)


def relay(age=0.1, pos=R_POS, active=True):
    return VehicleSample(pos, age, "relay", active, station=R_POS)


def searcher(pos=S_POS, age=0.1, active=True):
    return VehicleSample(pos, age, "searcher", active)


# ---------------------------------------------------------------------------------------------- configuration (DT-150)
@pytest.mark.parametrize("bad", [{"nonsense": 1}, {"range_m": 50}, {"relay_replacement": "launch"},
                                 {"suspend_confirm_s": 0},
                                 {"suspend_confirm_s": "nan"}, {"stale_s": 0}, {"stale_s": 10, "lost_confirm_s": 5}, {"min_searchers": -1}])
def test_bad_connectivity_settings_are_refused(bad):
    with pytest.raises(ValueError):
        ConnectivityConfig.from_dict(bad, 100.0)


def test_range_comes_from_the_mission_and_recovery_is_off_by_default():
    c = cfg()
    assert c.range_m == 100.0 and c.relay_replacement == "none"


# ---------------------------------------------------------------------------------------------- link states (DT-151)
def test_searcher_out_of_gcs_range_is_connected_through_the_relay_only():
    m = ConnectivityMonitor(cfg(), GCS)
    m.update(0.0, {"r": relay(), "s": searcher()})
    assert m.tracks["s"].link == "CONNECTED" and m.tracks["r"].relay == "ON_STATION"
    m2 = ConnectivityMonitor(cfg(), GCS)
    m2.update(0.0, {"s": searcher()})
    assert m2.tracks["s"].link == "DISCONNECTED"


def test_transient_staleness_is_not_a_relay_failure_but_confirmed_loss_is():
    m = ConnectivityMonitor(cfg(), GCS)
    m.update(0.0, {"r": relay(), "s": searcher()})
    m.update(1.0, {"r": relay(age=6.0), "s": searcher()})               # stale: excluded from routing
    assert m.tracks["r"].link == "TELEMETRY_STALE" and m.tracks["r"].relay == "ON_STATION"   # verdict unchanged
    assert m.tracks["s"].link == "DISCONNECTED"                          # its only route depended on the relay
    m.update(2.0, {"r": relay(age=16.0), "s": searcher()})
    assert m.tracks["r"].link == "TELEMETRY_LOST" and m.tracks["r"].relay == "FAILED"
    m.update(3.0, {"r": relay(age=0.1), "s": searcher()})               # telemetry back
    assert m.tracks["r"].relay == "ON_STATION" and m.tracks["s"].link == "CONNECTED"


def test_inactive_relay_is_failed_and_off_station_is_detected():
    m = ConnectivityMonitor(cfg(), GCS)
    m.update(0.0, {"r": relay(pos=(-262.0, 0.0, 20.0))})                # 15 m from its station
    assert m.tracks["r"].relay == "OFF_STATION"
    m.update(1.0, {"r": relay(active=False)})
    assert m.tracks["r"].link == "INACTIVE" and m.tracks["r"].relay == "FAILED"


def suspended_relay(age=0.1):
    return VehicleSample(R_POS, age, "relay", False, station=R_POS, suspended=True)


def test_brief_suspension_is_not_a_failure_and_sustained_one_is():
    m = ConnectivityMonitor(cfg(relay_replacement="nearest_searcher"), GCS)
    others = {"a": searcher(), "b": searcher()}

    def tick(t, r):
        m.update(t, {"r": r, **others})
        return m.relay_recovery(t, {"r": r, **others}, {"r": 0}, ["a", "b"])
    assert tick(0.0, relay()) == []
    assert tick(1.0, suspended_relay()) == [] and m.tracks["r"].relay == "ON_STATION" and m.tracks["r"].link == "INACTIVE"
    assert tick(15.9, suspended_relay()) == []
    assert tick(16.0, relay()) == []                                     # cleared: the count restarts
    assert tick(17.0, suspended_relay()) == []
    assert tick(31.9, suspended_relay()) == [] and m.tracks["r"].relay == "ON_STATION"
    assert tick(32.0, suspended_relay()) == [("a", 0, "r")] and m.tracks["r"].relay == "FAILED"


def test_isolation_or_confirmed_link_loss_fails_at_once_even_while_suspended():
    for failed in (relay(active=False), suspended_relay(age=20.0)):
        m = ConnectivityMonitor(cfg(), GCS)
        m.update(0.0, {"r": suspended_relay()})
        assert m.tracks["r"].relay == "UNKNOWN"
        m.update(0.1, {"r": failed})
        assert m.tracks["r"].relay == "FAILED"


def test_events_are_emitted_only_on_changes():
    m = ConnectivityMonitor(cfg(), GCS)
    first = m.update(0.0, {"r": relay(), "s": searcher()})
    assert len(first) == 3                                               # 2 LINK + 1 RELAY
    assert m.update(1.0, {"r": relay(), "s": searcher()}) == []


def test_disconnection_time_is_accounted():
    m = ConnectivityMonitor(cfg(), GCS)
    m.update(0.0, {"s": searcher()})
    m.update(10.0, {"s": searcher()})
    m.update(20.0, {"s": searcher(pos=(-300.0, 0.0, 20.0))})            # back in direct range
    s = m.summary()["vehicles"]["s"]
    assert s["disconnected_s"] == 10.0 and s["longest_disconnected_s"] == 10.0 and s["link"] == "CONNECTED"


# ---------------------------------------------------------------------------------------------- recovery (DT-152)
def failed_relay_monitor(policy="nearest_searcher", **kw):
    m = ConnectivityMonitor(cfg(relay_replacement=policy, **kw), GCS)
    m.update(0.0, {"r": relay(active=False)})
    return m


def test_no_recovery_unless_configured():
    m = failed_relay_monitor(policy="none")
    assert m.relay_recovery(1.0, {"r": relay(active=False), "a": searcher()}, {"r": 0}, ["a", "b"]) == []


def test_nearest_fresh_searcher_takes_over_once_and_one_searcher_remains():
    m = failed_relay_monitor()
    samples = {"r": relay(active=False), "near": searcher(pos=(-260.0, 0.0, 25.0)),
               "far": searcher(pos=(-150.0, 0.0, 30.0)), "stale": searcher(pos=(-277.0, 1.0, 35.0), age=9.0)}
    recs = m.relay_recovery(1.0, samples, {"r": 0}, ["far", "near", "stale"])
    assert recs == [("near", 0, "r")]                                    # stale excluded although closest
    assert m.relay_recovery(2.0, samples, {"r": 0}, ["far", "stale"]) == []   # never twice for a station


def test_recovery_never_takes_the_last_searcher():
    m = failed_relay_monitor()
    assert m.relay_recovery(1.0, {"r": relay(active=False), "a": searcher()}, {"r": 0}, ["a"]) == []


def test_healthy_relay_is_never_replaced():
    m = ConnectivityMonitor(cfg(relay_replacement="nearest_searcher"), GCS)
    m.update(0.0, {"r": relay(), "a": searcher(), "b": searcher()})
    assert m.relay_recovery(1.0, {"r": relay(), "a": searcher(), "b": searcher()}, {"r": 0}, ["a", "b"]) == []


# ---------------------------------------------------------------------------------------------- mocked mission (DT-153)
from uavx.tests.test_phase2f_1c0_safety import at_phase, safe  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: E402,F401  (fixture)
from uavx.tests.test_phase2f_1b2_short_hop import calls_of  # noqa: E402
from uavx.tests.test_phase2h_1b_relay_mission import fast, goto_xy, relay_orch, run  # noqa: E402

V0, V1, V2 = (f"ardupilot_iris_gimbal_{i}" for i in range(3))


def test_monitor_is_recorded_and_changes_nothing_by_default(safe, tmp_path):
    orch = relay_orch(tmp_path, fast())
    run(orch)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    assert orch.search_result["connectivity"]["relay_replacement"] == "none"
    assert "relay_reassignments" not in orch.search_result


def fly_until(safe, monkeypatch, released):
    """Vehicles stay in transit until released() holds. SafeFake teleports, so a whole sweep finishes in about 1 ms with
    no suspension and the monitor never ticks while anyone searches. Event-based: if released() never holds, the legs
    time out and the test fails; nothing depends on a wall-clock race."""
    async def goto(self, lat, lon, alt, yaw_deg=0.0):
        self.calls.append(("goto_location", lat, lon, alt))
        loop, n = asyncio.get_running_loop(), len(self.calls)
        self.newest_goto = n

        def arrive():
            if self.newest_goto != n:
                return                                                   # superseded by a newer command
            if released():
                self.state.local_x_m, self.state.local_y_m = gps_to_local_xy(lat, lon)
            else:
                loop.call_later(0.02, arrive)
        loop.call_later(0.02, arrive)
        return True
    monkeypatch.setattr(safe, "goto_location", goto)


def test_failed_relay_is_replaced_by_a_searcher_through_the_normal_command_path(safe, tmp_path, monkeypatch):
    # 3 vehicles: pad nearest the GCS = sysid 3 (y -3) is the relay; V0 and V1 search their strips.
    def conf(c):
        fast()(c)
        c.flight_backend.connectivity = {"relay_replacement": "nearest_searcher"}
    orch = relay_orch(tmp_path, conf, manifest_n=3, vehicles="3")
    fly_until(safe, monkeypatch, lambda: "relay_reassignments" in orch.search_result)
    # The relay's link is lost for longer than 15 s (the existing LINK_LOST failsafe withdraws its guidance on every safety
    # tick; a guidance flag forged in the test would be cleared by the next tick, since the vehicle is healthy). The link
    # is back when recovery starts, as in test_phase2f_1c0_safety, so the relay is recovered with the others.
    fired = at_phase(orch, "SEARCH", lambda o: safe.ages.__setitem__(3, {"position": 20.0}))
    recover = orch._recover_fleet_staggered

    async def link_restored_then_recover(*a, **kw):
        safe.ages.pop(3, None)
        return await recover(*a, **kw)
    orch._recover_fleet_staggered = link_restored_then_recover
    run(orch)
    res = orch.search_result
    assert fired and res["relay"]["stations"] and list(res["relay"]["stations"]) == [V2]
    (re,) = res["relay_reassignments"]
    assert re["replacing"] == V2 and re["vehicle"] in (V0, V1)
    assert res["connectivity"]["vehicles"][V2]["relay"] == "FAILED"
    by = {f.uav_id: f for f in safe.instances}
    st = res["relay"]["stations"][V2]["position"]
    alt = orch.altitude_plan.altitude(re["vehicle"])
    assert any(abs(x - st[0]) < 0.1 and abs(y - st[1]) < 0.1 and a == alt for x, y, a in goto_xy(by[re["vehicle"]]))
    assert res["legs"][re["vehicle"]]["outcome"].startswith("REASSIGNED_RELAY_")
    other = V0 if re["vehicle"] == V1 else V1
    assert res["legs"][other]["outcome"] == "COMPLETE"
    assert orch._termination_reason == "SEARCH_PARTIAL"                  # the reassigned strip was not finished
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    for f in safe.instances:
        assert not {c[0] for c in f.calls} & {"land", "arm", "set_mode", "goto_local"}


@pytest.mark.parametrize("permanent", [False, True])
def test_orchestrator_tells_a_brief_suspension_from_isolation(safe, tmp_path, monkeypatch, permanent):
    """A suspension seen by many monitor ticks then revoked reassigns nobody; an isolated relay is replaced."""
    def conf(c):
        fast()(c)
        c.flight_backend.connectivity = {"relay_replacement": "nearest_searcher"}
    orch = relay_orch(tmp_path, conf, manifest_n=3, vehicles="3")
    seen, real = [], ConnectivityMonitor.update

    def spy(self, t, samples):
        out = real(self, t, samples)
        s = samples[V2]
        seen.append((s.active, s.suspended, self.tracks[V2].relay))
        if not permanent and sum(1 for x in seen if x[1]) >= 5:
            orch._guidance_suspended.discard(V2)
            released.append(1)
        return out
    released = []
    monkeypatch.setattr(ConnectivityMonitor, "update", spy)
    # The failsafe layer re-asserts the suspension (or not) on its own tick: keep it out of this test of the monitor input.
    real_apply = orch._apply_hop_failsafe

    async def apply(u_id, *a, **kw):
        if u_id == V2 and orch._mission_phase == "SEARCH" and not released and not permanent:
            orch._guidance_suspended.add(V2)
            return
        await real_apply(u_id, *a, **kw)
    orch._apply_hop_failsafe = apply
    fly_until(safe, monkeypatch, lambda: bool(released) or "relay_reassignments" in orch.search_result)
    if permanent:
        at_phase(orch, "SEARCH", lambda o: o._isolate_vehicle(V2, "OPERATOR_TAKEOVER"))
    run(orch)
    res = orch.search_result
    if permanent:
        assert (False, False, "FAILED") in seen
        assert [r["replacing"] for r in res["relay_reassignments"]] == [V2]
    else:
        assert sum(1 for x in seen if x[1]) >= 5
        assert "relay_reassignments" not in res and all(x[2] != "FAILED" for x in seen)
        assert orch._termination_reason == "SEARCH_COMPLETE"
