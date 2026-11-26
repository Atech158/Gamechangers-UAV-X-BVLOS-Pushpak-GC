"""
Phase 1.2: the first flight ends with ArduCopter's own RTL, verified. OFFLINE ONLY: a scripted autopilot stands in for
ArduPilot (mode_rtl.cpp read for Copter-4.7.1); nothing here shows how the real RTL flies.
"""
import math
from types import SimpleNamespace

import pytest

from uavx.config import load_mission_config
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.fleet_safety import ShortHop
from uavx.safety.failsafe_audit import AUDIT_PARAMS, prearm_failsafe_problems, rtl_problems
from uavx.tests.test_phase1_1_first_flight import (  # noqa: F401
    GOOD_PARAMS, ONE, TWO, Pad, V0, landed, make, never_commanded, pad, run)
from uavx.tests.test_phase2f_1b2_short_hop import calls_of
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401

PAD = (-356.0, -15.0, 0.06)


class Sim(ArduPilotFlightInterface):
    """Each poll advances a scripted vehicle: RTL flies home at 5 m/s, then lands at 1 m/s and disarms."""

    def __init__(self, home=PAD[:2], land_at=PAD[:2], accept_rtl=True, after=None, final_alt=0.0):
        super().__init__("t", sysid=1)
        self._conn = SimpleNamespace(mav=None)
        t = self._telemetry
        t.armed, t.flight_mode, t.relative_altitude_m = True, "GUIDED", 20.0
        t.local_x_m, t.local_y_m = PAD[0] + 40.0, PAD[1]
        self.autopilot_time_s, self.sent = 100.0, []
        self.home, self.land_at, self.accept, self.after, self.final_alt = home, land_at, accept_rtl, after, final_alt
        self.steps = 0

    def request_home_position(self):
        self.sent.append("request_home")
        self.home_enu = None if self.home is None else (*self.home, 0.0)

    def set_mode(self, mode, timeout_s=15.0):
        self.sent.append(("mode", mode))
        if self.accept is True:
            self._telemetry.flight_mode = mode
        elif self.accept:
            self._telemetry.flight_mode = self.accept     # someone else's mode
        return self._telemetry.flight_mode == mode

    def poll_telemetry(self, timeout_s=0.1):
        t, self.steps = self._telemetry, self.steps + 1
        self.autopilot_time_s += 0.2
        if self.after and self.steps == self.after[0]:
            setattr(t, *self.after[1])
        if t.armed and t.flight_mode == "RTL":
            dx, dy = self.land_at[0] - t.local_x_m, self.land_at[1] - t.local_y_m
            d = math.hypot(dx, dy)
            if d > 0.05:
                k = min(1.0, 1.0 / d)
                t.local_x_m, t.local_y_m = t.local_x_m + dx * k, t.local_y_m + dy * k
            else:
                t.relative_altitude_m = max(self.final_alt, t.relative_altitude_m - 1.0)
                if t.relative_altitude_m <= 0.0:
                    t.armed = False
        return t

    def _sleep(self, s):
        pass


def go(sim, budget=300.0, wall=60.0):
    return sim.rtl_to_home(PAD, 2.0, budget, wall)


def test_rtl_lands_on_the_pad_and_is_commanded_once():
    s = Sim()
    out, detail = go(s)
    assert out == "LANDED_AT_SPAWN" and "disarmed" in detail
    assert s.sent == ["request_home", ("mode", "RTL")]                   # one RTL, no other command


@pytest.mark.parametrize("kw,why", [({"home": None}, "not reported"), ({"home": (PAD[0] + 3.0, PAD[1])}, "from the pad")])
def test_rtl_is_refused_unless_home_is_the_pad(kw, why):
    s = Sim(**kw)
    out, detail = go(s)
    assert out == "REFUSED" and why in detail and ("mode", "RTL") not in s.sent


@pytest.mark.parametrize("change,why", [(("armed", False), "not armed"), (("relative_altitude_m", 0.2), "not armed"),
                                        (("flight_mode", "LAND"), "not GUIDED")])
def test_rtl_is_refused_in_an_unexpected_state(change, why):
    s = Sim()
    setattr(s._telemetry, *change)
    out, detail = go(s)
    assert out == "REFUSED" and why in detail and s.sent == []


def test_a_landing_off_the_pad_is_not_a_success():
    out, detail = go(Sim(land_at=(PAD[0] + 4.0, PAD[1])))
    assert out == "LANDED_OFF_PAD" and "4.0" in detail


def test_rtl_that_hovers_instead_of_landing_times_out_on_the_simulated_clock():
    s = Sim(final_alt=5.0)
    orig = s.poll_telemetry

    def poll(timeout_s=0.1):
        assert s.steps < 5000, "the simulated-time budget did not end the watch"
        return orig(timeout_s)
    s.poll_telemetry = poll
    out, detail = go(s, budget=30.0, wall=1e9)
    assert out == "LANDING_UNCONFIRMED" and "still armed after 30" in detail and s.steps < 200


def test_another_mode_during_rtl_is_an_override():
    out, detail = go(Sim(after=(20, ("flight_mode", "LAND"))))
    assert out == "OPERATOR_OVERRIDE" and "LAND" in detail


@pytest.mark.parametrize("accept,expect", [(False, "REFUSED"), ("LOITER", "OPERATOR_OVERRIDE")])
def test_rtl_not_confirmed(accept, expect):
    s = Sim(accept_rtl=accept)
    out, _ = go(s)
    assert out == expect and s.sent.count(("mode", "RTL")) == 1


def test_disarmed_in_the_air_is_not_a_landing():
    out, detail = go(Sim(after=(5, ("armed", False))))
    assert out == "LANDING_UNCONFIRMED" and "disarmed at" in detail


def test_a_lost_world_frame_ends_the_watch():
    s = Sim(after=(5, ("flight_mode", "RTL")))
    s._world_geo, s._local_offset, s.world_frame_fault = (1.0, 1.0), (0.0, 0.0), None
    s.after = (5, ("armed", True))
    orig = s.poll_telemetry

    def poll(timeout_s=0.1):
        if s.steps == 6:
            s.world_frame_fault = "EKF origin moved while armed"
        return orig(timeout_s)
    s.poll_telemetry = poll
    out, detail = go(s)
    assert out == "LANDING_UNCONFIRMED" and "world frame" in detail


# ------------------------------------------------------------------------------------------------ parameters
def test_rtl_parameters_are_read_and_the_defaults_pass():
    assert {"RTL_ALT_M", "RTL_ALT_FINAL_M", "RTL_CLIMB_MIN_M", "RTL_LOIT_TIME", "RTL_ALT_TYPE", "RALLY_TOTAL"} <= set(AUDIT_PARAMS)
    assert rtl_problems(GOOD_PARAMS, 40.0) == [] and prearm_failsafe_problems(GOOD_PARAMS, 250, 40.0) == []


@pytest.mark.parametrize("name,value,word", [
    ("RTL_ALT_FINAL_M", 2.0, "hover"), ("RTL_ALT_TYPE", 1.0, "RTL_ALT_TYPE"), ("RALLY_TOTAL", 1.0, "rally"),
    ("RTL_ALT_M", 45.0, "ceiling"), ("RTL_CLIMB_MIN_M", 30.0, "ceiling"), ("RTL_ALT_M", 0.0, "ceiling"),
    ("RTL_LOIT_TIME", 60000.0, "RTL_LOIT_TIME"), ("RTL_LOIT_TIME", -1.0, "RTL_LOIT_TIME"),
    ("RTL_ALT_M", None, "not reported"), ("RALLY_TOTAL", float("nan"), "not reported")])
def test_unsafe_or_unknown_rtl_parameters_refuse(name, value, word):
    problems = rtl_problems({**GOOD_PARAMS, name: value}, 40.0)
    assert problems and word in " ".join(problems)


def test_a_bad_rtl_parameter_means_no_vehicle_is_armed(pad, tmp_path):  # noqa: F811
    Pad.params["RTL_ALT_FINAL_M"] = 3.0
    orch = make(tmp_path)
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)


# ------------------------------------------------------------------------------------------------ mission
def test_first_flight_ends_with_a_verified_rtl(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path)
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    landed(orch, pad)
    (f,) = pad.instances
    assert f.kw["native_rtl_tolerance_m"] == 2.0 and len(calls_of(f, "return_to_spawn")) == 1
    assert orch.short_hop_result["return"][V0]["method"] == "RTL"
    names = [c[0] for c in f.calls]
    assert names.index("takeoff") < names.index("goto_location") < names.index("return_to_spawn")


@pytest.mark.parametrize("record", [{"method": "GUIDED_FALLBACK", "outcome": "LANDED_AT_SPAWN"},
                                    {"method": "RTL", "outcome": "LANDED_OFF_PAD"}, None])
def test_a_return_that_was_not_a_verified_rtl_is_not_a_completed_flight(pad, tmp_path, record):  # noqa: F811
    Pad.rtl_record = record
    orch = make(tmp_path)
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_RETURN_NOT_VERIFIED"
    assert orch.safety_timeline["termination_before_recovery"] == "SHORT_HOP_COMPLETE"
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"     # down, but not accepted


def test_the_two_uav_file_keeps_the_staggered_guided_return(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path, TWO)
    run(orch)
    assert all("native_rtl_tolerance_m" not in f.kw for f in pad.instances)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE" and "return" not in orch.short_hop_result


def test_rtl_is_refused_for_a_fleet(pad, tmp_path):  # noqa: F811
    with pytest.raises(ValueError, match="one vehicle"):
        make(tmp_path, TWO, mutate=lambda c: c.flight_backend.short_hop.update(return_mode="rtl"))


@pytest.mark.parametrize("raw", [{"return_mode": "RTL"}, {"return_mode": "land"}, {"rtl_pad_tolerance_m": 0.1},
                                 {"rtl_pad_tolerance_m": 9.0}])
def test_return_settings_are_validated(raw):
    with pytest.raises(ValueError):
        ShortHop.from_dict(raw)


def test_backend_rtl_wiring(monkeypatch):
    """The real backend calls the real procedure, and falls back to the guarded return only when RTL was refused."""
    import asyncio
    from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
    from uavx.flight.uavsim_binding import load_uavsim_manifest
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest

    v = load_uavsim_manifest(fleet_manifest(n=1)).vehicles[0]

    def build(answer):
        b = AsyncArduPilotBackend(v, native_rtl_tolerance_m=2.0)
        b.iface.rtl_to_home = lambda *a: answer
        b.iface.return_to_spawn_guarded = lambda **k: __import__("uavx.flight.guarded_rts", fromlist=["x"]).RtsResult(
            __import__("uavx.flight.guarded_rts", fromlist=["x"]).RtsOutcome.LANDED_AT_SPAWN, "guarded")
        return b
    for answer, ok, method in ((("LANDED_AT_SPAWN", "ok"), True, "RTL"), (("LANDED_OFF_PAD", "3 m"), False, "RTL"),
                               (("REFUSED", "home"), True, "GUIDED_FALLBACK"), (("OPERATOR_OVERRIDE", "LAND"), False, "RTL")):
        b = build(answer)
        assert asyncio.run(b._return_to_spawn_once()) is ok and b.return_record["method"] == method
        assert b.return_record["outcome"] == answer[0]
        b._executor.shutdown(wait=False)
