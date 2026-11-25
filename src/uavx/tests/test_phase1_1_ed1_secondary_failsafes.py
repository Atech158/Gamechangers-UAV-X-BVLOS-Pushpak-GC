"""
E-D1 follow-up (2026-11-25): the pre-arm gate also proves the dead-reckoning and radio failsafes. EKF3 is the reference.
OFFLINE ONLY: parameter logic and the real orchestrator with fakes. Nothing here is ArduPilot evidence.
"""
import os

import pytest

from uavx.safety.failsafe_audit import (
    AUDIT_PARAMS, link_failsafe_problems, prearm_failsafe_problems, radio_failsafe_action, secondary_failsafe_problems)
from uavx.tests.test_phase1_1_first_flight import GOOD_PARAMS, ONE, ROOT, TWO, Pad, make, never_commanded, pad, run  # noqa: F401
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401

SECONDARY = ("AHRS_EKF_TYPE", "EK3_ENABLE", "FS_DR_ENABLE", "FS_THR_ENABLE", "FS_THR_VALUE", "FS_OPTIONS", "RC_OPTIONS",
             "RC_PROTOCOLS", "RC_FS_TIMEOUT", "RCMAP_THROTTLE", "SIM_RC_FAIL")
UNSAFE = [("AHRS_EKF_TYPE", 10), ("AHRS_EKF_TYPE", 0), ("AHRS_EKF_TYPE", 2), ("AHRS_EKF_TYPE", 11), ("EK3_ENABLE", 0),
          *[("FS_DR_ENABLE", v) for v in (0, 2, 3, 4, 5, 6, 7, 1.5)],
          *[("FS_THR_ENABLE", v) for v in (0, 2, 3, 4, 5, 6, 7, 99)],
          ("FS_THR_VALUE", 1000), ("FS_THR_VALUE", 1100), ("FS_THR_VALUE", 0),
          *[("FS_OPTIONS", v) for v in (0, 8, 16, 24.5, 25, 26, 28, 56, 63, -1)],
          ("RC_OPTIONS", 33), ("RC_OPTIONS", 36), ("RC_OPTIONS", -1), ("RC_PROTOCOLS", 2), ("RC_PROTOCOLS", 0),
          ("RC_FS_TIMEOUT", 0), ("RC_FS_TIMEOUT", 60), ("RCMAP_THROTTLE", 1),
          *[("SIM_RC_FAIL", v) for v in (1, 2, 3)]]


def test_the_decided_configuration_passes():
    assert prearm_failsafe_problems(GOOD_PARAMS, 250) == []


def test_every_gated_parameter_is_actually_read_from_the_autopilot():
    assert set(GOOD_PARAMS) <= set(AUDIT_PARAMS) and len(set(AUDIT_PARAMS)) == len(AUDIT_PARAMS)


@pytest.mark.parametrize("name", SECONDARY)
@pytest.mark.parametrize("value", [None, float("nan"), float("inf"), "absent"])
def test_missing_or_unknown_is_refused(name, value):
    p = {**GOOD_PARAMS, name: value}
    if value == "absent":
        del p[name]
    problems = secondary_failsafe_problems(p)
    assert problems and name in problems[0]


@pytest.mark.parametrize("name,value", UNSAFE)
def test_unsafe_values_are_refused_by_name(name, value):
    problems = secondary_failsafe_problems({**GOOD_PARAMS, name: float(value)})
    assert problems and any(name in x for x in problems)
    assert prearm_failsafe_problems({**GOOD_PARAMS, name: float(value)}, 250)


@pytest.mark.parametrize("args,action", [
    ((1, 16, "LAND"), "RTL"), ((1, 24, "LAND"), "LAND"), ((1, 24, "GUIDED"), "RTL"), ((1, 4, "GUIDED"), "NONE"),
    ((1, 1, "AUTO"), "NONE"), ((0, 24, "LAND"), "NONE"), ((3, 0, "LAND"), "LAND"), ((4, 0, "LAND"), "SMARTRTL"),
    ((5, 0, "LAND"), "SMARTRTL_LAND"), ((6, 0, "LAND"), "AUTO_DO_LAND_START"), ((7, 0, "LAND"), "BRAKE_LAND"),
    ((2, 0, "LAND"), "RTL"), ((99, 0, "LAND"), "LAND")])
def test_radio_action_follows_the_copter_source(args, action):
    assert radio_failsafe_action(*args) == action


def test_sim_rc_fail_zero_alone_does_not_prove_safety():
    """The default FS_OPTIONS with SIM_RC_FAIL 0: a radio failsafe during LAND would still fly RTL."""
    problems = secondary_failsafe_problems({**GOOD_PARAMS, "FS_OPTIONS": 16.0, "SIM_RC_FAIL": 0.0})
    assert len(problems) == 2 and "24 required" in problems[0] and "select RTL" in problems[1]


def recorded_webots():
    """Values read back from real ArduPilot under Webots on 21 Nov 2026, plus values recorded only on Gazebo or default."""
    return {**GOOD_PARAMS, "FS_GCS_ENABLE": 0.0, "FS_DR_ENABLE": 2.0, "MAV_GCS_SYSID": 255.0, "FS_OPTIONS": 16.0}


def test_recorded_webots_baseline_is_refused_for_every_reason():
    text = " ".join(prearm_failsafe_problems(recorded_webots(), 250))
    for word in ("FS_GCS_ENABLE", "MAV_GCS_SYSID", "FS_DR_ENABLE", "select RTL"):
        assert word in text


def overlay():
    p = {}
    for line in open(os.path.join(ROOT, "config", "uavsim_link_failsafe_overlay.parm")):
        line = line.split("#")[0].split()
        if line:
            p[line[0]] = float(line[1])
    return p


def test_the_overlay_is_exactly_the_decided_four_and_fixes_the_recorded_baseline():
    assert overlay() == {"MAV_GCS_SYSID": 250.0, "FS_GCS_ENABLE": 5.0, "FS_DR_ENABLE": 1.0, "FS_OPTIONS": 24.0}
    p = {**recorded_webots(), **overlay()}
    assert prearm_failsafe_problems(p, 250) == []
    assert p["FS_THR_ENABLE"] == 1.0                                              # the radio failsafe itself is unchanged


def test_options_24_changes_only_what_a_radio_loss_does_during_land():
    from uavx.safety.failsafe_audit import gcs_failsafe_action
    for mode in ("GUIDED", "RTL", "LOITER", "AUTO", "STABILIZE"):
        assert radio_failsafe_action(1, 24, mode) == radio_failsafe_action(1, 16, mode) == "RTL"
        assert gcs_failsafe_action(5, 24, mode, True) == gcs_failsafe_action(5, 16, mode, True)
    assert radio_failsafe_action(1, 24, "LAND") == "LAND" and gcs_failsafe_action(5, 24, "GUIDED", True) == "LAND"


@pytest.mark.parametrize("path", [ONE, TWO])
@pytest.mark.parametrize("name,value", [
    ("FS_DR_ENABLE", 2.0), ("FS_DR_ENABLE", None), ("AHRS_EKF_TYPE", 10.0), ("FS_THR_ENABLE", 0.0), ("FS_THR_ENABLE", None),
    ("FS_OPTIONS", 16.0), ("SIM_RC_FAIL", 1.0), ("RC_OPTIONS", None)])
def test_the_mission_never_arms(pad, tmp_path, path, name, value):  # noqa: F811
    Pad.params[name] = value
    orch = make(tmp_path, path)
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)
    ev = orch.safety_timeline["prearm_gates"]["link_failsafe"]
    assert all(e["problems"] and e["drill"] is None for e in ev.values())


def test_a_bad_second_vehicle_stops_the_whole_launch(pad, tmp_path, monkeypatch):  # noqa: F811
    orig, seen = Pad._run_failsafe_audit, []

    async def audit(self):
        await orig(self)
        seen.append(self)
        if len(seen) == 2:
            self.failsafe_audit.params = {**GOOD_PARAMS, "FS_DR_ENABLE": 2.0}
    monkeypatch.setattr(Pad, "_run_failsafe_audit", audit)
    orch = make(tmp_path, TWO)
    run(orch)
    assert len(seen) == 2 and orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)


def test_the_disarmed_verifier_uses_the_same_complete_gate():
    text = open(os.path.join(ROOT, "scripts", "verify_link_failsafe.py")).read()
    assert "prearm_failsafe_problems(params, COMPANION)" in text
