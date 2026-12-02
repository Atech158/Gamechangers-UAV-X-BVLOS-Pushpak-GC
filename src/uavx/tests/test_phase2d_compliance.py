"""
Phase 2D: speed compliance, accelerometer diagnosis, simulation-time accounting, failsafe policy.

Everything here is MOCKED (fake MAVLink connection, fake clocks, scripted faults). These tests prove
decision logic. They are not live failure-recovery validation; see phase_reports/phase_2D/.
"""

from __future__ import annotations

import asyncio
import inspect
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from pymavlink import mavutil

from uavx.config import SafetyConfig, load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.accel_preflight import (
    diagnose_accel_calibration,
    expected_accel_count,
    load_parm_stack,
    parse_parm_lines,
)
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.guarded_rts import RtsOutcome, RtsResult, SafeLandingZone
from uavx.flight.mavsdk_interface import MAVSDKInterface, UAVTelemetryState
from uavx.flight.uavsim_adapter import UAVSimVehicle
from uavx.safety.battery_safety_monitor import BatterySafetyMonitor, BatterySafetyState
from uavx.safety.failsafe_policy import (
    FailsafeAction,
    FailsafeEvent,
    FailsafeInputs,
    FailsafeSupervisor,
)
from uavx.safety.safety_monitor import SafetyMonitor
from uavx.safety.speed_compliance import SpeedComplianceTracker
from uavx.swarm_orchestrator import SwarmOrchestrator
import uavx.swarm_orchestrator as orch_mod
from uavx.telemetry.metrics_verifier import MetricsVerifier
from uavx.timebase import MissionClock, SimEnduranceModel, effective_battery_pct

DO_CHANGE_SPEED = mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED
VALIDATION_CONFIG = "config/uavsim_single_uav_validation.yaml"
DEFAULT_CONFIG = "config/default_mission.yaml"
OFFICIAL_PARM = Path("/home/azureuser/uavx-dataset-generator/UAVSim/config/gazebo-iris-gimbal.parm")
SPAWN = (-356.0, -15.0, 0.195)


# =============================================================================
# Fakes
# =============================================================================

class FakeMav:
    """The pymavlink `conn.mav` surface the adapter uses, recording order across message types."""

    def __init__(self, conn):
        self.conn = conn

    def set_position_target_local_ned_send(self, *args):
        self.conn.sent.append(("setpoint", args))

    def command_long_send(self, target_sys, target_comp, command, confirmation, *params):
        self.conn.sent.append(("command", command, params))
        self.conn.on_command(command, params)

    def param_request_read_send(self, target_sys, target_comp, name, index):
        self.conn.sent.append(("param_read", name.decode()))
        self.conn.on_param_read(name.decode())

    def param_set_send(self, target_sys, target_comp, name, value, ptype):
        self.conn.sent.append(("param_set", name.decode(), value))
        self.conn.on_param_set(name.decode(), value)


class FakeMsg:
    def __init__(self, mtype, **fields):
        self._type = mtype
        self.__dict__.update(fields)

    def get_type(self):
        return self._type


class FakeConn:
    """Scriptable autopilot link: parameter table, ACK results, queued telemetry."""

    def __init__(self, params=None, speed_ack=0, echo_override=None):
        self.params = {"WP_SPD": 10.0, "WP_SPD_UP": 2.5, "WP_SPD_DN": 1.5} if params is None else params
        self.speed_ack = speed_ack
        self.echo_override = echo_override
        self.sent, self.queue = [], []
        self.flightmode = "GUIDED"
        self.armed = False
        self.mav = FakeMav(self)

    def on_command(self, command, params):
        if command == DO_CHANGE_SPEED and self.speed_ack is not None:
            self.queue.append(FakeMsg("COMMAND_ACK", command=command, result=self.speed_ack))

    def on_param_read(self, name):
        if name in self.params:
            self.queue.append(FakeMsg("PARAM_VALUE", param_id=name, param_value=self.params[name]))

    def on_param_set(self, name, value):
        if self.echo_override == "silent":
            return
        echoed = self.echo_override if self.echo_override is not None else value
        self.params[name] = echoed
        self.queue.append(FakeMsg("PARAM_VALUE", param_id=name, param_value=echoed))

    def recv_match(self, blocking=False, **_):
        return self.queue.pop(0) if self.queue else None

    def motors_armed(self):
        return self.armed

    def speed_commands(self):
        return [m for m in self.sent if m[0] == "command" and m[1] == DO_CHANGE_SPEED]


def adapter(conn=None, governed=True, commanded=4.8, tracker=None):
    iface = ArduPilotFlightInterface(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999")
    iface._conn = conn or FakeConn()
    iface._telemetry.flight_mode = "GUIDED"
    if governed:
        iface.enable_speed_governor(commanded, tracker)
    return iface


@pytest.fixture(autouse=True)
def fast_params(monkeypatch):
    """An unanswered parameter request should fail in milliseconds in these tests."""
    import uavx.flight.ardupilot_interface as mod
    monkeypatch.setattr(mod, "PARAM_REPLY_WALL_S", 0.02)


def make_vehicle():
    return UAVSimVehicle(name="v", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999", spawn_enu=SPAWN, backend="ardupilot")


def position_msg(vn=0.0, ve=0.0, vd=0.0, z=-20.0, t_ms=1000):
    return FakeMsg("LOCAL_POSITION_NED", time_boot_ms=t_ms, x=0.0, y=0.0, z=z, vx=vn, vy=ve, vz=vd)


# =============================================================================
# Task 1: speed configuration
# =============================================================================

def test_speed_config_lowers_wp_spd_and_verifies_the_echo():
    conn = FakeConn()
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.status == "SET_VERIFIED"
    assert result.value_before_mps == 10.0 and result.value_after_mps == pytest.approx(4.8)
    assert result.climb_limit_mps == 2.5 and result.descent_limit_mps == 1.5
    assert ("param_set", "WP_SPD", 4.8) in conn.sent


def test_speed_config_leaves_a_slower_autopilot_untouched():
    conn = FakeConn(params={"WP_SPD": 3.0, "WP_SPD_UP": 1.0, "WP_SPD_DN": 1.0})
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.status == "ALREADY_WITHIN_LIMIT"
    assert not [m for m in conn.sent if m[0] == "param_set"]


def test_speed_config_supports_older_centimetre_parameter(fast_params):
    conn = FakeConn(params={"WPNAV_SPEED": 1000.0, "WPNAV_SPEED_UP": 250.0, "WPNAV_SPEED_DN": 150.0})
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.param_name == "WPNAV_SPEED" and result.value_after_mps == pytest.approx(4.8)
    assert result.climb_limit_mps == 2.5
    assert ("param_set", "WPNAV_SPEED", pytest.approx(480.0)) in conn.sent


def test_speed_config_unsupported_autopilot_does_not_pass(fast_params):
    result = adapter(FakeConn(params={})).configure_speed_limits(4.8)
    assert not result.ok and result.status == "UNSUPPORTED"


@pytest.mark.parametrize("echo", [10.0, "silent"], ids=["wrong_value_echoed", "no_echo"])
def test_speed_config_rejected_write_does_not_pass(fast_params, echo):
    result = adapter(FakeConn(echo_override=echo)).configure_speed_limits(4.8)
    assert not result.ok and result.status == "REJECTED"


def test_speed_config_never_writes_parameters_while_armed():
    conn = FakeConn()
    iface = adapter(conn)
    iface._telemetry.armed = True
    result = iface.configure_speed_limits(4.8)
    assert result.ok and result.status == "ARMED_NOT_CHANGED"
    assert not [m for m in conn.sent if m[0] in ("param_set", "param_read")]


class ConfigFakeAdapter:
    """Records whether takeoff was reached after a scripted speed-configuration result."""

    def __init__(self, result):
        self.result, self.takeoff_called = result, False
        self.telemetry = UAVTelemetryState(uav_id="v")
        self._target_system = 1

    def clear_abort(self):
        pass

    def request_abort(self):
        pass

    def enable_speed_governor(self, commanded, tracker=None):
        self.commanded = commanded

    def configure_speed_limits(self, commanded):
        return self.result

    def takeoff(self, *a, **k):
        self.takeoff_called = True
        return True


def test_takeoff_is_refused_when_the_speed_limit_cannot_be_verified():
    fake = ConfigFakeAdapter(SimpleNamespace(ok=False, status="REJECTED", detail="echo mismatch"))
    backend = AsyncArduPilotBackend(make_vehicle(), interface=fake, speed_margin_mps=0.2)
    assert asyncio.run(backend.takeoff(15.0)) is False
    assert fake.takeoff_called is False
    assert "speed limit not verified" in backend.last_error and "REJECTED" in backend.last_error


def test_takeoff_proceeds_with_a_verified_limit_and_commands_below_the_rule():
    fake = ConfigFakeAdapter(SimpleNamespace(ok=True, status="SET_VERIFIED", detail="ok"))
    backend = AsyncArduPilotBackend(make_vehicle(), interface=fake, max_speed_mps=5.0, speed_margin_mps=0.2)
    assert asyncio.run(backend.takeoff(15.0)) is True
    assert fake.commanded == pytest.approx(4.8) and backend.speed_limit_mps == 5.0


def test_validation_config_defines_limit_margin_and_small_tolerance():
    cfg = load_mission_config(VALIDATION_CONFIG)
    assert cfg.safety.max_flight_speed_mps == 5.0
    assert cfg.flight_backend.speed_command_margin_mps == pytest.approx(0.2)
    assert 0.0 < cfg.safety.speed_noise_tolerance_mps <= 0.1


# =============================================================================
# Task 1: the in-flight governor
# =============================================================================

def test_speed_command_follows_the_position_target_never_precedes_it():
    # ModeGuided::pva_control_start() resets the limit on entering the position submode, so a command
    # sent before the first target would be silently discarded.
    conn = FakeConn()
    adapter(conn).send_position_target_enu(1.0, 2.0, 20.0)
    assert [m[0] for m in conn.sent] == ["setpoint", "command"]
    assert conn.sent[1][1] == DO_CHANGE_SPEED
    assert conn.sent[1][2][0] == 1 and conn.sent[1][2][1] == pytest.approx(4.8)   # groundspeed, m/s


def test_speed_command_is_rate_limited_then_reasserted(monkeypatch):
    import uavx.flight.ardupilot_interface as mod
    clock = [100.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: clock[0])
    conn = FakeConn()
    iface = adapter(conn)
    for _ in range(20):                       # 20 setpoints inside one window
        iface.send_position_target_enu(1.0, 2.0, 20.0)
    assert len(conn.speed_commands()) == 1
    clock[0] += mod.SPEED_REASSERT_WALL_S + 0.1
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    assert len(conn.speed_commands()) == 2


def test_speed_command_is_reasserted_immediately_on_reentering_guided():
    conn = FakeConn()
    iface = adapter(conn)
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    conn.flightmode = "LOITER"
    conn.queue.append(FakeMsg("HEARTBEAT"))
    iface.poll_telemetry()
    conn.flightmode = "GUIDED"
    conn.queue.append(FakeMsg("HEARTBEAT"))
    iface.poll_telemetry()
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    assert len(conn.speed_commands()) == 2


def test_speed_command_not_sent_outside_guided():
    conn = FakeConn()
    iface = adapter(conn)
    iface._telemetry.flight_mode = "LAND"
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    assert conn.speed_commands() == []


@pytest.mark.parametrize("ack,status,accepted,rejected", [
    (0, "ACTIVE", 1, 0),
    (mavutil.mavlink.MAV_RESULT_FAILED, "REJECTED", 0, 1),
    (mavutil.mavlink.MAV_RESULT_DENIED, "REJECTED", 0, 1),
    (None, "UNCONFIRMED", 0, 0),
], ids=["accepted", "failed", "denied", "no_ack"])
def test_speed_command_ack_is_verified_not_assumed(ack, status, accepted, rejected):
    iface = adapter(FakeConn(speed_ack=ack))
    assert iface.speed_governor_status == "NOT_SENT"
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    iface.poll_telemetry()
    assert iface.speed_governor_status == status
    assert (iface.speed_commands_accepted, iface.speed_commands_rejected) == (accepted, rejected)


# =============================================================================
# Task 1: overspeed detection and tolerance
# =============================================================================

def test_tracker_separates_limit_tolerance_and_violation():
    t = SpeedComplianceTracker(5.0, 0.1, 4.8)
    t.add(1.0, 4.8, 0, 0)
    t.add(2.0, 5.05, 0, 0)     # over the limit, inside the noise tolerance: counted, not a violation
    t.add(3.0, 5.2, 0, 0)      # genuine overspeed
    r = t.report()
    assert r.over_limit_samples == 2 and r.violation_samples == 1 and r.violation_episodes == 1
    assert r.max_horizontal_mps == pytest.approx(5.2) and r.commanded_mps == 4.8


def test_tracker_counts_distinct_episodes_and_their_duration():
    t = SpeedComplianceTracker(5.0, 0.1)
    for sim, v in [(1, 6), (2, 6), (3, 4), (4, 7), (5, 4)]:
        t.add(float(sim), float(v), 0, 0)
    r = t.report()
    assert r.violation_episodes == 2 and r.violation_samples == 3 and r.violation_sim_s == pytest.approx(2.0)


def test_tracker_horizontal_speed_is_vector_and_vertical_is_separate():
    t = SpeedComplianceTracker(5.0, 0.0)
    t.add(1.0, 3.0, 4.0, 0.0)      # exactly 5 m/s diagonal: not over a 5 m/s limit
    t.add(2.0, 0.0, 0.0, -2.5)     # 2.5 m/s climb is not horizontal speed
    t.add(3.0, 0.0, 4.0, 3.0)      # 5 m/s in 3D, 4 horizontal
    r = t.report()
    assert r.violation_samples == 0
    assert r.max_horizontal_mps == pytest.approx(5.0)
    assert r.max_climb_mps == pytest.approx(2.5) and r.max_descent_mps == pytest.approx(3.0)
    assert r.max_3d_mps == pytest.approx(5.0)


def test_real_adapter_tracks_every_velocity_message_only_when_airborne():
    tracker = SpeedComplianceTracker(5.0, 0.1, 4.8)
    conn = FakeConn()
    iface = adapter(conn, tracker=tracker)
    iface._telemetry.armed = True
    conn.queue += [position_msg(vn=9.5, t_ms=1000), position_msg(vn=9.6, t_ms=1250),
                   position_msg(vn=9.7, z=-0.1, t_ms=1500)]   # last: on the ground, not evaluated
    iface.poll_telemetry(timeout_s=0.5)
    r = tracker.report()
    assert r.samples == 2 and r.violation_samples == 2 and r.max_horizontal_mps == pytest.approx(9.6)


def test_phase2c_peak_would_be_detected_at_the_new_tolerance():
    t = SpeedComplianceTracker(5.0, 0.1, 4.8)
    t.add(1.0, 9.52, 0.0, 0.0)
    assert t.report().violation_samples == 1


def test_safety_monitor_tolerance_applies_only_when_configured():
    def sample(speed):
        s = UAVTelemetryState(uav_id="u")
        s.ground_speed_m_s, s.in_air = speed, True
        return s
    legacy = SafetyMonitor(SafetyConfig())
    assert legacy.check_speed(sample(5.01)) is not None   # legacy: exact comparison, unchanged
    tolerant = SafetyMonitor(SafetyConfig(speed_noise_tolerance_mps=0.1))
    assert tolerant.check_speed(sample(5.05)) is None and tolerant.speed_over_limit_samples == 1
    assert tolerant.check_speed(sample(5.2)) is not None and tolerant.speed_violation_episodes == 1


# =============================================================================
# Task 1: final safety summaries
# =============================================================================

def report_with(violations):
    t = SpeedComplianceTracker(5.0, 0.1, 4.8)
    t.add(1.0, 4.7, 0, 0)
    for k in range(violations):
        t.add(2.0 + k, 9.5, 0, 0)
    return t.report()


def test_mission_with_recorded_overspeed_is_never_compliant():
    monitor = SafetyMonitor(SafetyConfig())
    monitor.apply_speed_report("u", report_with(483))
    assert monitor.speed_violation_count == 483 and monitor.compliance_status() == "VIOLATIONS_RECORDED"
    assert [v.violation_type for v in monitor.violations] == ["MAX_SPEED"]


def test_clean_report_is_compliant_and_replaces_loop_sampled_counts():
    monitor = SafetyMonitor(SafetyConfig())
    s = UAVTelemetryState(uav_id="u")
    s.ground_speed_m_s, s.in_air = 6.0, True
    monitor.check_speed(s)                       # e.g. a stale value repeated by the 10 Hz loop
    monitor.apply_speed_report("u", report_with(0))
    assert monitor.speed_violation_count == 0 and monitor.total_safety_violations == 0
    assert monitor.compliance_status() == "COMPLIANT"


def test_flight_with_no_speed_evidence_is_unverified_not_compliant():
    monitor = SafetyMonitor(SafetyConfig())
    monitor.apply_speed_report("u", SpeedComplianceTracker(5.0, 0.1).report())
    assert monitor.compliance_status() == "UNVERIFIED"


def test_other_violation_types_still_block_compliance():
    monitor = SafetyMonitor(SafetyConfig())
    monitor.apply_speed_report("u", report_with(0))
    s = UAVTelemetryState(uav_id="u")
    s.local_x_m = 5000.0
    monitor.check_geofence(s)
    assert monitor.compliance_status() == "VIOLATIONS_RECORDED"


def test_verifier_cannot_report_compliance_over_recorded_violations(tmp_path):
    (tmp_path / "flight_summary.json").write_text(json.dumps(
        {"total_safety_violations": 483, "speed_violation_count": 483, "safety_compliance": "COMPLIANT"}))
    assert MetricsVerifier(tmp_path).verify().safety_compliance == "VIOLATIONS_RECORDED"


def test_no_summary_path_still_contains_the_unconditional_zero_claim():
    for path in ("src/uavx/swarm_orchestrator.py", "scripts/run_swarm_mission.py"):
        assert "Zero safety violations" not in Path(path).read_text(encoding="utf-8"), path


# =============================================================================
# Task 1: legacy MAVSDK behaviour
# =============================================================================

def test_legacy_adapter_callers_get_no_speed_commands_or_parameter_writes():
    conn = FakeConn()
    iface = adapter(conn, governed=False)
    iface.send_position_target_enu(1.0, 2.0, 20.0)
    assert [m[0] for m in conn.sent] == ["setpoint"]
    assert iface.speed_governor_status == "DISABLED"


def test_mavsdk_interface_has_no_ardupilot_speed_surface_and_keeps_its_clamp():
    assert not hasattr(MAVSDKInterface, "configure_speed_limits")
    assert not hasattr(MAVSDKInterface, "enable_speed_governor")
    # Declared default, not an instance: constructing one needs the optional `mavsdk` package.
    assert inspect.signature(MAVSDKInterface.__init__).parameters["max_speed_mps"].default == 5.0
    assert hasattr(MAVSDKInterface, "clamp_velocity")


def test_default_configuration_keeps_legacy_defaults():
    cfg = load_mission_config(DEFAULT_CONFIG)
    assert cfg.flight_backend.backend == "mavsdk"
    assert cfg.safety.speed_noise_tolerance_mps == 0.0


def run_kinematic(tmp_path, duration=3.0):
    cfg = load_mission_config(DEFAULT_CONFIG)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    orch = SwarmOrchestrator(config=cfg, sim_mode="realtime", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"))
    return orch, asyncio.run(orch.run(max_duration_s=duration, wall_clock_timeout_s=duration + 5.0))


def test_legacy_kinematic_mission_uses_the_wall_clock_and_reports_a_verdict(tmp_path):
    orch, summary = run_kinematic(tmp_path)
    assert summary.mission_clock_source == "wall_clock"
    assert summary.mission_elapsed_time_s == pytest.approx(3.0, abs=0.5)
    assert summary.sim_mission_duration_s == pytest.approx(summary.mission_elapsed_time_s, abs=0.5)
    assert summary.speed_governor_status == "NOT_APPLICABLE"
    assert summary.safety_compliance in ("COMPLIANT", "VIOLATIONS_RECORDED")
    assert summary.max_flight_speed_limit_mps == 5.0


# =============================================================================
# Task 2: accelerometer calibration diagnosis
# =============================================================================

# The INS lines of ArduPilot's stock Tools/autotest/default_params/copter.parm (V4.7.1).
COPTER_PARM = """
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
INS_ACC3OFFS_X 0.000
INS_ACC3OFFS_Y 0.000
INS_ACC3OFFS_Z 0.000
INS_ACC3SCAL_X 1.000
INS_ACC3SCAL_Y 1.000
INS_ACC3SCAL_Z 1.000
""".splitlines()


def test_stock_parameters_pass_the_calibration_rule_with_two_accels():
    d = diagnose_accel_calibration(parse_parm_lines(COPTER_PARM))
    assert d.ok and d.accel_count == 2 and d.problems == []
    assert d.consistency_wait_autopilot_s == 10.0   # "Accels inconsistent" until 10 s of autopilot time


def test_local_enable_mask_edit_reproduces_the_phase2c_refusal():
    params = parse_parm_lines(COPTER_PARM)
    params["INS_ENABLE_MASK"] = 1.0                 # the workspace's local edit
    d = diagnose_accel_calibration(params)
    assert not d.ok and d.accel_count == 1 and "slot 2 unused" in d.problems[0]


def test_phase2c_runtime_correction_is_explained_by_the_same_rule():
    params = parse_parm_lines(COPTER_PARM)
    params["INS_ENABLE_MASK"] = 1.0
    params.update({f"INS_ACC2OFFS_{a}": 0.0 for a in "XYZ"})
    params.update({f"INS_ACC2SCAL_{a}": 1.0 for a in "XYZ"})
    assert diagnose_accel_calibration(params).ok


def test_uncalibrated_active_slot_is_reported():
    d = diagnose_accel_calibration({"SIM_IMU_COUNT": 1, "INS_ACCSCAL_X": 1.0})
    assert not d.ok and "INS_ACCOFFS" in d.problems[0]


def test_parm_parsing_matches_ardupilot_format():
    p = parse_parm_lines(["# comment", "A 1  # trailing", "B,2", "", "A 3", "bad"])
    assert p == {"A": 3.0, "B": 2.0}
    assert expected_accel_count({"SIM_IMU_COUNT": 3, "INS_ENABLE_MASK": 5}) == 2


@pytest.mark.skipif(not OFFICIAL_PARM.exists(), reason="official UAVSim checkout not present")
def test_official_parameter_file_contains_none_of_the_local_imu_edits():
    official = load_parm_stack([OFFICIAL_PARM])
    assert not {k for k in official if k.startswith("INS_")}, "official file must not touch INS_*"
    stacked = {**parse_parm_lines(COPTER_PARM), **official}
    assert diagnose_accel_calibration(stacked).ok


# =============================================================================
# Task 3: mission clock
# =============================================================================

class FakeSim:
    """A simulation advancing at a scripted RTF; `tick` moves wall time."""

    def __init__(self, rtf=1.0):
        self.wall, self.sim, self.rtf = 0.0, 50.0, rtf

    def tick(self, wall_s, rtf=None):
        if rtf is not None:
            self.rtf = rtf
        self.wall += wall_s
        self.sim += wall_s * self.rtf

    def clock(self, **kw):
        c = MissionClock(sim_source=lambda: self.sim, wall_source=lambda: self.wall, **kw)
        c.start()
        return c


def mission_timeline(sim, dwell_s=3.0, deadline_s=20.0, step=0.1, max_wall=2000.0):
    """Simplified mission: dwell from T+5, deadline; returns (mission-time events, wall used)."""
    c = sim.clock()
    dwell_start = None
    dwell_done = deadline_at = None
    while sim.wall < max_wall:
        sim.tick(step)
        c.update()
        t = c.sim_elapsed_s
        if t >= 5.0 and dwell_start is None:
            dwell_start = t
        if dwell_start is not None and dwell_done is None and t - dwell_start >= dwell_s:
            dwell_done = t
        if t >= deadline_s:
            deadline_at = t
            break
    return dwell_start, dwell_done, deadline_at, sim.wall


@pytest.mark.parametrize("rtf", [1.0, 0.5, 0.2])
def test_mission_time_is_independent_of_rtf(rtf):
    start, done, deadline, wall = mission_timeline(FakeSim(rtf))
    assert start == pytest.approx(5.0, abs=rtf * 0.2)
    assert done - start == pytest.approx(3.0, abs=rtf * 0.2)
    assert deadline == pytest.approx(20.0, abs=rtf * 0.2)
    assert wall == pytest.approx(20.0 / rtf, rel=0.02)


def test_same_mission_conditions_give_equivalent_times_across_rtf():
    results = [mission_timeline(FakeSim(r)) for r in (1.0, 0.5, 0.2)]
    for a, b in zip(results, results[1:]):
        assert a[1] - a[0] == pytest.approx(b[1] - b[0], abs=0.2)
        assert a[2] == pytest.approx(b[2], abs=0.2)


def test_changing_rtf_does_not_distort_mission_time():
    sim = FakeSim(1.0)
    c = sim.clock()
    credited = 0.0
    for wall_s, rtf in [(10.0, 1.0), (10.0, 0.5), (20.0, 0.2), (10.0, 0.9)]:
        sim.tick(wall_s, rtf)
        credited += wall_s * rtf
        c.update()
    assert c.sim_elapsed_s == pytest.approx(credited)     # 10 + 5 + 4 + 9 = 28, not 50
    assert c.wall_elapsed_s == pytest.approx(50.0)
    assert c.rtf_min == pytest.approx(0.2) and c.rtf_max == pytest.approx(1.0)
    assert c.rtf_mean == pytest.approx(28.0 / 50.0)


def test_rtf_mean_excludes_wall_time_after_the_last_update():
    # Found live in session 1: shutdown time after the loop ended gave mean 0.058 below min 0.083.
    sim = FakeSim(0.2)
    c = sim.clock()
    for _ in range(10):
        sim.tick(1.0)
        c.update()
    sim.tick(100.0, rtf=0.0)     # shutdown: no further update()
    assert c.rtf_mean == pytest.approx(0.2)
    assert c.rtf_min <= c.rtf_mean <= c.rtf_max


def test_paused_simulation_freezes_mission_time_but_not_hang_detection():
    sim = FakeSim(1.0)
    c = sim.clock(stall_after_wall_s=10.0)
    sim.tick(5.0)
    c.update()
    frozen = c.sim_elapsed_s
    assert not c.is_stalled
    for _ in range(30):
        sim.tick(1.0, rtf=0.0)
        c.update()
    assert c.sim_elapsed_s == frozen
    assert c.wall_elapsed_s == pytest.approx(35.0)
    assert c.is_stalled and c.stalled_for_wall_s == pytest.approx(30.0) and c.stall_events == 1
    sim.tick(1.0, rtf=1.0)
    c.update()
    assert not c.is_stalled and c.sim_elapsed_s == pytest.approx(frozen + 1.0)
    for _ in range(12):                                   # a second stall is a second event
        sim.tick(1.0, rtf=0.0)
        c.update()
    assert c.stall_events == 2


def test_silent_source_is_a_stall_and_first_sample_credits_no_time():
    wall = [0.0]
    sample = [None]
    c = MissionClock(sim_source=lambda: sample[0], wall_source=lambda: wall[0], stall_after_wall_s=5.0)
    c.start()
    wall[0] = 6.0
    c.update()
    assert c.is_stalled and c.sim_elapsed_s == 0.0
    sample[0] = 1000.0                                    # boot time 1000 s is not 1000 s of mission
    wall[0] = 7.0
    c.update()
    assert c.sim_elapsed_s == 0.0 and not c.is_stalled


def test_autopilot_reboot_never_rewinds_mission_time():
    sim = FakeSim(1.0)
    c = sim.clock()
    sim.tick(10.0)
    c.update()
    sim.sim = 2.0                                         # time_boot_ms restarted
    sim.tick(1.0)
    c.update()
    assert c.sim_elapsed_s == pytest.approx(10.0) and c.source_restarts == 1
    sim.tick(1.0)
    c.update()
    assert c.sim_elapsed_s == pytest.approx(11.0)


def test_wall_mode_is_legacy_identity():
    wall = [10.0]
    c = MissionClock(wall_source=lambda: wall[0])
    c.start()
    wall[0] = 25.0
    c.update()
    assert c.sim_elapsed_s == 15.0 and c.source_name == "wall_clock" and c.stalled_for_wall_s == 0.0


@pytest.mark.parametrize("rtf", [1.0, 0.5, 0.2])
def test_endurance_model_burn_depends_on_sim_time_only(rtf):
    model = SimEnduranceModel(max_flight_time_s=1200.0)
    sim = 100.0
    model.update(sim, airborne=True)
    for _ in range(int(600 / rtf)):                       # 600 airborne simulated seconds
        sim += rtf
        model.update(sim, airborne=True)
    assert model.remaining_pct == pytest.approx(50.0, abs=0.2)


def test_endurance_model_ignores_ground_time_pause_and_clock_restart():
    model = SimEnduranceModel(1200.0)
    model.update(0.0, False)
    model.update(100.0, False)
    assert model.remaining_pct == 100.0
    model.update(112.0, True)
    assert model.remaining_pct == pytest.approx(99.0)
    model.update(112.0, True)                             # paused
    model.update(None, True)                              # no data
    model.update(5.0, True)                               # reboot
    assert model.remaining_pct == pytest.approx(99.0)


@pytest.mark.parametrize("reported,model,expected", [
    (100.0, 80.0, 80.0),          # the observed flat-lined SITL battery cannot hide consumption
    (30.0, 80.0, 30.0),           # a genuine low reading wins
    (float("nan"), 80.0, 80.0),
    (None, 80.0, 80.0),
    (-1.0, 80.0, 80.0),
    (140.0, 80.0, 80.0),
])
def test_effective_battery_never_trusts_invalid_or_higher_values(reported, model, expected):
    assert effective_battery_pct(reported, model) == expected


def test_backend_state_battery_uses_sim_endurance_and_rts_sees_it():
    fake = ConfigFakeAdapter(None)
    fake.autopilot_time_s = 100.0
    fake.telemetry.armed, fake.telemetry.relative_altitude_m = True, 20.0
    fake.telemetry.battery_percentage = 100.0
    backend = AsyncArduPilotBackend(make_vehicle(), interface=fake, max_flight_time_s=1000.0)
    backend._sync_state()
    fake.autopilot_time_s = 900.0
    backend._sync_state()
    assert backend.state.battery_percentage == pytest.approx(20.0)
    assert fake.modelled_battery_pct == pytest.approx(20.0)
    assert fake.telemetry.battery_percentage == 100.0     # raw report preserved


def test_battery_rth_timeout_runs_on_the_clock_it_is_given():
    # The orchestrator passes simulation time, so 180 s means 180 simulated seconds at any RTF.
    mon = BatterySafetyMonitor()
    mon.register_uav("u", home_pos=(0, 0, 0), now_s=0.0)
    mon.update_telemetry("u", 18.0, now_s=10.0)
    assert mon.evaluate_uav("u", (500, 0, 20), now_s=10.0)[0] == BatterySafetyState.RTH_REQUESTED
    mon.mark_rth_in_progress("u")
    mon.update_telemetry("u", 18.0, now_s=100.0)
    assert mon.evaluate_uav("u", (400, 0, 20), now_s=100.0)[0] == BatterySafetyState.RTH_IN_PROGRESS
    mon.update_telemetry("u", 18.0, now_s=200.0)
    assert mon.evaluate_uav("u", (300, 0, 20), now_s=200.0)[0] == BatterySafetyState.RTH_FAILED


class TakeoffSimAdapter(ArduPilotFlightInterface):
    """Real takeoff loop on a scripted autopilot clock; the vehicle never reaches altitude."""

    def __init__(self, sim_rate=1.0):
        super().__init__(uav_id="t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999")
        self._conn = FakeConn()
        self._telemetry.armed = True
        self._telemetry.flight_mode = "GUIDED"
        self.sim_rate = sim_rate
        self.autopilot_time_s = 0.0

    def poll_telemetry(self, timeout_s=0.1):
        self.autopilot_time_s += self.sim_rate * 0.02
        self._rx_monotonic["position"] = time.monotonic()
        return self._telemetry

    def _sleep(self, seconds):
        time.sleep(0.001)


def test_takeoff_wait_is_bounded_in_autopilot_time_not_wall_time():
    iface = TakeoffSimAdapter(sim_rate=10.0)
    t0 = time.monotonic()
    assert iface.takeoff(20.0, timeout_s=60.0, sim_budget_s=2.0) is False
    assert time.monotonic() - t0 < 5.0 and iface.autopilot_time_s >= 2.0


def test_takeoff_wait_ends_when_the_autopilot_clock_stops_sending(monkeypatch):
    import uavx.flight.ardupilot_interface as mod
    monkeypatch.setattr(mod, "TAKEOFF_LINK_STALL_WALL_S", 0.05)
    iface = TakeoffSimAdapter(sim_rate=0.0)
    iface.poll_telemetry = lambda timeout_s=0.1: iface._telemetry
    iface._rx_monotonic["position"] = time.monotonic() - 1.0
    t0 = time.monotonic()
    assert iface.takeoff(20.0, timeout_s=60.0, sim_budget_s=30.0) is False
    assert time.monotonic() - t0 < 5.0


# =============================================================================
# Task 4: failsafe policy (mocked telemetry and fault injection)
# =============================================================================

def inputs(**overrides):
    base = dict(wall_s=0.0, sim_s=0.0, airborne=True, armed=True, mode="GUIDED", link_age_wall_s=0.5, gps_fix=6,
                gps_age_wall_s=0.5, battery_pct=80.0, battery_age_wall_s=0.5, rts_active=False,
                distance_to_target_m=None)
    base.update(overrides)
    return FailsafeInputs(**base)


def test_nominal_flight_takes_no_action():
    decision = FailsafeSupervisor().evaluate(inputs())
    assert decision.action == FailsafeAction.CONTINUE and decision.events == []


def test_failsafe_does_nothing_on_the_ground():
    d = FailsafeSupervisor().evaluate(inputs(armed=False, airborne=False, link_age_wall_s=500.0, mode="STABILIZE"))
    assert d.action == FailsafeAction.CONTINUE


def test_low_rtf_message_spacing_is_not_link_degradation():
    # 4 Hz of simulated time at the measured RTF 0.155 is one message every 1.6 s of wall time.
    assert FailsafeSupervisor().evaluate(inputs(link_age_wall_s=1.6)).events == []


def test_transient_link_loss_suspends_then_resumes_without_returning():
    s = FailsafeSupervisor()
    assert FailsafeEvent.LINK_DEGRADED in s.evaluate(inputs(link_age_wall_s=6.0)).events
    d = s.evaluate(inputs(link_age_wall_s=20.0))
    assert FailsafeEvent.LINK_LOST in d.events and d.action == FailsafeAction.SUSPEND_GUIDANCE
    d = s.evaluate(inputs(link_age_wall_s=0.5))
    assert FailsafeEvent.LINK_RECOVERED in d.events and d.action == FailsafeAction.CONTINUE


def test_total_isolation_commands_nothing_and_returns_only_after_recovery():
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(link_age_wall_s=120.0))
    assert FailsafeEvent.TOTAL_ISOLATION in d.events and d.action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(link_age_wall_s=600.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    d = s.evaluate(inputs(link_age_wall_s=0.5))
    assert FailsafeEvent.ISOLATION_RECOVERED in d.events and d.action == FailsafeAction.RETURN_TO_SPAWN
    # latched: the return is requested exactly once
    assert s.evaluate(inputs(link_age_wall_s=120.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(link_age_wall_s=0.5)).action != FailsafeAction.RETURN_TO_SPAWN


def test_isolation_state_survives_a_partial_recovery():
    s = FailsafeSupervisor()
    s.evaluate(inputs(link_age_wall_s=70.0))
    assert s.evaluate(inputs(link_age_wall_s=20.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(link_age_wall_s=7.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(link_age_wall_s=0.5)).action == FailsafeAction.RETURN_TO_SPAWN


def test_operator_takeover_is_latched_and_never_overridden():
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(mode="LAND"))
    assert FailsafeEvent.OPERATOR_TAKEOVER in d.events and d.action == FailsafeAction.OPERATOR_TAKEOVER
    assert s.operator_latched
    d = s.evaluate(inputs(mode="GUIDED"))    # switching back does not silently restart the mission
    assert d.action == FailsafeAction.OPERATOR_TAKEOVER and d.events == []


def test_our_own_landing_is_not_mistaken_for_a_takeover():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(mode="LAND", rts_active=True)).action == FailsafeAction.CONTINUE
    assert not s.operator_latched


@pytest.mark.parametrize("mode", ["RTL", "SMART_RTL"])
def test_autopilot_native_rtl_is_reported_and_nothing_is_commanded(mode):
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(mode=mode))
    assert FailsafeEvent.NATIVE_RTL_ACTIVE in d.events and d.action == FailsafeAction.OPERATOR_TAKEOVER
    assert not any(a.value == "RTL" for a in FailsafeAction)
    assert s.evaluate(inputs(mode=mode)).events == []     # alerted once


def test_gps_loss_holds_once_never_transits_and_alerts_after_the_sim_window():
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(gps_fix=1, sim_s=10.0))
    assert FailsafeEvent.GPS_LOST in d.events and d.action == FailsafeAction.HOLD_POSITION
    assert s.evaluate(inputs(gps_fix=1, sim_s=20.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    d = s.evaluate(inputs(gps_fix=1, sim_s=41.0))
    assert FailsafeEvent.GPS_HOLD_EXPIRED in d.events and d.action == FailsafeAction.SUSPEND_GUIDANCE


def test_gps_telemetry_that_stops_is_treated_as_lost():
    d = FailsafeSupervisor().evaluate(inputs(gps_fix=6, gps_age_wall_s=45.0))
    assert FailsafeEvent.GPS_LOST in d.events
    assert FailsafeEvent.GPS_LOST in FailsafeSupervisor().evaluate(inputs(gps_age_wall_s=None)).events


def test_gps_hold_window_uses_sim_time_so_a_slow_simulation_does_not_trip_it():
    s = FailsafeSupervisor()
    s.evaluate(inputs(gps_fix=1, sim_s=0.0, wall_s=0.0))
    d = s.evaluate(inputs(gps_fix=1, sim_s=5.0, wall_s=500.0))    # RTF 0.01
    assert FailsafeEvent.GPS_HOLD_EXPIRED not in d.events


def test_gps_recovery_needs_a_stable_window_before_resuming():
    s = FailsafeSupervisor()
    s.evaluate(inputs(gps_fix=0, sim_s=0.0))
    assert s.evaluate(inputs(gps_fix=6, sim_s=1.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(gps_fix=0, sim_s=2.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    assert s.evaluate(inputs(gps_fix=6, sim_s=3.0)).action == FailsafeAction.SUSPEND_GUIDANCE
    d = s.evaluate(inputs(gps_fix=6, sim_s=8.5))
    assert FailsafeEvent.GPS_RECOVERED in d.events and d.action == FailsafeAction.CONTINUE


def test_gps_loss_with_low_battery_does_not_hold_indefinitely():
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(gps_fix=1, battery_pct=15.0))
    assert FailsafeEvent.GPS_LOST_LOW_BATTERY in d.events and d.action == FailsafeAction.LAND_IF_OPEN_GROUND
    assert s.evaluate(inputs(gps_fix=1, battery_pct=15.0)).action != FailsafeAction.LAND_IF_OPEN_GROUND


def test_stale_battery_telemetry_alerts_once_and_keeps_flying():
    s = FailsafeSupervisor()
    d = s.evaluate(inputs(battery_age_wall_s=60.0))
    assert FailsafeEvent.BATTERY_TELEMETRY_STALE in d.events and d.action == FailsafeAction.CONTINUE
    assert s.evaluate(inputs(battery_age_wall_s=70.0)).events == []
    assert FailsafeEvent.BATTERY_TELEMETRY_STALE in FailsafeSupervisor().evaluate(inputs(battery_age_wall_s=None)).events


def test_navigation_stall_returns_once_in_sim_time():
    s = FailsafeSupervisor()
    assert s.evaluate(inputs(distance_to_target_m=50.0, sim_s=0.0)).action == FailsafeAction.CONTINUE
    assert s.evaluate(inputs(distance_to_target_m=50.0, sim_s=59.0, wall_s=5000.0)).action == FailsafeAction.CONTINUE
    d = s.evaluate(inputs(distance_to_target_m=50.0, sim_s=61.0))
    assert FailsafeEvent.NAV_STALLED in d.events and d.action == FailsafeAction.RETURN_TO_SPAWN
    assert s.evaluate(inputs(distance_to_target_m=50.0, sim_s=200.0)).action == FailsafeAction.CONTINUE


def test_navigation_progress_resets_the_window():
    s = FailsafeSupervisor()
    for k in range(10):
        d = s.evaluate(inputs(distance_to_target_m=100.0 - 5.0 * k, sim_s=20.0 * k))
        assert d.action == FailsafeAction.CONTINUE


class LandFakeAdapter(ConfigFakeAdapter):
    def __init__(self, xy, received=True):
        super().__init__(None)
        self.telemetry.local_x_m, self.telemetry.local_y_m = xy
        self.position_received = received
        self.modes = []

    def set_mode(self, mode, timeout_s=15.0):
        self.modes.append(mode)
        return True


ZONE = SafeLandingZone(min_x=-365.0, max_x=-260.0, min_y=-250.0, max_y=250.0)


def test_failsafe_landing_only_on_confirmed_open_ground():
    over_open = LandFakeAdapter((-300.0, 0.0))
    backend = AsyncArduPilotBackend(make_vehicle(), interface=over_open, safe_landing_zone=ZONE)
    assert asyncio.run(backend.land_if_open_ground()) is True and over_open.modes == ["LAND"]
    assert backend.rts_requested is True


@pytest.mark.parametrize("xy,received,zone", [
    ((0.0, 0.0), True, ZONE),           # over the forest
    ((-300.0, 0.0), False, ZONE),       # position never confirmed
    ((-300.0, 0.0), True, None),        # no zone: never an off-pad landing
], ids=["forest", "unconfirmed", "no_zone"])
def test_failsafe_landing_refused_on_unknown_terrain(xy, received, zone):
    fake = LandFakeAdapter(xy, received)
    backend = AsyncArduPilotBackend(make_vehicle(), interface=fake, safe_landing_zone=zone)
    assert asyncio.run(backend.land_if_open_ground()) is False and fake.modes == []


def test_backend_land_never_disarms_on_timeout_real_adapter(monkeypatch):
    conn = FakeConn()
    iface = adapter(conn)
    iface._telemetry.armed = True
    iface._telemetry.relative_altitude_m = 15.0
    monkeypatch.setattr(iface, "set_mode", lambda *a, **k: True)
    assert iface.land(timeout_s=0.05, disarm_on_timeout=False) is False
    assert not [m for m in conn.sent if m[0] == "command" and m[1] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]


# =============================================================================
# Task 3 + 4: orchestrator end to end, on a fake autopilot with its own simulated clock
# =============================================================================

def test_manifest():
    return {
        "schema_version": 4,
        "world": {"name": "rescue", "origin": {"latitude_deg": -35.389138, "longitude_deg": 149.219188, "elevation_m": 580.0}},
        "roi": {"size_m": [500, 500], "mission_extent_enu": [-250, 250, -250, 250]},
        "gcs": {"pose_enu": [-365.0, 0.0, 0.0, 0, 0, 0], "pads": 24},
        "targets": {"roi_count": 10},
        "vehicles": [{"name": "v", "sysid": 1, "index": 0, "backend": "ardupilot",
                      "spawn": {"enu": [-356.0, -15.0, 0.195, 0, 0, 0.04]},
                      "endpoints": {"mavlink": "udp:127.0.0.1:15999"}}],
    }


test_manifest.__test__ = False


class SimBackend:
    """Kinematic AsyncArduPilotBackend stand-in whose clock runs at `sim_rate` sim seconds per wall second."""
    instances = []
    sim_rate = 20.0
    takeoff_ok = True
    script = None      # fn(backend, sim_elapsed) for fault injection

    def __init__(self, vehicle, uav_id, return_alt_m, max_altitude_m, max_speed_mps, safe_landing_zone=None,
                 speed_tolerance_mps=0.0, speed_margin_mps=0.0, max_flight_time_s=1200.0,
                 predictive_warn=False):
        self.uav_id = uav_id
        self.state = UAVTelemetryState(uav_id=uav_id)
        self.state.local_x_m, self.state.local_y_m = -356.0, -15.0
        self.rts_requested = False
        self.rts_outcome = None
        self._rts_task = None
        self.last_error = None
        self.mission_target_enu = None
        self.commands = []
        self.tracker = SpeedComplianceTracker(max_speed_mps, speed_tolerance_mps, max_speed_mps - speed_margin_mps)
        self.t0_wall = None
        self.t0_sim = 100.0
        self.frozen_sim = None
        self.ages = {"position": 0.1, "gps": 0.1, "battery": 0.1}
        self.state.gps_fix_type = "FIX_6"
        self.speed = 4.8
        self.battery_override = None
        self.loop_task = None
        SimBackend.instances.append(self)

    @property
    def sim_time_s(self):
        if self.frozen_sim is not None:
            return self.frozen_sim
        if self.t0_wall is None:
            return self.t0_sim
        return self.t0_sim + (time.monotonic() - self.t0_wall) * SimBackend.sim_rate

    def rx_age_s(self, kind):
        return self.ages.get(kind)

    def speed_report(self):
        return self.tracker.report()

    speed_governor_status = "ACTIVE"

    async def connect(self, timeout_s=30.0):
        self.state.connected = True
        return True

    async def _physics(self):
        last = self.sim_time_s
        while True:
            await asyncio.sleep(0.01)
            now = self.sim_time_s
            dt = now - last
            last = now
            if SimBackend.script:
                SimBackend.script(self, now - self.t0_sim)
            s = self.state
            s.battery_percentage = self.battery_override if self.battery_override is not None else s.battery_percentage
            target = self.mission_target_enu
            if target and s.flight_mode == "GUIDED" and dt > 0:
                dx, dy = target[0] - s.local_x_m, target[1] - s.local_y_m
                d = math.hypot(dx, dy)
                step = min(d, self.speed * dt)
                if d > 1e-6:
                    s.local_x_m += dx / d * step
                    s.local_y_m += dy / d * step
                s.ground_speed_m_s = self.speed if d > 0.5 else 0.0
                s.velocity_ned = (s.ground_speed_m_s, 0.0, 0.0)
            else:
                s.ground_speed_m_s = 0.0
                s.velocity_ned = (0.0, 0.0, 0.0)
            if dt > 0:
                self.tracker.add(now, s.ground_speed_m_s, 0.0, 0.0)

    async def takeoff(self, altitude_m=15.0):
        self.commands.append("takeoff")
        if not SimBackend.takeoff_ok:
            self.last_error = "arm refused"
            return False
        s = self.state
        s.armed, s.in_air, s.flight_mode = True, True, "GUIDED"
        s.relative_altitude_m = s.local_z_m = altitude_m
        self.t0_wall = time.monotonic()
        self.loop_task = asyncio.create_task(self._physics())
        return True

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        if self.rts_requested or self.state.flight_mode != "GUIDED":
            return False
        self.commands.append("goto")
        e, n = gps_to_local_xy(lat, lon)
        self.mission_target_enu = (e, n, alt)
        return True

    async def hold(self):
        self.commands.append("hold")
        self.mission_target_enu = None
        return True

    async def _rts(self):
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        self.rts_outcome = RtsResult(RtsOutcome.LANDED_AT_SPAWN, "fake")
        return True

    async def return_to_launch(self):
        self.commands.append("return_to_launch")
        self.rts_requested = True
        if self._rts_task is None:
            self._rts_task = asyncio.create_task(self._rts())
        return True

    async def return_to_spawn(self):
        self.commands.append("return_to_spawn")
        await self.return_to_launch()
        return await self._rts_task

    async def land_if_open_ground(self):
        self.commands.append("land_if_open_ground")
        return False

    async def disconnect(self):
        self.commands.append("disconnect")
        if self.loop_task:
            self.loop_task.cancel()
            await asyncio.gather(self.loop_task, return_exceptions=True)


@pytest.fixture
def sim_backend(monkeypatch):
    SimBackend.instances, SimBackend.sim_rate, SimBackend.takeoff_ok, SimBackend.script = [], 20.0, True, None
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", SimBackend)
    return SimBackend


def run_sim_mission(tmp_path, max_duration=120.0, wall_timeout=30.0, stall_abort=120.0):
    cfg = load_mission_config(VALIDATION_CONFIG)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.flight_backend.sim_stall_abort_wall_s = stall_abort
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             flight_backend="ardupilot", uavsim_manifest=test_manifest(), uavsim_vehicle="v")
    summary = asyncio.run(orch.run(max_duration_s=max_duration, wall_clock_timeout_s=wall_timeout))
    return orch, summary, SimBackend.instances[0]


@pytest.mark.parametrize("sim_rate", [4.0, 16.0], ids=["slower", "faster"])
def test_full_mission_mission_time_is_independent_of_host_speed(tmp_path, sim_backend, sim_rate):
    sim_backend.sim_rate = sim_rate
    orch, summary, backend = run_sim_mission(tmp_path)
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    assert summary.mission_clock_source == "autopilot_time_boot_ms"
    # Two legs of ~39 m and ~34 m at 4.8 m/s plus two 3 s dwells and the 4 s flush: about 25 simulated s.
    assert summary.mission_elapsed_time_s == pytest.approx(25.0, abs=6.0)
    assert summary.sim_mission_duration_s == pytest.approx(summary.mission_elapsed_time_s, abs=0.5)
    assert summary.wall_clock_duration_s < summary.mission_elapsed_time_s
    assert summary.rtf_mean == pytest.approx(sim_rate, rel=0.5)
    assert summary.safety_compliance == "COMPLIANT"
    assert summary.speed_commanded_mps == pytest.approx(4.8)
    assert summary.rts_outcome == "LANDED_AT_SPAWN"


def test_recorded_overspeed_cannot_produce_a_clean_summary_or_milestone(tmp_path, sim_backend):
    def overspeed(b, sim):
        b.speed = 9.5
    sim_backend.script = overspeed
    orch, summary, backend = run_sim_mission(tmp_path)
    assert summary.speed_violation_count > 0 and summary.total_safety_violations > 0
    assert summary.safety_compliance == "VIOLATIONS_RECORDED"
    assert summary.max_speed_recorded_mps == pytest.approx(9.5)
    milestones = (Path(orch.flight_logger.run_dir) / "milestones.log").read_text(encoding="utf-8")
    assert "Zero safety violations" not in milestones
    verified = json.loads((Path(orch.flight_logger.run_dir) / "verified_metrics_report.json").read_text(encoding="utf-8"))
    assert verified["safety_compliance"] == "VIOLATIONS_RECORDED" and verified["speed_violations"] > 0


def test_paused_simulation_is_detected_and_ends_the_mission(tmp_path, sim_backend):
    def pause(b, sim):
        if sim > 2.0 and b.frozen_sim is None:
            b.frozen_sim = b.sim_time_s
    sim_backend.script = pause
    t0 = time.monotonic()
    orch, summary, backend = run_sim_mission(tmp_path, stall_abort=1.0)
    assert summary.termination_reason == "SIM_CLOCK_STALLED"
    assert time.monotonic() - t0 < 15.0
    assert summary.sim_stall_events == 1
    assert summary.mission_elapsed_time_s < 4.0 < 5.0   # mission time froze; it did not keep counting


def test_wall_watchdog_still_fires_when_mission_time_is_slow(tmp_path, sim_backend):
    sim_backend.sim_rate = 0.5
    orch, summary, backend = run_sim_mission(tmp_path, wall_timeout=1.0)
    assert summary.termination_reason == "WALL_CLOCK_WATCHDOG_EXPIRED"
    assert summary.mission_elapsed_time_s < 1.0


def test_mission_deadline_uses_sim_time_at_low_rtf(tmp_path, sim_backend):
    sim_backend.sim_rate = 2.0
    orch, summary, backend = run_sim_mission(tmp_path, max_duration=3.0, wall_timeout=30.0)
    assert summary.termination_reason == "MISSION_DURATION_CEILING_REACHED"
    assert summary.mission_elapsed_time_s == pytest.approx(3.0, abs=0.6)
    assert summary.wall_clock_duration_s >= 1.2      # 3 sim s at 2x take 1.5 s of wall time, not 3


def test_failed_takeoff_ends_before_any_mission_command(tmp_path, sim_backend):
    sim_backend.takeoff_ok = False
    orch, summary, backend = run_sim_mission(tmp_path)
    assert summary.termination_reason == "TAKEOFF_FAILED"
    assert "goto" not in backend.commands and "hold" not in backend.commands


def test_operator_takeover_stops_all_commands_and_starts_no_return(tmp_path, sim_backend):
    def operator(b, sim):
        if sim > 2.0:
            b.state.flight_mode = "LAND"
    sim_backend.script = operator
    orch, summary, backend = run_sim_mission(tmp_path)
    assert summary.termination_reason == "OPERATOR_TAKEOVER"
    assert "OPERATOR_TAKEOVER" in summary.failsafe_events
    assert "return_to_spawn" not in backend.commands and "return_to_launch" not in backend.commands


def test_critical_battery_jump_triggers_exactly_one_guarded_return(tmp_path, sim_backend):
    # A reading that goes straight below 10% skips RTH_REQUESTED in the monitor.
    def drop(b, sim):
        if sim > 2.0:
            b.battery_override = 8.0
    sim_backend.script = drop
    orch, summary, backend = run_sim_mission(tmp_path)
    assert backend.commands.count("return_to_launch") >= 1
    assert summary.termination_reason == "RETURN_TO_SPAWN_COMPLETE"
    assert summary.rts_outcome == "LANDED_AT_SPAWN"


def test_navigation_stall_ends_in_guarded_return(tmp_path, sim_backend):
    def stuck(b, sim):
        b.speed = 0.0
    sim_backend.script = stuck
    sim_backend.sim_rate = 40.0
    orch, summary, backend = run_sim_mission(tmp_path)
    assert "NAV_STALLED" in summary.failsafe_events
    assert summary.termination_reason == "RETURN_TO_SPAWN_COMPLETE"


def test_gps_loss_suspends_mission_guidance(tmp_path, sim_backend):
    def gps(b, sim):
        if sim > 1.0:
            b.state.gps_fix_type = "FIX_1"
    sim_backend.script = gps
    orch, summary, backend = run_sim_mission(tmp_path, max_duration=6.0)
    assert "GPS_LOST" in summary.failsafe_events and "hold" in backend.commands
    assert summary.completed_pois == 0      # never resumed transit on an unconfirmed position


def test_link_loss_during_flight_suspends_guidance_and_is_reported(tmp_path, sim_backend):
    def link(b, sim):
        b.ages["position"] = 20.0 if sim > 1.0 else 0.1
    sim_backend.script = link
    orch, summary, backend = run_sim_mission(tmp_path, max_duration=4.0)
    assert "LINK_LOST" in summary.failsafe_events
    assert summary.completed_pois == 0


def test_operator_latch_clears_only_after_confirmed_own_pad_landing():
    supervisor = FailsafeSupervisor()
    assert supervisor.evaluate(inputs(mode='LOITER')).action == FailsafeAction.OPERATOR_TAKEOVER
    supervisor.evaluate(inputs(armed=False, airborne=False))
    assert supervisor.operator_latched
    supervisor.evaluate(inputs(armed=False, airborne=False, confirmed_own_pad_landing=True))
    assert not supervisor.operator_latched
    assert supervisor.evaluate(inputs()).action == FailsafeAction.CONTINUE
