"""Phase 2F-1b2: two-UAV short-hop profile, launch-gate abort fix, per-vehicle MAVLink isolation diagnostics. Mocked."""

import asyncio
import json
from dataclasses import asdict
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.fleet_safety import ShortHop
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_multi_uav import FleetFakeBackend, _Conn, _hb, fleet_fake, fleet_manifest  # noqa: F401

HOP_YAML = "config/uavsim_2uav_short_hop.yaml"


class HopFake(FleetFakeBackend):
    """Flies instantly to commanded positions; simulated time advances 0.5 s per read; returns land and disarm."""
    frozen_sysids = set()
    recovery_order = []

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self.state.gps_fix_type = "FIX_3"
        self.state.battery_percentage = 100.0
        self.state.roll_deg = self.state.pitch_deg = 0.0
        self.state.velocity_ned = (0.0, 0.0, 0.0)
        self.state.flight_mode = "GUIDED"
        self.iface.companion_heartbeats_sent = 1
        self.iface.companion_lease_ok = True
        self.iface.gcs_failsafe_active = False
        self.iface.renew_companion_lease = lambda: None
        self._sim = 100.0 + int(vehicle.sysid)
        self.return_alt_m = kw.get("return_alt_m")
        self.rts_outcome = None

    @property
    def sim_time_s(self):
        self._sim += 0.5
        self.iface.companion_heartbeats_sent += 1
        return self._sim

    @sim_time_s.setter
    def sim_time_s(self, value):
        pass

    def rx_age_s(self, kind):
        return 0.1

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        self.calls.append(("goto_location", lat, lon, alt))
        if int(self.vehicle.sysid) not in HopFake.frozen_sysids:
            self.state.local_x_m, self.state.local_y_m = gps_to_local_xy(lat, lon)
        return True

    async def return_to_spawn(self):
        self.calls.append(("return_to_spawn",))
        HopFake.recovery_order.append(self.uav_id)
        # This instant-return fake must land at the pad it claims to reach.
        # Disarming at the last search waypoint races the integrity monitor and
        # correctly looks like an unexpected off-pad landing.
        self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[:2]
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True

    async def land_if_open_ground(self):
        self.calls.append(("land_if_open_ground",))
        return True


@pytest.fixture
def hop(monkeypatch, fleet_fake):
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", HopFake)
    return HopFake


def hop_orch(tmp_path, mutate_cfg=None, **kw):
    cfg = load_mission_config(HOP_YAML)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if mutate_cfg:
        mutate_cfg(cfg)
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=2), **kw)


def calls_of(fake, name):
    return [c for c in fake.calls if c[0] == name]


# ----------------------------------------------------------------------------- short-hop mission

def test_yaml_selects_two_vehicles_layers_and_hop(hop, tmp_path):
    orch = hop_orch(tmp_path)
    assert [u.id for u in orch.config.fleet] == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"]
    assert orch.altitude_plan.altitudes == {"ardupilot_iris_gimbal_0": 20.0, "ardupilot_iris_gimbal_1": 25.0}
    assert orch.short_hop == ShortHop(hold_sim_s=10.0, leg_east_m=40.0, dwell_sim_s=20.0)
    assert orch.perception_config.camera_pipeline_enabled is False


def test_full_short_hop_each_vehicle_only_its_own_commands(hop, tmp_path):
    orch = hop_orch(tmp_path)
    summary = asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    fakes = {f.uav_id: f for f in hop.instances}
    for i, (u_id, layer) in enumerate([("ardupilot_iris_gimbal_0", 20.0), ("ardupilot_iris_gimbal_1", 25.0)]):
        f = fakes[u_id]
        assert calls_of(f, "takeoff") == [("takeoff", layer)]
        (goto,) = calls_of(f, "goto_location")                      # exactly one movement command
        x, y = gps_to_local_xy(goto[1], goto[2])
        assert (round(x, 3), round(y, 3), goto[3]) == (-316.0, -15.0 + 6.0 * i, layer)  # own pad + 40 m east, own layer
        assert calls_of(f, "return_to_spawn") == [("return_to_spawn",)]
        assert "land" not in f.names()
    assert hop.recovery_order == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"]   # lowest layer first
    diag = summary.fleet_diagnostics
    assert diag["short_hop"]["phase"] == "DONE"
    assert {u: v["outcome"] for u, v in diag["short_hop"]["legs"].items()} == {
        "ardupilot_iris_gimbal_0": "ARRIVED", "ardupilot_iris_gimbal_1": "ARRIVED"}
    assert {u: r["state"] for u, r in diag["recovery"].items()} == {
        "ardupilot_iris_gimbal_0": "LANDED", "ardupilot_iris_gimbal_1": "LANDED"}
    assert diag["launch_waves"] == [["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"]]
    json.dumps(asdict(summary), default=str)                         # serialisable for summary.json


def test_one_leg_timeout_holds_only_that_vehicle(hop, tmp_path):
    HopFake.frozen_sysids = {2}
    orch = hop_orch(tmp_path, lambda c: c.flight_backend.short_hop.update(leg_timeout_wall_s=0.3))
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_PARTIAL"
    fakes = {f.uav_id: f for f in hop.instances}
    assert "hold" in fakes["ardupilot_iris_gimbal_1"].names()
    assert "hold" not in fakes["ardupilot_iris_gimbal_0"].names()                    # the healthy vehicle is not held
    assert orch.short_hop_result["legs"]["ardupilot_iris_gimbal_1"]["outcome"] == "LEG_TIMEOUT"
    assert all(calls_of(f, "return_to_spawn") for f in fakes.values())               # both still recovered


def test_leg_outside_geofence_rejected_before_any_movement(hop, tmp_path):
    orch = hop_orch(tmp_path, lambda c: c.flight_backend.short_hop.update(leg_east_m=-55.0))
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SHORT_HOP_PLAN_REJECTED"
    assert all(not calls_of(f, "goto_location") for f in hop.instances)
    assert all(calls_of(f, "return_to_spawn") for f in hop.instances)                # airborne ones recovered


@pytest.mark.parametrize("raw, message", [({"leg_east_m": 61.0}, "exceeds"), ({"leg": 1}, "Unknown"),
                                          ({"hold_sim_s": -1}, "non-negative")])
def test_invalid_short_hop_settings(raw, message):
    with pytest.raises(ValueError, match=message):
        ShortHop.from_dict(raw)


def test_single_uav_ignores_short_hop_and_has_no_fleet_diagnostics(hop, tmp_path):
    orch = hop_orch(tmp_path, uavsim_vehicles="")                       # explicit single-UAV selection
    assert orch.short_hop is None and orch._fleet_diagnostics() is None
    assert [u.id for u in orch.config.fleet] == ["ardupilot_iris_gimbal_0"]


# ----------------------------------------------------------------------------- launch-gate abort fix

def test_preflight_failure_stops_run_before_any_guidance(hop, tmp_path, monkeypatch):
    orch = hop_orch(tmp_path, lambda c: c.flight_backend.fleet_safety.update(min_takeoff_battery_pct=101.0))
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED"              # no longer overwritten by COMPLETED
    for f in hop.instances:
        assert not calls_of(f, "takeoff") and not calls_of(f, "goto_location")


def test_launch_separation_not_confirmed_recovers_without_guidance(hop, tmp_path, monkeypatch):
    async def low_takeoff(self, altitude_m=15.0):
        self.calls.append(("takeoff", altitude_m))
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = True, True, altitude_m
        if int(self.vehicle.sysid) == 2:
            self.state.relative_altitude_m = 3.0
        return True

    async def land_but_stay_armed(self):        # failed climber never disarms: release must stay blocked
        self.calls.append(("land",))
        return True
    monkeypatch.setattr(HopFake, "takeoff", low_takeoff)
    monkeypatch.setattr(HopFake, "land", land_but_stay_armed)
    def cfg(c):
        c.flight_backend.fleet_safety.update(climb_timeout_wall_s=0.2)
        c.flight_backend.short_hop.update(recovery_confirm_wall_s=0.2)   # 2F-1c0: do not wait 120 s for the stuck one
    orch = hop_orch(tmp_path, cfg)
    asyncio.run(orch.run(max_duration_s=600.0))
    # 2F-1c0: the failed climber is still armed at 3 m, so shutdown may not report anything resembling success.
    assert orch._termination_reason == "RECOVERY_UNCONFIRMED"
    assert orch.safety_timeline["termination_before_recovery"] == "LAUNCH_SEPARATION_NOT_CONFIRMED"
    assert orch.safety_timeline["recovery_status"] == "BLOCKED"
    assert orch.safety_timeline["airborne_after_recovery"] == ["ardupilot_iris_gimbal_1"]
    for f in hop.instances:
        assert not calls_of(f, "goto_location")
    fakes = {f.uav_id: f for f in hop.instances}
    assert calls_of(fakes["ardupilot_iris_gimbal_0"], "return_to_spawn")          # airborne healthy one recovered
    assert not calls_of(fakes["ardupilot_iris_gimbal_1"], "return_to_spawn")      # isolated one is not commanded


# ----------------------------------------------------------------------------- isolation diagnostics

def _msg(sysid, comp, mtype, **fields):
    return SimpleNamespace(get_srcSystem=lambda: sysid, get_srcComponent=lambda: comp, get_type=lambda: mtype, **fields)


def _pos(sysid, comp, north):
    return _msg(sysid, comp, "LOCAL_POSITION_NED", x=north, y=1.0, z=-2.0, vx=0.0, vy=0.0, vz=0.0, time_boot_ms=5000)


def test_diagnostics_record_foreign_and_own_traffic_without_changing_acceptance(monkeypatch):
    import uavx.flight.ardupilot_interface as mod
    conn = _Conn(heartbeats=[_hb(1), _hb(2, 154), _hb(255, 190), _hb(2, 1)])
    monkeypatch.setattr(mod.mavutil, "mavlink_connection", lambda *a, **k: conn)
    iface = ArduPilotFlightInterface(uav_id="v2", sysid=2, mavlink_endpoint="udp:127.0.0.1:14660")
    assert iface.connect(timeout_s=1.0) is True
    conn.msgs = [_pos(1, 1, 99.0), _pos(2, 1, 7.0), _msg(2, 154, "MOUNT_STATUS"), _msg(255, 190, "HEARTBEAT"),
                 _pos(1, 1, 98.0)]
    t = iface.poll_telemetry(timeout_s=0.5)
    assert (t.local_y_m, t.local_x_m) == (7.0, 1.0)                     # acceptance as in 2F-1a: own sysid only
    d = iface.isolation_diagnostics()
    assert d["bound_sysid"] == 2 and d["target_system"] == 2 and d["foreign_messages_dropped"] == 3
    detail = {(e["sysid"], e["compid"], e["type"], e["reason"]): e["count"] for e in d["foreign_detail"]}
    assert detail == {(1, 1, "HEARTBEAT", "CONNECT_OTHER_SYSID"): 1,
                      (2, 154, "HEARTBEAT", "CONNECT_NON_AUTOPILOT_COMPONENT"): 1,
                      (255, 190, "HEARTBEAT", "CONNECT_OTHER_SYSID"): 1,
                      (1, 1, "LOCAL_POSITION_NED", "TELEMETRY_OTHER_SYSID"): 2,
                      (255, 190, "HEARTBEAT", "TELEMETRY_OTHER_SYSID"): 1}
    assert d["own_messages_by_component"] == {"1": 1, "154": 1}         # own gimbal traffic is legitimate, not foreign
    json.dumps(d)


def test_diagnostics_are_bounded():
    iface = ArduPilotFlightInterface(uav_id="v1", sysid=1)
    for s in range(300):
        iface._note_foreign(s % 250 + 2, 1, f"T{s}", "TELEMETRY_OTHER_SYSID")
    assert len(iface.foreign_detail) == iface.MAX_FOREIGN_KEYS + 1
    assert iface.foreign_detail[(-1, -1, "*", "OVERFLOW")] == 300 - iface.MAX_FOREIGN_KEYS
