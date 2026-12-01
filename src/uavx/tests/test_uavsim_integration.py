"""
Unit and integration tests for UAVSimEnvironmentAdapter.
Verifies dynamic manifest discovery, zero hardcoded fleet assumptions,
heartbeat timeout behavior, sysid matching, and invalid manifest error handling.
Can run both as a pytest test suite and as a standalone script.
"""

import json
import socket
import sys
import tempfile
import time
from pathlib import Path

# Add src to sys.path if not present
src_dir = str(Path(__file__).resolve().parent.parent.parent)
if src_dir not in sys.path:
    sys.path.insert(0, src_dir)

from uavx.flight.uavsim_adapter import (
    UAVSimEnvironmentAdapter,
    UAVSimVehicle,
    UAVSimManifest,
    HeartbeatCheckResult,
)


def get_sample_uavsim_manifest_dict():
    """Sample uavsim v4 manifest dictionary with 4 vehicles."""
    return {
        "schema_version": 4,
        "created": "2026-10-16T12:00:00+00:00",
        "world": {
            "name": "rescue",
            "sdf": "/path/to/rescue.sdf",
            "origin": {
                "latitude_deg": -35.389138,
                "longitude_deg": 149.219188,
                "elevation_m": 580.0
            }
        },
        "roi": {
            "id": "roi_forest",
            "centre_enu": [0.0, 0.0],
            "size_m": 500.0,
            "mission_extent_enu": [-250.0, 250.0, -250.0, 250.0]
        },
        "gcs": {
            "pose_enu": [-365.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "geo": [-35.389138, 149.215152],
            "distance_to_roi_m": 365.0,
            "standoff_m": 100.0,
            "pads": 24
        },
        "targets": {
            "roi_count": 10,
            "marker": {
                "dictionary": "DICT_4X4_50",
                "size_m": 0.4,
                "ids": [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]
            }
        },
        "vehicles": [
            {
                "name": "ardupilot_iris_gimbal_0",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 0,
                "sysid": 1,
                "spawn": {
                    "enu": [-356.0, -15.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389273, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14650",
                    "extra_out": ["127.0.0.1:14750"],
                    "gazebo": "127.0.0.1:9002"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_0"
            },
            {
                "name": "ardupilot_iris_gimbal_1",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 1,
                "sysid": 2,
                "spawn": {
                    "enu": [-356.0, -9.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389219, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_1/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14660",
                    "extra_out": ["127.0.0.1:14751"],
                    "gazebo": "127.0.0.1:9012"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_1"
            },
            {
                "name": "ardupilot_iris_gimbal_2",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 2,
                "sysid": 3,
                "spawn": {
                    "enu": [-356.0, -3.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389165, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_2/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14670",
                    "extra_out": ["127.0.0.1:14752"],
                    "gazebo": "127.0.0.1:9022"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_2"
            },
            {
                "name": "ardupilot_iris_gimbal_3",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 3,
                "sysid": 4,
                "spawn": {
                    "enu": [-356.0, 3.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389111, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_3/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14680",
                    "extra_out": ["127.0.0.1:14753"],
                    "gazebo": "127.0.0.1:9032"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_3"
            }
        ]
    }


def test_manifest_parser_valid(tmp_path=None):
    """Test loading and validating a standard uavsim manifest file."""
    if tmp_path is None:
        with tempfile.TemporaryDirectory() as td:
            test_manifest_parser_valid(Path(td))
        return

    sample_dict = get_sample_uavsim_manifest_dict()
    manifest_file = tmp_path / "manifest.json"
    manifest_file.write_text(json.dumps(sample_dict), encoding="utf-8")

    adapter = UAVSimEnvironmentAdapter()
    manifest = adapter.load_manifest(manifest_file)

    assert manifest.schema_version == 4
    assert manifest.world_name == "rescue"
    assert manifest.vehicle_count == 4
    assert len(adapter.discover_vehicles()) == 4

    endpoints = adapter.get_vehicle_endpoints()
    assert endpoints["ardupilot_iris_gimbal_0"] == "udp:127.0.0.1:14650"
    assert endpoints["ardupilot_iris_gimbal_1"] == "udp:127.0.0.1:14660"
    assert endpoints["ardupilot_iris_gimbal_2"] == "udp:127.0.0.1:14670"
    assert endpoints["ardupilot_iris_gimbal_3"] == "udp:127.0.0.1:14680"


def test_zero_hardcoded_fleet_assumptions():
    """Verify adapter handles arbitrary dynamic fleet sizes without hardcoding."""
    adapter = UAVSimEnvironmentAdapter()

    for count in [1, 2, 6, 8, 12]:
        vehicles = []
        for i in range(count):
            vehicles.append({
                "name": f"custom_drone_{i}",
                "sysid": 100 + i,
                "endpoints": {"mavlink": f"udp:192.168.1.10:{20000 + i * 10}"},
                "spawn": {"enu": [float(i * 10), 0.0, 1.5]},
                "capabilities": {"camera": {"ros_topic": f"/custom_drone_{i}/cam"}},
            })
        dynamic_manifest = {
            "world": {"name": f"world_{count}"},
            "vehicles": vehicles
        }

        manifest = adapter.load_manifest(dynamic_manifest)
        assert manifest.vehicle_count == count
        discovered = adapter.discover_vehicles()
        assert len(discovered) == count
        assert discovered[-1].sysid == 100 + count - 1
        assert discovered[-1].mavlink_endpoint == f"udp:192.168.1.10:{20000 + (count - 1) * 10}"
        assert discovered[-1].spawn_enu == (float((count - 1) * 10), 0.0, 1.5)


def test_dynamic_parsing_vehicle_details():
    """Verify detailed vehicle attribute extraction: ENU, Geo, camera topic, extra_out."""
    adapter = UAVSimEnvironmentAdapter()
    sample_dict = get_sample_uavsim_manifest_dict()
    adapter.load_manifest(sample_dict)
    vehicles = adapter.discover_vehicles()

    v0 = vehicles[0]
    assert v0.name == "ardupilot_iris_gimbal_0"
    assert v0.sysid == 1
    assert v0.spawn_enu == (-356.0, -15.0, 0.1)
    assert v0.spawn_geo == (-35.389273, 149.215251)
    assert v0.camera_ros_topic == "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
    assert v0.extra_endpoints == ["127.0.0.1:14750"]


def test_missing_and_invalid_manifest_handling(tmp_path=None):
    """Verify proper exceptions on missing files, malformed JSON, and missing keys."""
    if tmp_path is None:
        with tempfile.TemporaryDirectory() as td:
            test_missing_and_invalid_manifest_handling(Path(td))
        return

    adapter = UAVSimEnvironmentAdapter()

    # Non-existent file
    try:
        adapter.load_manifest(tmp_path / "non_existent.json")
        assert False, "Should have raised FileNotFoundError"
    except FileNotFoundError:
        pass

    # Malformed JSON
    bad_json_file = tmp_path / "bad.json"
    bad_json_file.write_text("{ unquoted_key: 123 ", encoding="utf-8")
    try:
        adapter.load_manifest(bad_json_file)
        assert False, "Should have raised ValueError"
    except ValueError:
        pass

    # Missing vehicles field
    invalid_schema = tmp_path / "invalid_schema.json"
    invalid_schema.write_text(json.dumps({"world": "empty"}), encoding="utf-8")
    try:
        adapter.load_manifest(invalid_schema)
        assert False, "Should have raised ValueError"
    except ValueError:
        pass


def test_heartbeat_timeout_behavior():
    """Verify bounded timeout on an inactive / non-responding port."""
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    except PermissionError:
        import pytest
        pytest.skip("UDP sockets are unavailable in this environment")
    probe.close()
    adapter = UAVSimEnvironmentAdapter()
    test_vehicle = UAVSimVehicle(
        name="test_timeout_uav",
        sysid=42,
        mavlink_endpoint="udp:127.0.0.1:59998",
        spawn_enu=(0.0, 0.0, 0.0),
    )

    start_t = time.time()
    result = adapter.check_vehicle_heartbeat(test_vehicle, timeout_s=0.2)
    elapsed = time.time() - start_t

    assert result.heartbeat_status == "TIMEOUT"
    assert not result.is_ok
    assert elapsed < 1.0  # bounded execution
    assert result.observed_sysid is None


def _build_mavlink_v1_heartbeat(sysid: int = 1) -> bytes:
    """Construct a minimal valid MAVLink v1 HEARTBEAT packet (magic 0xFE, msgid 0)."""
    header = bytes([0xFE, 9, 0, sysid, 1, 0])
    payload = bytes([0, 0, 0, 0, 2, 3, 0, 4, 3])
    checksum = bytes([0x55, 0xAA])
    return header + payload + checksum


def _build_mavlink_v2_heartbeat(sysid: int = 1) -> bytes:
    """Construct a minimal valid MAVLink v2 HEARTBEAT packet (magic 0xFD, msgid 0)."""
    header = bytes([0xFD, 9, 0, 0, 0, sysid, 1, 0, 0, 0])
    payload = bytes([0, 0, 0, 0, 2, 3, 0, 4, 3])
    checksum = bytes([0x12, 0x34])
    return header + payload + checksum


def test_mavlink_packet_parser_v1_and_v2():
    """Verify raw byte parsing of MAVLink v1 and v2 heartbeat headers."""
    # MAVLink v1 with sysid 5
    p1 = _build_mavlink_v1_heartbeat(sysid=5)
    sysid1, is_hb1 = UAVSimEnvironmentAdapter._parse_mavlink_packet(p1)
    assert sysid1 == 5
    assert is_hb1 is True

    # MAVLink v2 with sysid 12
    p2 = _build_mavlink_v2_heartbeat(sysid=12)
    sysid2, is_hb2 = UAVSimEnvironmentAdapter._parse_mavlink_packet(p2)
    assert sysid2 == 12
    assert is_hb2 is True

    # Non-heartbeat packet (msgid = 30)
    p3 = bytes([0xFE, 9, 0, 5, 1, 30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
    sysid3, is_hb3 = UAVSimEnvironmentAdapter._parse_mavlink_packet(p3)
    assert sysid3 == 5
    assert is_hb3 is False

    # Short invalid packet
    sysid4, is_hb4 = UAVSimEnvironmentAdapter._parse_mavlink_packet(b"\x00\x01\x02")
    assert sysid4 is None
    assert is_hb4 is False


def test_sysid_matching_success():
    """Verify successful heartbeat matching when target sysid matches manifest."""
    adapter = UAVSimEnvironmentAdapter()
    target_sysid = 7
    vehicle = UAVSimVehicle(
        name="test_drone_7",
        sysid=target_sysid,
        mavlink_endpoint="udp:127.0.0.1:14650",
        spawn_enu=(-356.0, 0.0, 0.1),
        camera_ros_topic="/drone_7/cam/image_raw"
    )

    # Mock low-level socket to return valid heartbeat
    def mock_check_socket(v, host, port, timeout_s):
        packet = _build_mavlink_v2_heartbeat(sysid=target_sysid)
        parsed_sysid, is_hb = adapter._parse_mavlink_packet(packet)
        return HeartbeatCheckResult(
            name=v.name,
            sysid=v.sysid,
            mavlink_endpoint=v.mavlink_endpoint,
            spawn_enu=v.spawn_enu,
            heartbeat_status="OK",
            camera_topic=v.camera_ros_topic,
            observed_sysid=parsed_sysid,
            latency_ms=1.5,
            details=f"Socket heartbeat match (sysid {parsed_sysid})",
        )

    orig_socket = adapter._check_heartbeat_socket
    adapter._check_heartbeat_socket = mock_check_socket

    try:
        result = adapter.check_vehicle_heartbeat(vehicle, timeout_s=1.0)
        assert result.heartbeat_status == "OK"
        assert result.is_ok
        assert result.observed_sysid == target_sysid
        assert result.camera_topic == "/drone_7/cam/image_raw"
    finally:
        adapter._check_heartbeat_socket = orig_socket


def test_sysid_mismatch_detection():
    """Verify SYSID_MISMATCH is flagged when observed sysid differs from manifest."""
    adapter = UAVSimEnvironmentAdapter()
    vehicle = UAVSimVehicle(
        name="test_drone_mismatch",
        sysid=1,
        mavlink_endpoint="udp:127.0.0.1:14650",
    )

    def mock_check_mismatch(v, host, port, timeout_s):
        return HeartbeatCheckResult(
            name=v.name,
            sysid=v.sysid,
            mavlink_endpoint=v.mavlink_endpoint,
            spawn_enu=v.spawn_enu,
            heartbeat_status="SYSID_MISMATCH",
            camera_topic=vehicle.camera_ros_topic,
            observed_sysid=99,
            latency_ms=2.0,
            details="Expected sysid 1, got 99",
        )

    orig_socket = adapter._check_heartbeat_socket
    adapter._check_heartbeat_socket = mock_check_mismatch

    try:
        result = adapter.check_vehicle_heartbeat(vehicle, timeout_s=1.0)
        assert result.heartbeat_status == "SYSID_MISMATCH"
        assert not result.is_ok
        assert result.observed_sysid == 99
    finally:
        adapter._check_heartbeat_socket = orig_socket


def test_verification_table_formatting():
    """Verify markdown table output satisfies required format."""
    adapter = UAVSimEnvironmentAdapter()
    results = [
        HeartbeatCheckResult(
            name="ardupilot_iris_gimbal_0",
            sysid=1,
            mavlink_endpoint="udp:127.0.0.1:14650",
            spawn_enu=(-356.0, -15.0, 0.1),
            heartbeat_status="OK",
            camera_topic="/ardupilot_iris_gimbal_0/gimbal_cam/image_raw",
            observed_sysid=1,
            latency_ms=12.5,
            details="Active",
        ),
        HeartbeatCheckResult(
            name="ardupilot_iris_gimbal_1",
            sysid=2,
            mavlink_endpoint="udp:127.0.0.1:14660",
            spawn_enu=(-356.0, -9.0, 0.1),
            heartbeat_status="OK",
            camera_topic="/ardupilot_iris_gimbal_1/gimbal_cam/image_raw",
            observed_sysid=2,
            latency_ms=14.1,
            details="Active",
        )
    ]

    table = adapter.format_verification_table(results)
    assert "| Vehicle Name | SysID | MAVLink Endpoint | Spawn (ENU) | Heartbeat | Camera Topic |" in table
    assert "`ardupilot_iris_gimbal_0`" in table
    assert "**OK**" in table
    assert "(-356.0, -15.0, 0.1)" in table


if __name__ == "__main__":
    print("Running test_uavsim_integration standalone...", flush=True)
    test_manifest_parser_valid()
    print("  [PASS] test_manifest_parser_valid", flush=True)
    test_zero_hardcoded_fleet_assumptions()
    print("  [PASS] test_zero_hardcoded_fleet_assumptions", flush=True)
    test_dynamic_parsing_vehicle_details()
    print("  [PASS] test_dynamic_parsing_vehicle_details", flush=True)
    test_missing_and_invalid_manifest_handling()
    print("  [PASS] test_missing_and_invalid_manifest_handling", flush=True)
    test_heartbeat_timeout_behavior()
    print("  [PASS] test_heartbeat_timeout_behavior", flush=True)
    test_mavlink_packet_parser_v1_and_v2()
    print("  [PASS] test_mavlink_packet_parser_v1_and_v2", flush=True)
    test_sysid_matching_success()
    print("  [PASS] test_sysid_matching_success", flush=True)
    test_sysid_mismatch_detection()
    print("  [PASS] test_sysid_mismatch_detection", flush=True)
    test_verification_table_formatting()
    print("  [PASS] test_verification_table_formatting", flush=True)
    print("All 9 test cases passed successfully!", flush=True)


def test_first_autonomous_1km_geometry():
    import yaml
    from pathlib import Path

    path = Path(__file__).resolve().parents[3] / "config" / "first_autonomous_10uav.yaml"
    cfg = yaml.safe_load(path.read_text())
    assert cfg["gcs"]["local_x_m"] == -615.0
    gf = cfg["safety"]["geofence"]
    assert gf["min_x"] <= -630 and gf["max_x"] >= 500
    assert gf["min_y"] <= -500 and gf["max_y"] >= 500
    for i in range(24):
        x, y = -606 - (i // 6) * 6, -15 + (i % 6) * 6
        assert gf["min_x"] <= x <= gf["max_x"] and gf["min_y"] <= y <= gf["max_y"]
    safety = cfg["flight_backend"]["fleet_safety"]
    margin = safety["hold_drift_m"]
    # Holds now derive from the manifest's forest extent and pad positions.
    from types import SimpleNamespace
    from uavx.flight.fanout_launch import west_edge_holding
    fleet = [SimpleNamespace(name=str(i), sysid=i + 1, pad=(-606 - (i // 6) * 6, -15 + (i % 6) * 6))
             for i in range(10)]
    fence = SimpleNamespace(min_x_m=gf["min_x"], max_x_m=gf["max_x"],
                            min_y_m=gf["min_y"], max_y_m=gf["max_y"])
    holding = west_edge_holding(fleet, [-500, 500, -500, 500], fence, 35.0)
    assert len(holding) == 10
    for x, y in holding.values():
        assert gf["min_x"] + margin <= x <= gf["max_x"] - margin
        assert gf["min_y"] + margin <= y <= gf["max_y"] - margin
