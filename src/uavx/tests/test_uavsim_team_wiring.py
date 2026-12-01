import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from uavx.flight.uavsim_adapter import UAVSimEnvironmentAdapter
from uavx.reporting.service import DetectionReportingService
from uavx.reporting_contract import ClockSource, SimStamp, TargetDetection


def test_team_scenario():
    text = (Path(__file__).resolve().parents[3] / 'config/uavsim/pushpak_forest_rescue_10.yaml').read_text()
    scenario = yaml.safe_load(text)
    assert scenario['fleet'] == [{'type': 'ardupilot_iris_gimbal', 'count': 10}]
    assert scenario['world']['roi'] == 'roi_forest'
    assert scenario['world']['gcs_pose'] == [-615, 0, 0, 0, 0, 0]
    assert scenario['logging']['team'] == 'pushpak'
    assert '14650' not in yaml.safe_dump(scenario)


def test_ten_vehicle_manifest():
    vehicles = []
    for i in range(10):
        name = f'ardupilot_iris_gimbal_{i}'
        vehicles.append({'name': name, 'type': 'ardupilot_iris_gimbal', 'airframe': 'iris',
                         'backend': 'ardupilot', 'index': i, 'sysid': i + 1,
                         'spawn': {'enu': [-606, -15 + 6*i, 0.1, 0, 0, 0], 'geo': [-35.389, 149.215]},
                         'capabilities': {'camera': {'type': 'gimbal', 'ros_topic': f'/{name}/gimbal_cam/image_raw'}},
                         'endpoints': {'mavlink': f'udp:127.0.0.1:{14650 + 10*i}',
                                       'extra_out': [f'127.0.0.1:{14651 + 10*i}']},
                         'run_dir': f'/tmp/uavsim/rescue/vehicles/{name}'})
    manifest = {'schema_version': 4, 'world': {'name': 'rescue', 'origin': {'latitude_deg': -35.389138,
                'longitude_deg': 149.219188, 'elevation_m': 580}},
                'roi': {'id': 'roi_forest', 'size_m': [1000, 1000], 'mission_extent_enu': [-500, 500, -500, 500]},
                'gcs': {'pose_enu': [-615, 0, 0, 0, 0, 0]}, 'vehicles': vehicles}
    adapter = UAVSimEnvironmentAdapter()
    assert adapter.load_manifest(manifest).vehicle_count == 10
    assert len(adapter.get_vehicle_endpoints()) == 10
    for i, vehicle in enumerate(adapter.discover_vehicles()):
        assert vehicle.sysid == i + 1
        assert adapter.get_vehicle_endpoints()[vehicle.name] == f'udp:127.0.0.1:{14650 + 10*i}'
        assert vehicle.extra_endpoints == [f'127.0.0.1:{14651 + 10*i}']


def test_official_logging_from_events(tmp_path):
    service = DetectionReportingService.__new__(DetectionReportingService)
    service._official = (tmp_path / 'uavsim_logging.jsonl').open('w')
    service._events = (tmp_path / 'reporting_events.jsonl').open('w')
    service._official_started = False
    service._official_claims, service._official_routes = {}, {}
    service.link = SimpleNamespace(relay=SimpleNamespace(gcs_id='GCS_0'))
    detection = TargetDetection('d', 'o', 'drone_0', 3, SimStamp(5, ClockSource.WORLD_SIM, 'drone_0'), (1, 2), .9)
    service._official_claim(detection, SimpleNamespace(uri='evidence_uav/d.jpg'), 'p')
    for sender, receiver in [('drone_0', 'drone_1'), ('drone_1', 'GCS_0')]:
        service._log_event('PacketHop', {'packet_id': 'p', 'from_node': sender, 'to_node': receiver,
            'forwarded_at': SimStamp(6, ClockSource.WORLD_SIM, sender), 'kind': 'REPORT'})
    service._official_flush_claim('p')
    service._official_write({'kind': 'mission', 'sim_time': 7, 'event': 'end', 'note': 'complete'})
    with pytest.raises(ValueError):
        service._official_write({'kind': 'mission', 'event': 'abort', 'note': 'no time'})
    service._official.close()
    service._events.close()
    records = [json.loads(line) for line in (tmp_path / 'uavsim_logging.jsonl').read_text().splitlines()]
    assert all('sim_time' in record for record in records)
    assert [r['event'] for r in records if r['kind'] == 'mission'] == ['start', 'end']
    report = next(r for r in records if r['kind'] == 'report')
    assert (report['marker_id'], report['image'], report['vehicles']) == (3, 'evidence_uav/d.jpg', ['drone_0', 'drone_1'])
    assert all({'from', 'to', 'type', 'summary', 'vehicle'} <= r.keys() for r in records if r['kind'] == 'comms')
