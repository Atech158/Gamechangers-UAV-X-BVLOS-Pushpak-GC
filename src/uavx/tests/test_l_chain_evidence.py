import csv
from types import SimpleNamespace as NS
from uavx.logging.flight_recorder import FlightRecorder
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_sample_connectivity_separation_and_rate(tmp_path):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = NS(gcs=NS(id='GCS', local_x_m=-615., local_y_m=0., local_z_m=1.5, comm_range_m=100.),
                     comms=NS(max_range_m=100.), l_chain=NS(link_target_m=95.),
                     safety=NS(min_separation_m=20.))
    orch.fleet_safety_cfg = NS(enforce_min_separation=True)
    def state(x, armed=True):
        return NS(local_x_m=x, local_y_m=0., relative_altitude_m=1.5 if armed else 0., armed=armed, in_air=armed,
                  latitude_deg=0., longitude_deg=0.)
    states = {'a': state(-530.), 'b': state(-440.), 'c': state(-200.), 'ground': state(-300., False)}
    orch.drones = {name: NS(state=st) for name, st in states.items()}
    orch.telemetry_map = states
    orch.flight_recorder = FlightRecorder(custom_log_dir=tmp_path, l_chain_evidence=True)
    orch._record_l_chain_evidence(0.)
    orch._record_l_chain_evidence(.5)
    states['c'].local_x_m = -425.
    orch._record_l_chain_evidence(1.)
    orch.flight_recorder.close()
    with (tmp_path / 'rf_communications.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 8
    first = {r['src_uav']: r for r in rows[:4]}
    assert first['b']['relay_path'] == 'b -> a -> GCS'
    assert first['c']['link_status'] == 'DISCONNECTED'
    assert first['ground']['link_status'] == 'GROUNDED'
    assert first['a']['all_airborne_connected'] == 'False'
    assert rows[4]['all_airborne_connected'] == 'True'
    with (tmp_path / 'safety_envelopes.csv').open() as f:
        safety = list(csv.DictReader(f))
    assert [r['envelope_status'] for r in safety] == ['SAFE', 'BREACH']
    assert float(safety[1]['min_inter_uav_sep_m']) == 15
