"""P1.8 reporting survives a disconnected searcher until its return."""
from pathlib import Path

from uavx.config import load_mission_config
from uavx.reporting.link import ReportLinkConfig
from uavx.reporting_contract import ReportStatus
from uavx.tests.test_p1_7_multihop_gcs_link import Net, packet


def test_disconnected_detection_is_carried_home_in_one_wave():
    cfg = load_mission_config(str(Path(__file__).resolve().parents[3] / 'config/p1_8_1km_mission.yaml'))
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    link_cfg = ReportLinkConfig(max_range_m=cfg.comms.max_range_m, gcs_range_m=cfg.gcs.comm_range_m)
    assert (link_cfg.max_range_m, link_cfg.gcs_range_m) == (100.0, 20.0)
    net = Net({'U1': (-460., 400., 20.), 'R1': (-605., 0., 15.)}, link_cfg, gcs)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(20)
    assert not net.gcs.is_confirmed(p.packet_id)
    assert net.link.store_and_carry_ticks > 0 and not net.link.hops
    assert {m.kind for m in net.link._queues['U1']} == {'REPORT', 'EVIDENCE'}
    # Return to the pad at flight altitude: 3-D range to GCS is below 20 m.
    net.pos['U1'] = (-606., -9., 15.)
    net.run(1)
    assert net.gcs.is_confirmed(p.packet_id)
    assert net.gcs.timing_for(p, net.t).status == ReportStatus.LATE
    assert net.link.stats()['range_violations'] == 0
    assert net.t - 100 < cfg.flight_backend.search_sweep['max_search_sim_s']
