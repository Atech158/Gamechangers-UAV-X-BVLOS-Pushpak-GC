"""
P1.7-FIX: the relay planner side of the GCS-specific cutoff (see test_p1_7_1km_config.py for the config/
competition side, and test_phase2h_1_relay_plan.py for the general chain_stations/plan_relays unit tests).

STATUS: WRITTEN, NOT RUN (development-only mode). Pure planner geometry; no simulator, MAVLink or asyncio.

config/p1_7_multihop_1km.yaml now sets gcs.comm_range_m to the clarified 20 m (distinct from comms.max_range_m,
100 m). flight/relay_plan.py's chain_stations/plan_relays take that value separately and hold only the GCS-facing
station (hop 0 of the chain) to it, so the relay planner can no longer accept a station the reporting layer
(uavx.reporting.link.ReportLink) would then reject on the final hop to the GCS - the hole this closes.
"""
from pathlib import Path
from types import SimpleNamespace

import pytest

from uavx.config import load_mission_config
from uavx.flight.relay_plan import plan_relays
from uavx.flight.search_sweep import SearchSweep

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_7_multihop_1km.yaml'


def veh(name, sysid, x, y=0.0):
    return SimpleNamespace(name=name, sysid=sysid, pad=(x, y))


def test_p1_7_config_threads_its_gcs_comm_range_m_into_the_relay_plan():
    """
    With the config's own gcs (-615, 0, 1.5), geofence and margin, but a relay altitude close enough to the GCS's
    (10 m, a 8.5 m vertical gap) to leave room in the 20 m*0.9=18 m GCS-hop budget, the GCS-facing station lands
    within that budget - not past it, as the pre-fix single-cutoff code would have allowed (see
    test_phase2h_1_relay_plan.py::test_tightening_the_gcs_cutoff_alone_used_to_place_the_station_past_the_reporting_layers_radius).
    """
    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    gf = cfg.safety.geofence
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    area = (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m)
    fleet = [veh("relay", 1, gcs[0] + 5.0), veh("searcher", 2, gcs[0] + 60.0)]
    alts = {"relay": 10.0, "searcher": 15.0}

    plan = plan_relays(fleet, 1, gcs, area, alts, cfg.comms.max_range_m, sweep.relay_safety_margin,
                       gf, sweep.geofence_margin_m, gcs_comm_range_m=cfg.gcs.comm_range_m)
    assert plan.problems == []
    assert plan.gcs_safe_range_m == pytest.approx(cfg.gcs.comm_range_m * sweep.relay_safety_margin)
    assert plan.stations[0].distance_to_previous_m <= plan.gcs_safe_range_m + 1e-6
    assert plan.stations[0].distance_to_previous_m <= cfg.gcs.comm_range_m   # within the raw radius too (no margin needed)


def test_p1_7_configs_base_search_layer_altitude_leaves_no_room_for_a_gcs_facing_relay():
    """
    Honest residual finding, not hidden: at this config's actual base search layer (fleet_safety.base_layer_alt_m,
    20 m) and GCS altitude (1.5 m), the vertical gap alone (18.5 m) very nearly exhausts the 20 m*0.9=18 m GCS-hop
    budget - 18.5 m > 18 m, so chain_stations correctly refuses to place a GCS-facing relay at that layer at all,
    rather than silently accepting an invalid one. Flying a relay at this config's clarified 20 m GCS radius needs
    either a lower relay layer (closer to the GCS's own altitude) or a taller GCS mount; that altitude/geometry
    choice is outside this fix's scope (closing the planner's missing GCS-specific cutoff).
    """
    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    gf = cfg.safety.geofence
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    area = (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m)
    base_alt = cfg.flight_backend.fleet_safety['base_layer_alt_m']
    fleet = [veh("relay", 1, gcs[0] + 5.0), veh("searcher", 2, gcs[0] + 60.0)]
    alts = {"relay": base_alt, "searcher": base_alt + 5.0}

    plan = plan_relays(fleet, 1, gcs, area, alts, cfg.comms.max_range_m, sweep.relay_safety_margin,
                       gf, sweep.geofence_margin_m, gcs_comm_range_m=cfg.gcs.comm_range_m)
    assert plan.stations == []
    assert any("cannot reach the previous node" in p for p in plan.problems)   # reported, never silently accepted
