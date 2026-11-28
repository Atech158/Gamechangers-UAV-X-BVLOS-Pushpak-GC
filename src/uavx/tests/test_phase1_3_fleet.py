"""P1.3 offline binding and fail-closed feasibility checks; no network or flight."""
import pytest

from uavx.flight.fleet_safety import (AltitudePlan, AltitudePlanError, FleetSafetyConfig,
                                      identities_from_vehicles, min_separation_problems)
from uavx.flight.uavsim_binding import load_uavsim_manifest, select_uavsim_vehicles
from uavx.tests.test_phase2f_multi_uav import fleet_manifest


def test_ten_independent_bindings():
    vehicles = select_uavsim_vehicles(load_uavsim_manifest(fleet_manifest(n=10)), 10)
    assert len({v.name for v in vehicles}) == 10
    assert len({v.sysid for v in vehicles}) == 10
    assert len({v.mavlink_endpoint.rsplit(':', 1)[-1] for v in vehicles}) == 10


@pytest.mark.parametrize('overrides, message', [
    ({9: {'sysid': 1}}, 'Duplicate sysid'),
    ({9: {'endpoints': {'mavlink': 'udp:127.0.0.2:14650'}}}, 'Duplicate MAVLink endpoint'),
])
def test_ten_binding_collision_refused(overrides, message):
    with pytest.raises(ValueError, match=message):
        select_uavsim_vehicles(load_uavsim_manifest(fleet_manifest(n=10, overrides=overrides)), 10)


def test_ten_layers_cannot_exceed_flight_ceiling():
    vehicles = select_uavsim_vehicles(load_uavsim_manifest(fleet_manifest(n=10)), 10)
    with pytest.raises(AltitudePlanError, match='outside'):
        AltitudePlan(FleetSafetyConfig(max_layer_alt_m=40), identities_from_vehicles(vehicles), 40)


def test_close_pad_tracks_refused_even_when_launch_is_staggered():
    vehicles = select_uavsim_vehicles(load_uavsim_manifest(fleet_manifest(n=10)), 10)
    fleet = identities_from_vehicles(vehicles)
    legs = {v.name: (v.pad, (v.pad[0] + 40, v.pad[1])) for v in fleet}
    assert min_separation_problems(legs, 20, FleetSafetyConfig())


def test_evaluation_parameters_change_track_refusal_and_ranges(tmp_path):
    from types import SimpleNamespace
    from uavx.competition import apply_evaluation_params, load_evaluation_params

    mission = SimpleNamespace(
        safety=SimpleNamespace(min_separation_m=0, battery=SimpleNamespace(uav_max_flight_time_s=0)),
        comms=SimpleNamespace(max_range_m=0, default_nominal_range_m=0),
        gcs=SimpleNamespace(comm_range_m=0),
    )
    legs = {'a': ((0, 0), (10, 0)), 'b': ((0, 27), (10, 27))}
    params_file = tmp_path / 'params.yaml'
    params_file.write_text('R_SAFE: 20\nR_COMM: 50\nT_MAX_BATTERY: 20\n')
    apply_evaluation_params(load_evaluation_params(params_file), mission)
    assert not min_separation_problems(legs, mission.safety.min_separation_m, FleetSafetyConfig())
    assert mission.comms.max_range_m == 50
    # The direct-GCS radius is a separate REPORTED rule from inter-UAV R_COMM: no evaluation-file field sets it,
    # so it must stay at whatever the mission configured, not follow R_COMM.
    assert mission.gcs.comm_range_m == 0
    params_file.write_text('R_SAFE: 30\nR_COMM: 100\nT_MAX_BATTERY: 15\n')
    apply_evaluation_params(load_evaluation_params(params_file), mission)
    assert min_separation_problems(legs, mission.safety.min_separation_m, FleetSafetyConfig())
    assert mission.comms.max_range_m == 100
    assert mission.gcs.comm_range_m == 0
    assert mission.safety.battery.uav_max_flight_time_s == 900


def test_real_pad_layout_is_not_accepted_as_disjoint_short_hop_tracks():
    """The V1 two-row layout must stay fail-closed until staged transitions exist."""
    from uavx.flight.fleet_transition_plan import Vehicle, make_plan

    pads = [(-356, y) for y in (-15, -9, -3, 3, 9, 15)] + [
        (-362, y) for y in (-15, -9, -3, 3)
    ]
    vehicles = [Vehicle(f'v{i}', i, 14640 + i * 10, pad, (pad[0] + 40, pad[1]))
                for i, pad in enumerate(pads, 1)]
    with pytest.raises(ValueError, match='tracks violate horizontal separation 22 m'):
        make_plan(vehicles, min_separation_m=20, position_error_m=1, altitude_m=20,
                  ceiling_m=40, speed_mps=5, step_s=0.1)
