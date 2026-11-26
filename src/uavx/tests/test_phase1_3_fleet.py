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
