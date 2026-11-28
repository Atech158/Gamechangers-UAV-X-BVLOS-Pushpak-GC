"""
Phase 2H-1: relay stations for the hardened search sweep. Pure planner tests (no simulator, no clocks).

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Run with the rest of the suite once testing is authorised.

Geometry used throughout: the official GCS at (-365, 0) and the 2G first-mission search area x[-250, -130] y[-100, 100]
(config/uavsim_1uav_search_sweep.yaml `extent`, which is [xmin, xmax, ymin, ymax]).
Expected values were derived by hand (see each comment), not by running the code.
"""
import math
from types import SimpleNamespace

import pytest

from uavx.flight.relay_plan import (assign_roles, chain_stations, connected, connectivity_profile, horizontal_reach_m,
                                    plan_relays)
from uavx.flight.search_sweep import SearchSweep

GCS = (-365.0, 0.0, 1.5)
AREA = (-250.0, -130.0, -100.0, 100.0)
FENCE = SimpleNamespace(min_x_m=-400.0, max_x_m=0.0, min_y_m=-250.0, max_y_m=250.0)


def veh(name, sysid, x, y=-15.0):
    return SimpleNamespace(name=name, sysid=sysid, pad=(x, y))


FLEET2 = [veh("ardupilot_iris_gimbal_0", 1, -356.0), veh("ardupilot_iris_gimbal_1", 2, -350.0)]
ALTS2 = {"ardupilot_iris_gimbal_0": 20.0, "ardupilot_iris_gimbal_1": 25.0}


def test_horizontal_reach_accounts_for_altitude():
    assert horizontal_reach_m(90.0, 0.0) == pytest.approx(90.0)
    assert horizontal_reach_m(90.0, 23.5) == pytest.approx(math.sqrt(90.0 ** 2 - 23.5 ** 2))
    assert horizontal_reach_m(90.0, 95.0) == 0.0


# GCS -> centroid (-190, 0) is 175 m; [25] places 86.9 m out, [25, 30] reaches 175 m exactly with no surplus relay.
@pytest.mark.parametrize("alts", [[25.0], [25.0, 30.0]])
def test_every_chain_link_is_within_safe_range_in_3d(alts):
    stations, problems = chain_stations(GCS, AREA, alts, 90.0)
    assert problems == []
    prev = GCS
    for st, alt in zip(stations, alts):
        assert st.position[2] == alt                      # each relay keeps its own layer
        assert math.dist(prev, st.position) <= 90.0 + 1e-6
        assert st.distance_to_previous_m == pytest.approx(math.dist(prev, st.position), abs=0.01)
        prev = st.position


def test_chain_heads_toward_the_area_and_stops_at_its_centroid():
    # 86.9 m + 88.1 m = 175 m reaches the centroid after two relays; relays three to five are refused.
    stations, problems = chain_stations(GCS, AREA, [25.0] * 5, 90.0)
    centroid = ((AREA[0] + AREA[1]) / 2, (AREA[2] + AREA[3]) / 2)
    xs = [s.position[0] for s in stations]
    assert xs == sorted(xs)                                # monotonically toward the area (east)
    assert all(s.position[0] <= centroid[0] + 1e-6 for s in stations)
    assert len(stations) < 5 and any("centroid" in p for p in problems)   # surplus relays are refused, not stacked


def test_centred_gcs_can_extend_connectivity_into_a_large_area():
    gcs = (0.0, 0.0, 0.0)
    stations, problems = chain_stations(gcs, (-250.0, 250.0, -250.0, 250.0), [20.0, 20.0], 90.0)
    assert not problems
    assert len(stations) == 2
    assert not connected((200.0, 0.0, 20.0), gcs, [], 90.0)
    assert connected((200.0, 0.0, 20.0), gcs, stations, 90.0)
    prev = gcs
    for station in stations:
        assert math.dist(prev, station.position) <= 90.0 + 1e-6
        prev = station.position


def test_roles_take_the_pads_nearest_the_gcs_as_relays():
    fleet = [veh("a", 1, -350.0), veh("b", 2, -356.0), veh("c", 3, -344.0)]
    relays, searchers = assign_roles(fleet, 1, (GCS[0], GCS[1]))
    assert [v.name for v in relays] == ["b"]
    assert [v.name for v in searchers] == ["a", "c"]      # original order preserved


def test_without_relays_the_area_is_out_of_reach_and_with_one_it_is_partly_connected():
    sweep = SearchSweep.from_dict({"extent": list(AREA)})
    pad = (-350.0, -15.0)
    wps = sweep.lanes(AREA, 20.0, pad)
    stations, _ = chain_stations(GCS, AREA, [25.0], 90.0)
    none = connectivity_profile(pad, wps, 20.0, GCS, [], 90.0, 5.0, pad=pad)
    one = connectivity_profile(pad, wps, 20.0, GCS, stations, 90.0, 5.0, pad=pad)
    assert one.connected_fraction > none.connected_fraction
    assert 0.0 < one.connected_fraction < 1.0              # one relay cannot cover the whole area at 100 m
    assert none.worst_carry_s > one.worst_carry_s


def test_path_that_ends_disconnected_never_reconnects():
    prof = connectivity_profile((-150.0, 0.0), [(-120.0, 0.0)], 20.0, GCS, [], 90.0, 5.0, pad=None)
    assert prof.connected_fraction == 0.0
    assert prof.never_reconnects and prof.worst_carry_s == math.inf


def test_fully_connected_path_has_zero_carry():
    prof = connectivity_profile((-360.0, 0.0), [(-340.0, 0.0)], 20.0, GCS, [], 90.0, 5.0, pad=(-360.0, 0.0))
    assert prof.connected_fraction == 1.0 and prof.worst_carry_s == 0.0 and not prof.never_reconnects


def test_connected_uses_3d_distance():
    assert connected((-365.0 + 85.0, 0.0, 1.5), GCS, [], 90.0)
    assert not connected((-365.0 + 85.0, 0.0, 40.0), GCS, [], 90.0)


def test_plan_relays_two_vehicles():
    plan = plan_relays(FLEET2, 1, GCS, AREA, ALTS2, 100.0, 0.9, FENCE, 10.0)
    assert plan.problems == []
    assert plan.safe_range_m == 90.0
    assert plan.relay_of == {"ardupilot_iris_gimbal_0": 0}  # pad -356 is nearer the GCS than -350
    assert plan.searchers == ["ardupilot_iris_gimbal_1"]
    assert plan.stations[0].position[2] == 20.0


def test_plan_relays_refuses_a_fleet_without_a_searcher():
    plan = plan_relays(FLEET2, 2, GCS, AREA, ALTS2, 100.0, 0.9, FENCE, 10.0)
    assert plan.problems and "at least 3 vehicles" in plan.problems[0]


def test_plan_relays_rejects_a_station_outside_the_geofence():
    # The station lands near x = -277; an eastern bound at -285 (less the 10 m margin) excludes it.
    tight = SimpleNamespace(min_x_m=-400.0, max_x_m=-285.0, min_y_m=-250.0, max_y_m=250.0)
    plan = plan_relays(FLEET2, 1, GCS, AREA, ALTS2, 100.0, 0.9, tight, 10.0)
    assert any("outside the geofence" in p for p in plan.problems)


def test_official_50m_range_one_relay_does_not_reach_the_area():
    """At the official 50 m range a single relay stays far short of the area: reported, not hidden."""
    sweep = SearchSweep.from_dict({"extent": list(AREA)})
    pad = (-350.0, -15.0)
    plan = plan_relays(FLEET2, 1, GCS, AREA, ALTS2, 50.0, 0.9, FENCE, 10.0)
    assert plan.problems == []
    prof = connectivity_profile(pad, sweep.lanes(AREA, 25.0, pad), 25.0, GCS, plan.stations, plan.safe_range_m, 5.0,
                                pad=pad)
    in_area = [x for x in [s.position[0] for s in plan.stations] if x >= AREA[0]]
    assert in_area == [] and prof.connected_fraction < 0.2


@pytest.mark.parametrize("bad", [{"relays": -1}, {"relays": 1.5}, {"relay_safety_margin": 0.0},
                                 {"relay_safety_margin": 1.2}, {"relay_comm_range_m": -5}])
def test_relay_settings_are_validated(bad):
    with pytest.raises(ValueError):
        SearchSweep.from_dict(bad)


def test_default_sweep_has_no_relays():
    assert SearchSweep.from_dict({}).relays == 0.0


# ---------------------------------------------------------------- P1.7-FIX: GCS-specific cutoff for the first hop
def test_chain_stations_holds_only_the_gcs_hop_to_the_tighter_gcs_cutoff():
    """
    Station 0 (GCS -> station 0) is gated by `gcs_safe_range_m`; every later hop (station k-1 -> station k) is a
    UAV-UAV hop and stays on `safe_range_m` (R_COMM), even though that is far looser than the GCS cutoff.
    GCS -> centroid is 175 m; with gcs_safe=20 and alt 10 (dz 8.5 m), station 0 lands exactly 20 m out (reach =
    sqrt(20^2 - 8.5^2) = 18.1 m horizontal). With safe=100 and alt unchanged (dz 0), station 1 can then go a
    further 100 m (it is not limited by the remaining 156.9 m to the centroid).
    """
    stations, problems = chain_stations(GCS, AREA, [10.0, 10.0], 100.0, gcs_safe_range_m=20.0)
    assert problems == []
    assert len(stations) == 2
    assert stations[0].distance_to_previous_m == pytest.approx(20.0, abs=0.01)     # held to the GCS cutoff
    assert stations[1].distance_to_previous_m == pytest.approx(100.0, abs=0.01)    # UAV-UAV hop: full R_COMM
    assert math.dist(stations[0].position, stations[1].position) <= 100.0 + 1e-6


def test_gcs_safe_range_none_keeps_the_old_single_cutoff_behaviour():
    """Back-compat: a caller that does not pass `gcs_safe_range_m` gets exactly the pre-fix behaviour."""
    with_default, p1 = chain_stations(GCS, AREA, [25.0], 90.0)
    explicit, p2 = chain_stations(GCS, AREA, [25.0], 90.0, gcs_safe_range_m=None)
    explicit_equal, p3 = chain_stations(GCS, AREA, [25.0], 90.0, gcs_safe_range_m=90.0)
    assert p1 == p2 == p3 == []
    assert with_default[0].position == explicit[0].position == explicit_equal[0].position


def test_tightening_the_gcs_cutoff_alone_used_to_place_the_station_past_the_reporting_layers_radius():
    """
    The bug this closes: before, every caller placed the GCS-facing station using one shared comm_range_m for the
    whole chain, so a station could land inside R_COMM but well outside the organizer-clarified 20 m direct-GCS
    radius that reporting/link.py's ReportLink actually enforces on that hop - a planning/execution mismatch.
    Reproduced here: the old call (single 90 m cutoff, no GCS-specific argument) places station 0 at 90 m, far past
    the 20 m radius; threading the GCS cutoff through holds it to 20 m, which the reporting layer would accept.
    """
    from uavx.competition import CLARIFIED_DIRECT_GCS_RANGE_M

    (old_station,), problems = chain_stations(GCS, AREA, [10.0], 90.0)       # pre-fix call shape
    assert problems == []
    assert old_station.distance_to_previous_m > CLARIFIED_DIRECT_GCS_RANGE_M   # would be rejected on the final hop

    (new_station,), problems = chain_stations(GCS, AREA, [10.0], 90.0, gcs_safe_range_m=CLARIFIED_DIRECT_GCS_RANGE_M)
    assert problems == []
    assert new_station.distance_to_previous_m <= CLARIFIED_DIRECT_GCS_RANGE_M + 1e-6   # now within the real radius


def test_plan_relays_threads_a_separate_gcs_comm_range_m():
    """plan_relays computes `gcs_safe_range_m` from the mission's gcs.comm_range_m (margin-adjusted, like safe_range_m)
    and uses it only for the GCS-facing station; R_COMM still governs plan.safe_range_m for every other hop."""
    alts = {"ardupilot_iris_gimbal_0": 10.0, "ardupilot_iris_gimbal_1": 15.0}
    plan = plan_relays(FLEET2, 1, GCS, AREA, alts, 100.0, 0.9, FENCE, 10.0, gcs_comm_range_m=20.0)
    assert plan.problems == []
    assert plan.safe_range_m == 90.0
    assert plan.gcs_safe_range_m == 18.0                         # 20.0 * 0.9, same margin convention as R_COMM
    assert plan.stations[0].distance_to_previous_m <= plan.gcs_safe_range_m + 1e-6


def test_plan_relays_without_gcs_comm_range_m_keeps_the_old_behaviour():
    """A caller that has not been updated to pass gcs_comm_range_m (None) gets gcs_safe_range_m == safe_range_m,
    exactly the pre-fix single-cutoff plan."""
    plan = plan_relays(FLEET2, 1, GCS, AREA, ALTS2, 100.0, 0.9, FENCE, 10.0)
    assert plan.gcs_safe_range_m == plan.safe_range_m == 90.0


def test_connected_gates_a_direct_gcs_hop_by_the_gcs_cutoff_not_r_comm():
    """A searcher close enough for a UAV-UAV hop (R_COMM) but outside the tighter direct-GCS radius must not be
    reported as directly connected - matching reporting/link.py's ReportLink, which this model mirrors."""
    point = (GCS[0] + 50.0, GCS[1], GCS[2])     # 50 m from the GCS: inside R_COMM=90, outside a 20 m GCS radius
    assert connected(point, GCS, [], 90.0)                              # single cutoff: still connected
    assert connected(point, GCS, [], 90.0, gcs_safe_range_m=90.0)       # explicit but equal: unchanged
    assert not connected(point, GCS, [], 90.0, gcs_safe_range_m=20.0)   # the tighter GCS cutoff applies
