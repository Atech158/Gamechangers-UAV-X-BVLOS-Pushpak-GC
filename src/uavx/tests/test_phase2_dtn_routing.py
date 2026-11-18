"""
Unit and Integration Test Suite for Phase 2 DTN Store-and-Forward Routing & End-to-End ACKs.
"""

import pytest
import time
from pathlib import Path

from uavx.config import load_mission_config
from uavx.relay.relay_manager import RelayManager, SwarmPacket, LinkQuality
from uavx.dtn.dtn_packet import DTNPacket, DTNAcknowledgement


@pytest.fixture
def relay_manager():
    config_path = Path(__file__).parents[3] / "config" / "default_mission.yaml"
    config = load_mission_config(str(config_path))
    return RelayManager(config)


def test_packet_generation(relay_manager):
    """Test PoI packet creation, unique IDs, and buffer/pending list storage."""
    now = 1000.0
    det_time = 997.0
    packets = relay_manager.generate_poi_packets(
        uav_id="UAV_1",
        poi_id="POI_ALPHA",
        priority=5,
        num_packets=10,
        packet_size_bytes=1024,
        detection_epoch=det_time,
        now_s=now,
    )

    assert len(packets) == 10
    assert len(relay_manager.pending_packets) == 10
    assert len(relay_manager.uav_buffers["UAV_1"]) == 10
    assert relay_manager.max_buffer_queue_size == 10

    # Verify uniqueness and attributes
    ids = {p.packet_id for p in packets}
    assert len(ids) == 10
    for idx, p in enumerate(packets):
        assert p.source_uav == "UAV_1"
        assert p.poi_id == "POI_ALPHA"
        assert p.priority == 5
        assert p.size_bytes == 1024
        assert p.created_at_s == now
        assert p.poi_detection_epoch == det_time
        assert p.sequence_num == idx + 1
        assert p.hops == ["UAV_1"]
        assert p.delivered is False


def test_dijkstra_route_discovery_1hop(relay_manager):
    """Test direct 1-hop shortest path to GCS."""
    graph = {
        "UAV_1": {
            "GCS_0": LinkQuality(loss_rate=0.05, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0)
        },
        "GCS_0": {
            "UAV_1": LinkQuality(loss_rate=0.05, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0)
        }
    }
    relay_manager.update_connectivity_graph(graph)
    route = relay_manager.find_route_to_gcs("UAV_1")
    assert route == ["UAV_1", "GCS_0"]


def test_dijkstra_route_discovery_multihop(relay_manager):
    """Test 3-hop multi-hop route through elevated relays (UAV_1 -> UAV_2 -> UAV_6 -> GCS_0)."""
    graph = {
        "UAV_1": {
            "UAV_2": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-60.0, is_connected=True, distance_m=80.0),
        },
        "UAV_2": {
            "UAV_1": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-60.0, is_connected=True, distance_m=80.0),
            "UAV_6": LinkQuality(loss_rate=0.05, latency_ms=20.0, rssi_dbm=-65.0, is_connected=True, distance_m=200.0),
        },
        "UAV_6": {
            "UAV_2": LinkQuality(loss_rate=0.05, latency_ms=20.0, rssi_dbm=-65.0, is_connected=True, distance_m=200.0),
            "GCS_0": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-55.0, is_connected=True, distance_m=180.0),
        },
        "GCS_0": {
            "UAV_6": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-55.0, is_connected=True, distance_m=180.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)
    route = relay_manager.find_route_to_gcs("UAV_1")
    assert route == ["UAV_1", "UAV_2", "UAV_6", "GCS_0"]


def test_dijkstra_high_loss_path_avoidance(relay_manager):
    """Test that Dijkstra prefers a lower-cost path over a severed / high loss link."""
    graph = {
        "UAV_1": {
            "GCS_0": LinkQuality(loss_rate=0.90, latency_ms=5.0, rssi_dbm=-95.0, is_connected=True, distance_m=60.0),
            "UAV_2": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        },
        "UAV_2": {
            "UAV_1": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
            "GCS_0": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=100.0),
        },
        "GCS_0": {
            "UAV_1": LinkQuality(loss_rate=0.90, latency_ms=5.0, rssi_dbm=-95.0, is_connected=True, distance_m=60.0),
            "UAV_2": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=100.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)
    route = relay_manager.find_route_to_gcs("UAV_1")
    assert route == ["UAV_1", "UAV_2", "GCS_0"]


def test_dijkstra_failed_node_exclusion(relay_manager):
    """Test that failed nodes from Phase 1 are excluded from Dijkstra routing."""
    graph = {
        "UAV_1": {
            "UAV_2": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
            "UAV_8": LinkQuality(loss_rate=0.05, latency_ms=25.0, rssi_dbm=-60.0, is_connected=True, distance_m=70.0),
        },
        "UAV_2": {
            "UAV_1": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
            "GCS_0": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=100.0),
        },
        "UAV_8": {
            "UAV_1": LinkQuality(loss_rate=0.05, latency_ms=25.0, rssi_dbm=-60.0, is_connected=True, distance_m=70.0),
            "GCS_0": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=150.0),
        },
        "GCS_0": {
            "UAV_2": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=100.0),
            "UAV_8": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=150.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)

    # With UAV_2 healthy -> routes through UAV_2
    route1 = relay_manager.find_route_to_gcs("UAV_1")
    assert route1 == ["UAV_1", "UAV_2", "GCS_0"]

    # When UAV_2 fails -> routes around through UAV_8
    relay_manager.failed_nodes.add("UAV_2")
    route2 = relay_manager.find_route_to_gcs("UAV_1")
    assert route2 == ["UAV_1", "UAV_8", "GCS_0"]


def test_range_gating_enforcement(relay_manager):
    """Test that non-relay UAVs cannot bridge distances > 100m (Rule 3)."""
    graph = {
        "UAV_1": {
            "UAV_3": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=120.0),
        },
        "UAV_3": {
            "UAV_1": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=120.0),
            "GCS_0": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        },
        "GCS_0": {
            "UAV_3": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)
    route = relay_manager.find_route_to_gcs("UAV_1")
    assert route is None  # UAV_1 to UAV_3 exceeds 100m limit for normal UAVs


def test_packet_routing_tick_and_ack_clearing(relay_manager):
    """Test route_packets_tick delivery, end-to-end ACK tracking, and buffer clearing."""
    graph = {
        "UAV_1": {
            "UAV_2": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        },
        "UAV_2": {
            "UAV_1": LinkQuality(loss_rate=0.01, latency_ms=10.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
            "GCS_0": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=150.0),
        },
        "GCS_0": {
            "UAV_2": LinkQuality(loss_rate=0.02, latency_ms=15.0, rssi_dbm=-55.0, is_connected=True, distance_m=150.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)

    # Generate packets
    pkts = relay_manager.generate_poi_packets("UAV_1", "POI_1", priority=1, num_packets=5, now_s=100.0)
    assert len(relay_manager.uav_buffers["UAV_1"]) == 5
    assert len(relay_manager.pending_packets) == 5

    # Run routing tick
    delivered = relay_manager.route_packets_tick(now_s=100.5)

    assert len(delivered) == 5
    assert len(relay_manager.pending_packets) == 0
    assert len(relay_manager.uav_buffers["UAV_1"]) == 0
    assert relay_manager.hop_2_packets_count == 5
    assert len(relay_manager.gcs_acked_packet_ids) == 5

    for p in delivered:
        assert p.delivered is True
        assert p.delivered_at_s == 100.5
        assert p.hop_count == 2
        assert p.hops == ["UAV_1", "UAV_2", "GCS_0"]
        # Latency = 10 + 15 + 15 (relay processing) = 40ms
        assert p.latency_ms == 40.0


def test_pdr_and_metrics_properties(relay_manager):
    """Test PDR, loss rate, and average latency calculations."""
    graph = {
        "UAV_1": {
            "GCS_0": LinkQuality(loss_rate=0.05, latency_ms=12.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        },
        "GCS_0": {
            "UAV_1": LinkQuality(loss_rate=0.05, latency_ms=12.0, rssi_dbm=-50.0, is_connected=True, distance_m=50.0),
        }
    }
    relay_manager.update_connectivity_graph(graph)

    # Generate 10 packets for UAV_1 and 10 for isolated UAV_4
    pkts1 = relay_manager.generate_poi_packets("UAV_1", "POI_1", priority=1, num_packets=10, now_s=10.0)
    pkts2 = relay_manager.generate_poi_packets("UAV_4", "POI_2", priority=1, num_packets=10, now_s=10.0)

    assert relay_manager.total_packets_generated == 20
    assert relay_manager.delivered_packets_count == 0
    assert relay_manager.packet_delivery_ratio == 0.0

    # Route tick (UAV_1 delivers, UAV_4 remains pending)
    delivered = relay_manager.route_packets_tick(now_s=10.2)
    assert len(delivered) == 10
    assert relay_manager.delivered_packets_count == 10
    assert relay_manager.total_packets_generated == 20
    assert relay_manager.packet_delivery_ratio == 0.5
    assert relay_manager.packet_loss_rate_percent == 50.0
    assert relay_manager.average_latency_ms == 12.0
    assert relay_manager.total_buffered_packets == 10
