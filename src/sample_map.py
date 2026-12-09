"""Sample regional road network for demonstrating GPS route planning."""

import math
from src.models import Node, RoadGraph


def _road_distance(a: Node, b: Node, winding_factor: float = 1.1) -> float:
    """Computes a realistic road distance >= straight-line distance."""
    straight = math.hypot(b.x - a.x, b.y - a.y)
    return round(straight * winding_factor, 2)


def build_sample_map() -> RoadGraph:
    """Builds a 12-location regional road network.

    Includes both slow urban/scenic corridors (shorter distance, lower speed/traffic)
    and fast highway corridors (longer distance, higher speed limits) so that
    shortest-distance and fastest-time routes can diverge realistically.
    """
    graph = RoadGraph()

    nodes = [
        Node("DT", "Downtown", 0.0, 0.0),
        Node("OT", "Old Town", 14.0, 2.0),
        Node("MT", "Midtown", 27.0, -1.5),
        Node("AP", "International Airport", 42.0, 0.0),
        Node("NG", "North Gate", 7.0, 16.0),
        Node("TP", "Tech Park", 24.0, 18.0),
        Node("EB", "East Bay", 39.0, 14.0),
        Node("HB", "Harbor", -8.0, -10.0),
        Node("RS", "Riverside", 10.0, -14.0),
        Node("UN", "University", 22.0, -13.0),
        Node("IN", "Industrial Zone", 34.0, -15.0),
        Node("HL", "Highlands", 16.0, 28.0),
    ]
    for node in nodes:
        graph.add_node(node)

    # (source, target, winding_factor, speed_limit_kmh, traffic_factor)
    roads = [
        # Slow, congested central urban corridor (short distance)
        ("DT", "OT", 1.08, 45.0, 1.4),
        ("OT", "MT", 1.06, 50.0, 1.3),
        ("MT", "AP", 1.07, 50.0, 1.25),
        # Fast northern highway bypass (longer distance, 120 km/h)
        ("DT", "NG", 1.10, 110.0, 1.0),
        ("NG", "TP", 1.05, 120.0, 1.0),
        ("TP", "EB", 1.08, 120.0, 1.0),
        ("EB", "AP", 1.06, 110.0, 1.0),
        # Cross-connectors
        ("NG", "OT", 1.15, 70.0, 1.1),
        ("TP", "MT", 1.12, 80.0, 1.1),
        ("NG", "HL", 1.18, 90.0, 1.0),
        ("HL", "TP", 1.16, 90.0, 1.0),
        # Southern / coastal network
        ("DT", "HB", 1.12, 70.0, 1.1),
        ("HB", "RS", 1.10, 80.0, 1.0),
        ("DT", "RS", 1.14, 65.0, 1.15),
        ("RS", "OT", 1.12, 60.0, 1.1),
        ("RS", "UN", 1.08, 85.0, 1.0),
        ("UN", "MT", 1.10, 60.0, 1.2),
        ("UN", "IN", 1.09, 95.0, 1.0),
        ("IN", "AP", 1.11, 100.0, 1.0),
    ]

    for src, dst, winding, speed, traffic in roads:
        dist = _road_distance(graph.nodes[src], graph.nodes[dst], winding)
        graph.add_road(
            src,
            dst,
            distance_km=dist,
            speed_limit_kmh=speed,
            traffic_factor=traffic,
            bidirectional=True,
        )

    return graph
