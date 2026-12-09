"""Heuristic functions for GPS route planning (straight-line & travel-time)."""

import math
from src.models import Node


def straight_line_distance(node_a: Node, node_b: Node) -> float:
    """Computes the Euclidean (straight-line) distance in kilometers.

    Admissible for distance-based A* when road distances >= Euclidean distance.
    """
    dx = node_b.x - node_a.x
    dy = node_b.y - node_a.y
    return math.hypot(dx, dy)


def travel_time_estimate(
    node_a: Node, node_b: Node, max_speed_kmh: float
) -> float:
    """Computes an admissible travel-time lower bound in minutes.

    Uses the straight-line distance divided by the maximum possible speed
    in the road network (v_max), ensuring h(n) <= true_time(n, goal).
    """
    if max_speed_kmh <= 0:
        raise ValueError("max_speed_kmh must be positive.")
    distance_km = straight_line_distance(node_a, node_b)
    return (distance_km / max_speed_kmh) * 60.0


def haversine_distance(
    lat1: float, lon1: float, lat2: float, lon2: float
) -> float:
    """Computes great-circle distance in kilometers between two (lat, lon) pairs."""
    earth_radius_km = 6371.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)

    a = (
        math.sin(d_phi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2.0) ** 2
    )
    return 2.0 * earth_radius_km * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def zero_heuristic(_node_a: Node, _node_b: Node) -> float:
    """Zero heuristic h(n) = 0, reducing A* to Dijkstra's algorithm."""
    return 0.0
