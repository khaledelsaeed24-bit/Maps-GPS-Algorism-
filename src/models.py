"""Core data structures for the road network graph and route results."""

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass(frozen=True)
class Node:
    """Represents a location (city or intersection) on the map.

    Coordinates (x, y) are in kilometers on a 2D planar projection.
    """

    node_id: str
    name: str
    x: float
    y: float


@dataclass(frozen=True)
class Edge:
    """Represents a road segment between two locations."""

    target: str
    distance_km: float
    speed_limit_kmh: float
    traffic_factor: float = 1.0  # 1.0 = free flow, >1.0 = congestion multiplier

    def __post_init__(self) -> None:
        if self.distance_km < 0:
            raise ValueError("Edge distance_km must be non-negative.")
        if self.speed_limit_kmh <= 0:
            raise ValueError("Edge speed_limit_kmh must be positive.")
        if self.traffic_factor < 1.0:
            raise ValueError("Edge traffic_factor must be >= 1.0.")

    @property
    def effective_speed_kmh(self) -> float:
        """Returns effective travel speed accounting for traffic."""
        return self.speed_limit_kmh / self.traffic_factor

    @property
    def travel_time_minutes(self) -> float:
        """Returns estimated travel time in minutes for this road segment."""
        return (self.distance_km / self.effective_speed_kmh) * 60.0


@dataclass
class RouteStep:
    """Represents a single leg of a planned route."""

    from_node: Node
    to_node: Node
    distance_km: float
    travel_time_minutes: float
    speed_limit_kmh: float
    traffic_factor: float


@dataclass
class RouteResult:
    """Result of a route planning query."""

    algorithm: str
    mode: str
    path: List[Node]
    steps: List[RouteStep]
    total_distance_km: float
    total_time_minutes: float
    nodes_expanded: int
    execution_time_ms: float
    found: bool = True

    @property
    def path_ids(self) -> List[str]:
        return [node.node_id for node in self.path]

    @property
    def path_names(self) -> List[str]:
        return [node.name for node in self.path]


@dataclass
class RoadGraph:
    """Weighted graph representing a road network for GPS route planning."""

    nodes: Dict[str, Node] = field(default_factory=dict)
    adjacency: Dict[str, List[Edge]] = field(default_factory=dict)

    def add_node(self, node: Node) -> None:
        """Adds a location node to the graph."""
        self.nodes[node.node_id] = node
        if node.node_id not in self.adjacency:
            self.adjacency[node.node_id] = []

    def add_road(
        self,
        source_id: str,
        target_id: str,
        distance_km: float,
        speed_limit_kmh: float,
        traffic_factor: float = 1.0,
        bidirectional: bool = True,
    ) -> None:
        """Adds a road segment between two existing nodes."""
        if source_id not in self.nodes or target_id not in self.nodes:
            raise KeyError(f"Both nodes must exist: {source_id}, {target_id}")

        self.adjacency[source_id].append(
            Edge(
                target=target_id,
                distance_km=distance_km,
                speed_limit_kmh=speed_limit_kmh,
                traffic_factor=traffic_factor,
            )
        )
        if bidirectional:
            self.adjacency[target_id].append(
                Edge(
                    target=source_id,
                    distance_km=distance_km,
                    speed_limit_kmh=speed_limit_kmh,
                    traffic_factor=traffic_factor,
                )
            )

    def neighbors(self, node_id: str) -> List[Edge]:
        """Returns all outgoing road segments from the given node."""
        return self.adjacency.get(node_id, [])

    @property
    def max_speed_kmh(self) -> float:
        """Returns the maximum speed limit across all roads in the network.

        Used as the upper-bound speed for an admissible travel-time heuristic.
        """
        speeds = [
            edge.speed_limit_kmh
            for edges in self.adjacency.values()
            for edge in edges
        ]
        if not speeds:
            raise ValueError("Graph contains no edges.")
        return max(speeds)
