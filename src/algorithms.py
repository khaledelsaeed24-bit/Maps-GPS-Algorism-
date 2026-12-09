"""Route planning search algorithms: A*, Dijkstra, and Greedy Best-First."""

import heapq
import time
from typing import Callable, Dict, List, Optional, Tuple

from src.heuristics import (
    straight_line_distance,
    travel_time_estimate,
    zero_heuristic,
)
from src.models import Edge, Node, RoadGraph, RouteResult, RouteStep

HeuristicFn = Callable[[Node, Node], float]


def _validate_query(graph: RoadGraph, start_id: str, goal_id: str, mode: str) -> None:
    if start_id not in graph.nodes:
        raise KeyError(f"Start node '{start_id}' not found in graph.")
    if goal_id not in graph.nodes:
        raise KeyError(f"Goal node '{goal_id}' not found in graph.")
    if mode not in ("distance", "time"):
        raise ValueError(f"Invalid mode '{mode}'. Expected 'distance' or 'time'.")


def _edge_cost(edge: Edge, mode: str) -> float:
    return edge.distance_km if mode == "distance" else edge.travel_time_minutes


def _reconstruct_route(
    graph: RoadGraph,
    came_from: Dict[str, Tuple[str, Edge]],
    start_id: str,
    goal_id: str,
) -> Tuple[List[Node], List[RouteStep], float, float]:
    node_ids: List[str] = [goal_id]
    steps_rev: List[RouteStep] = []
    cur = goal_id

    while cur != start_id:
        prev_id, edge = came_from[cur]
        steps_rev.append(
            RouteStep(
                from_node=graph.nodes[prev_id],
                to_node=graph.nodes[cur],
                distance_km=edge.distance_km,
                travel_time_minutes=edge.travel_time_minutes,
                speed_limit_kmh=edge.speed_limit_kmh,
                traffic_factor=edge.traffic_factor,
            )
        )
        node_ids.append(prev_id)
        cur = prev_id

    node_ids.reverse()
    steps = list(reversed(steps_rev))
    path = [graph.nodes[nid] for nid in node_ids]
    total_distance = sum(step.distance_km for step in steps)
    total_time = sum(step.travel_time_minutes for step in steps)
    return path, steps, total_distance, total_time


def _best_first_search(
    graph: RoadGraph,
    start_id: str,
    goal_id: str,
    mode: str,
    heuristic: HeuristicFn,
    algorithm_name: str,
    use_path_cost: bool = True,
) -> RouteResult:
    """Unified priority-queue search supporting Dijkstra, A*, and Greedy BFS."""
    _validate_query(graph, start_id, goal_id, mode)
    start_time = time.perf_counter()

    goal_node = graph.nodes[goal_id]
    start_node = graph.nodes[start_id]

    # Heap entries: (priority_f, tie_breaker, g_cost, node_id)
    counter = 0
    initial_h = heuristic(start_node, goal_node)
    frontier: List[Tuple[float, int, float, str]] = [(initial_h, counter, 0.0, start_id)]

    best_g: Dict[str, float] = {start_id: 0.0}
    came_from: Dict[str, Tuple[str, Edge]] = {}
    closed = set()
    nodes_expanded = 0

    while frontier:
        _, _, current_g, current_id = heapq.heappop(frontier)

        if current_id in closed:
            continue
        closed.add(current_id)
        nodes_expanded += 1

        if current_id == goal_id:
            path, steps, total_dist, total_time = _reconstruct_route(
                graph, came_from, start_id, goal_id
            )
            elapsed_ms = (time.perf_counter() - start_time) * 1000.0
            return RouteResult(
                algorithm=algorithm_name,
                mode=mode,
                path=path,
                steps=steps,
                total_distance_km=total_dist,
                total_time_minutes=total_time,
                nodes_expanded=nodes_expanded,
                execution_time_ms=elapsed_ms,
                found=True,
            )

        for edge in graph.neighbors(current_id):
            neighbor_id = edge.target
            if neighbor_id in closed:
                continue

            tentative_g = current_g + _edge_cost(edge, mode)
            if use_path_cost:
                if tentative_g < best_g.get(neighbor_id, float("inf")):
                    best_g[neighbor_id] = tentative_g
                    came_from[neighbor_id] = (current_id, edge)
                    h_val = heuristic(graph.nodes[neighbor_id], goal_node)
                    counter += 1
                    heapq.heappush(
                        frontier, (tentative_g + h_val, counter, tentative_g, neighbor_id)
                    )
            else:
                if neighbor_id not in came_from:
                    came_from[neighbor_id] = (current_id, edge)
                    h_val = heuristic(graph.nodes[neighbor_id], goal_node)
                    counter += 1
                    heapq.heappush(
                        frontier, (h_val, counter, tentative_g, neighbor_id)
                    )

    elapsed_ms = (time.perf_counter() - start_time) * 1000.0
    return RouteResult(
        algorithm=algorithm_name,
        mode=mode,
        path=[],
        steps=[],
        total_distance_km=0.0,
        total_time_minutes=0.0,
        nodes_expanded=nodes_expanded,
        execution_time_ms=elapsed_ms,
        found=False,
    )


def _select_heuristic(graph: RoadGraph, mode: str) -> HeuristicFn:
    if mode == "distance":
        return straight_line_distance
    max_speed = graph.max_speed_kmh
    return lambda a, b: travel_time_estimate(a, b, max_speed)


def dijkstra(
    graph: RoadGraph, start_id: str, goal_id: str, mode: str = "distance"
) -> RouteResult:
    """Finds the optimal route using Dijkstra's algorithm (h(n) = 0)."""
    return _best_first_search(
        graph=graph,
        start_id=start_id,
        goal_id=goal_id,
        mode=mode,
        heuristic=zero_heuristic,
        algorithm_name="Dijkstra",
        use_path_cost=True,
    )


def a_star(
    graph: RoadGraph,
    start_id: str,
    goal_id: str,
    mode: str = "distance",
    heuristic: Optional[HeuristicFn] = None,
) -> RouteResult:
    """Finds the optimal route using A* with straight-line or travel-time heuristic."""
    h_fn = heuristic if heuristic is not None else _select_heuristic(graph, mode)
    label = (
        "A* (Straight-Line)"
        if mode == "distance"
        else "A* (Travel-Time)"
    )
    return _best_first_search(
        graph=graph,
        start_id=start_id,
        goal_id=goal_id,
        mode=mode,
        heuristic=h_fn,
        algorithm_name=label,
        use_path_cost=True,
    )


def greedy_best_first(
    graph: RoadGraph, start_id: str, goal_id: str, mode: str = "distance"
) -> RouteResult:
    """Finds a route using Greedy Best-First Search (ignores g(n), uses h(n) only)."""
    h_fn = _select_heuristic(graph, mode)
    return _best_first_search(
        graph=graph,
        start_id=start_id,
        goal_id=goal_id,
        mode=mode,
        heuristic=h_fn,
        algorithm_name="Greedy Best-First",
        use_path_cost=False,
    )


def compare_algorithms(
    graph: RoadGraph, start_id: str, goal_id: str, mode: str = "distance"
) -> List[RouteResult]:
    """Runs Dijkstra, A*, and Greedy Best-First on the same query for comparison."""
    return [
        dijkstra(graph, start_id, goal_id, mode=mode),
        a_star(graph, start_id, goal_id, mode=mode),
        greedy_best_first(graph, start_id, goal_id, mode=mode),
    ]
