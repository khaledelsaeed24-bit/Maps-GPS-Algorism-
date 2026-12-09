"""CLI entry point for Maps & GPS route planning."""

import argparse
from typing import List

from src.algorithms import a_star, compare_algorithms, dijkstra, greedy_best_first
from src.heuristics import straight_line_distance, travel_time_estimate
from src.models import RoadGraph, RouteResult
from src.sample_map import build_sample_map


def format_duration(minutes: float) -> str:
    """Formats minutes into a human-readable 'Xh Ym' or 'Ym' string."""
    total_min = round(minutes)
    hours, mins = divmod(total_min, 60)
    if hours > 0:
        return f"{hours}h {mins:02d}m ({minutes:.1f} min)"
    return f"{minutes:.1f} min"


def print_locations(graph: RoadGraph) -> None:
    """Prints all nodes in the road network."""
    print("\nAvailable Locations:")
    print(f"{'ID':<6} {'Name':<24} {'Coordinates (km)':<18}")
    print("-" * 50)
    for node in sorted(graph.nodes.values(), key=lambda n: n.node_id):
        print(f"{node.node_id:<6} {node.name:<24} ({node.x:>5.1f}, {node.y:>5.1f})")
    print()


def print_route_result(result: RouteResult) -> None:
    """Prints a detailed breakdown of a planned route."""
    print(f"\n=== {result.algorithm} | Optimize: {result.mode.upper()} ===")
    if not result.found:
        print("No route found between the specified locations.")
        return

    route_str = " -> ".join(f"{n.name} ({n.node_id})" for n in result.path)
    print(f"Route: {route_str}")
    print(
        f"Total Distance: {result.total_distance_km:.2f} km | "
        f"Estimated Time: {format_duration(result.total_time_minutes)}"
    )
    print(
        f"Nodes Expanded: {result.nodes_expanded} | "
        f"Compute Time: {result.execution_time_ms:.3f} ms"
    )

    if result.steps:
        print("\nTurn-by-Turn Segments:")
        for idx, step in enumerate(result.steps, start=1):
            traffic_note = (
                f" [traffic x{step.traffic_factor:.2f}]"
                if step.traffic_factor > 1.0
                else ""
            )
            print(
                f"  {idx}. {step.from_node.node_id} -> {step.to_node.node_id}: "
                f"{step.distance_km:>5.2f} km @ {step.speed_limit_kmh:>3.0f} km/h"
                f"{traffic_note} = {step.travel_time_minutes:>5.1f} min"
            )


def print_comparison_table(results: List[RouteResult]) -> None:
    """Prints a side-by-side comparison of search algorithms."""
    print(
        f"\n{'Algorithm':<22} {'Found':<7} {'Distance (km)':<15} "
        f"{'Time (min)':<12} {'Expanded':<10} {'Path'}"
    )
    print("-" * 92)
    for res in results:
        dist = f"{res.total_distance_km:.2f}" if res.found else "-"
        t_min = f"{res.total_time_minutes:.1f}" if res.found else "-"
        path_ids = " -> ".join(res.path_ids) if res.found else "-"
        print(
            f"{res.algorithm:<22} {str(res.found):<7} {dist:<15} "
            f"{t_min:<12} {res.nodes_expanded:<10} {path_ids}"
        )


def run_demo(graph: RoadGraph) -> None:
    """Runs a showcase comparing straight-line vs travel-time route planning."""
    start_id, goal_id = "DT", "AP"
    start_node, goal_node = graph.nodes[start_id], graph.nodes[goal_id]
    straight_km = straight_line_distance(start_node, goal_node)
    est_time = travel_time_estimate(start_node, goal_node, graph.max_speed_kmh)

    print("Maps & GPS Route Planning Demo")
    print(f"Query: {start_node.name} ({start_id}) -> {goal_node.name} ({goal_id})")
    print(
        f"Heuristic Estimates: Straight-Line = {straight_km:.2f} km | "
        f"Min Travel-Time (at {graph.max_speed_kmh:.0f} km/h) = {est_time:.1f} min"
    )

    for mode in ("distance", "time"):
        results = compare_algorithms(graph, start_id, goal_id, mode=mode)
        print(f"\n--- Mode: {mode.upper()} ---")
        print_comparison_table(results)
        print_route_result(results[1])  # Detailed breakdown for A*


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Maps & GPS: Route planning with straight-line or travel-time estimates."
    )
    parser.add_argument("--list", action="store_true", help="List all map locations.")
    parser.add_argument("--demo", action="store_true", help="Run built-in demo.")
    parser.add_argument("--start", type=str, help="Start location ID (e.g., DT).")
    parser.add_argument("--goal", type=str, help="Goal location ID (e.g., AP).")
    parser.add_argument(
        "--mode",
        choices=["distance", "time"],
        default="distance",
        help="Optimization objective: straight-line 'distance' or 'time' (default: distance).",
    )
    parser.add_argument(
        "--algo",
        choices=["astar", "dijkstra", "greedy", "compare"],
        default="compare",
        help="Search algorithm to run (default: compare).",
    )
    return parser.parse_args()


def main() -> None:
    graph = build_sample_map()
    args = parse_args()

    if args.list:
        print_locations(graph)
        return

    if args.demo or (not args.start and not args.goal):
        run_demo(graph)
        return

    if not args.start or not args.goal:
        print("Error: Please provide both --start and --goal location IDs.")
        print_locations(graph)
        return

    start_id = args.start.upper()
    goal_id = args.goal.upper()

    if args.algo == "compare":
        results = compare_algorithms(graph, start_id, goal_id, mode=args.mode)
        print_comparison_table(results)
        print_route_result(results[1])
    elif args.algo == "astar":
        print_route_result(a_star(graph, start_id, goal_id, mode=args.mode))
    elif args.algo == "dijkstra":
        print_route_result(dijkstra(graph, start_id, goal_id, mode=args.mode))
    elif args.algo == "greedy":
        print_route_result(greedy_best_first(graph, start_id, goal_id, mode=args.mode))


if __name__ == "__main__":
    main()
