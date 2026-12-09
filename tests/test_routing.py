"""Unit tests for Maps & GPS route planning."""

import unittest

from src.algorithms import a_star, compare_algorithms, dijkstra, greedy_best_first
from src.heuristics import (
    haversine_distance,
    straight_line_distance,
    travel_time_estimate,
    zero_heuristic,
)
from src.models import Edge, Node, RoadGraph
from src.sample_map import build_sample_map


class TestHeuristicsAndModels(unittest.TestCase):
    def setUp(self) -> None:
        self.graph = build_sample_map()

    def test_sample_map_edge_distances_are_admissible(self) -> None:
        """Every road distance must be >= straight-line Euclidean distance."""
        for src_id, edges in self.graph.adjacency.items():
            src = self.graph.nodes[src_id]
            for edge in edges:
                dst = self.graph.nodes[edge.target]
                straight = straight_line_distance(src, dst)
                self.assertGreaterEqual(
                    edge.distance_km + 1e-9,
                    straight,
                    f"Edge {src_id}->{edge.target} violates admissibility.",
                )

    def test_travel_time_heuristic_is_admissible(self) -> None:
        """Estimated travel time at max_speed must never exceed actual optimal time."""
        max_speed = self.graph.max_speed_kmh
        goal = self.graph.nodes["AP"]
        for node_id, node in self.graph.nodes.items():
            optimal = dijkstra(self.graph, node_id, "AP", mode="time")
            h_time = travel_time_estimate(node, goal, max_speed)
            self.assertLessEqual(h_time, optimal.total_time_minutes + 1e-9)

    def test_edge_validation(self) -> None:
        with self.assertRaises(ValueError):
            Edge(target="B", distance_km=-1.0, speed_limit_kmh=50.0)
        with self.assertRaises(ValueError):
            Edge(target="B", distance_km=10.0, speed_limit_kmh=0.0)
        with self.assertRaises(ValueError):
            Edge(target="B", distance_km=10.0, speed_limit_kmh=50.0, traffic_factor=0.8)

    def test_haversine_and_zero_heuristic(self) -> None:
        d = haversine_distance(30.0444, 31.2357, 31.2001, 29.9187)
        self.assertGreater(d, 150.0)
        self.assertLess(d, 220.0)
        a = Node("A", "A", 0.0, 0.0)
        b = Node("B", "B", 3.0, 4.0)
        self.assertEqual(zero_heuristic(a, b), 0.0)
        self.assertAlmostEqual(straight_line_distance(a, b), 5.0)


class TestRoutingAlgorithms(unittest.TestCase):
    def setUp(self) -> None:
        self.graph = build_sample_map()

    def test_astar_matches_dijkstra_for_all_pairs_distance(self) -> None:
        node_ids = list(self.graph.nodes.keys())
        for start in node_ids:
            for goal in node_ids:
                dij = dijkstra(self.graph, start, goal, mode="distance")
                ast = a_star(self.graph, start, goal, mode="distance")
                self.assertEqual(dij.found, ast.found)
                self.assertAlmostEqual(dij.total_distance_km, ast.total_distance_km, places=6)
                self.assertLessEqual(ast.nodes_expanded, dij.nodes_expanded)

    def test_astar_matches_dijkstra_for_all_pairs_time(self) -> None:
        node_ids = list(self.graph.nodes.keys())
        for start in node_ids:
            for goal in node_ids:
                dij = dijkstra(self.graph, start, goal, mode="time")
                ast = a_star(self.graph, start, goal, mode="time")
                self.assertEqual(dij.found, ast.found)
                self.assertAlmostEqual(dij.total_time_minutes, ast.total_time_minutes, places=6)
                self.assertLessEqual(ast.nodes_expanded, dij.nodes_expanded)

    def test_distance_vs_time_route_divergence(self) -> None:
        """DT -> AP should prefer short urban road for distance and highway for time."""
        dist_res = a_star(self.graph, "DT", "AP", mode="distance")
        time_res = a_star(self.graph, "DT", "AP", mode="time")

        self.assertTrue(dist_res.found and time_res.found)
        self.assertNotEqual(dist_res.path_ids, time_res.path_ids)
        self.assertLess(dist_res.total_distance_km, time_res.total_distance_km)
        self.assertLess(time_res.total_time_minutes, dist_res.total_time_minutes)

    def test_same_start_and_goal(self) -> None:
        res = a_star(self.graph, "DT", "DT", mode="distance")
        self.assertTrue(res.found)
        self.assertEqual(res.path_ids, ["DT"])
        self.assertEqual(res.total_distance_km, 0.0)
        self.assertEqual(res.total_time_minutes, 0.0)

    def test_unreachable_destination(self) -> None:
        isolated = RoadGraph()
        isolated.add_node(Node("A", "Alpha", 0.0, 0.0))
        isolated.add_node(Node("B", "Beta", 10.0, 0.0))
        res = a_star(isolated, "A", "B", mode="distance")
        self.assertFalse(res.found)
        self.assertEqual(res.path, [])

    def test_invalid_inputs_raise(self) -> None:
        with self.assertRaises(KeyError):
            a_star(self.graph, "INVALID", "AP", mode="distance")
        with self.assertRaises(ValueError):
            a_star(self.graph, "DT", "AP", mode="invalid_mode")

    def test_compare_algorithms_returns_all_three(self) -> None:
        results = compare_algorithms(self.graph, "DT", "AP", mode="time")
        self.assertEqual(len(results), 3)
        self.assertTrue(all(r.found for r in results))
        greedy = greedy_best_first(self.graph, "DT", "AP", mode="distance")
        self.assertTrue(greedy.found)


if __name__ == "__main__":
    unittest.main()
