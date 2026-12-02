"""Unit tests for the public ``astarsearch`` API.

These tests assume ``astarsearch.astar_search(graph, start, goal, heuristic)``
returns a list of nodes, where ``graph`` maps each node to ``(neighbor, cost)``
pairs and ``heuristic`` maps nodes to estimated costs to the goal.
"""

import unittest

import astarsearch


class AStarSearchTests(unittest.TestCase):
	def search(self, graph, start, goal, heuristic):
		return astarsearch.astar_search(graph, start, goal, heuristic)

	def path_cost(self, graph, path):
		return sum(
			cost
			for source, target in zip(path, path[1:])
			for neighbor, cost in graph[source]
			if neighbor == target
		)

	def test_finds_lowest_cost_path(self):
		graph = {
			"S": [("A", 2), ("B", 1)],
			"A": [("G", 2)],
			"B": [("A", 1), ("G", 8)],
			"G": [],
		}
		heuristic = {"S": 3, "A": 2, "B": 3, "G": 0}

		path = self.search(graph, "S", "G", heuristic)

		self.assertEqual(path[0], "S")
		self.assertEqual(path[-1], "G")
		self.assertEqual(self.path_cost(graph, path), 4)

	def test_start_equal_to_goal_returns_single_node_path(self):
		graph = {"S": []}

		self.assertEqual(self.search(graph, "S", "S", {"S": 0}), ["S"])

	def test_unreachable_goal_is_reported(self):
		graph = {"S": [("A", 1)], "A": [], "G": []}

		result = self.search(graph, "S", "G", {"S": 0, "A": 0, "G": 0})

		self.assertIsNone(result)

	def test_revisiting_node_uses_better_route(self):
		graph = {
			"S": [("A", 5), ("B", 1)],
			"A": [("G", 1)],
			"B": [("A", 1)],
			"G": [],
		}
		heuristic = {"S": 0, "A": 0, "B": 0, "G": 0}

		path = self.search(graph, "S", "G", heuristic)

		self.assertEqual(path, ["S", "B", "A", "G"])
		self.assertEqual(self.path_cost(graph, path), 3)


if __name__ == "__main__":
	unittest.main()
