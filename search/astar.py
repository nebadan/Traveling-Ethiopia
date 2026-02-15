"""
Question 3: A* Search

Uses A* search algorithm to find the optimal path from "Addis Ababa"
to "Moyale" using the heuristic values and backward costs from Figure 3.

f(n) = g(n) + h(n)
  g(n) = cumulative cost from start to node n (backward cost)
  h(n) = heuristic estimate from node n to goal (from Figure 3)
"""

import heapq


class AStarSearch:
    """
    A* Search finds the optimal path using both backward cost g(n)
    and heuristic estimate h(n).

    The algorithm expands the node with the lowest f(n) = g(n) + h(n).
    With an admissible and consistent heuristic, A* is guaranteed to
    find the optimal solution.

    Attributes:
        graph (dict): Weighted adjacency list.
                      {city: [(neighbor, cost), ...]}
        heuristics (dict): Heuristic values. {city: h_value}
        initial_state (str): Starting city.
        goal_state (str): Destination city.
    """

    def __init__(self, graph, heuristics, initial_state, goal_state):
        self.graph = graph
        self.heuristics = heuristics
        self.initial_state = initial_state
        self.goal_state = goal_state

    def search(self):
        """
        Execute A* search.

        Returns:
            tuple: (path, total_cost, nodes_expanded) where:
                   - path: list of city names from initial to goal
                   - total_cost: optimal path cost g(goal)
                   - nodes_expanded: number of nodes expanded during search
                   Returns (None, float('inf'), 0) if no path exists.
        """
        h_start = self.heuristics.get(self.initial_state, 0)

        # Priority queue: (f_value, g_value, city, path)
        # f_value is used for ordering; g_value tracks actual cost
        frontier = [(h_start, 0, self.initial_state, [self.initial_state])]
        explored = set()
        nodes_expanded = 0

        while frontier:
            f_value, g_value, current, path = heapq.heappop(frontier)

            # Goal test on expansion
            if current == self.goal_state:
                return path, g_value, nodes_expanded

            if current in explored:
                continue
            explored.add(current)
            nodes_expanded += 1

            # Expand neighbors
            for neighbor, edge_cost in self.graph.get(current, []):
                if neighbor not in explored:
                    new_g = g_value + edge_cost
                    h = self.heuristics.get(neighbor, 0)
                    new_f = new_g + h
                    heapq.heappush(
                        frontier,
                        (new_f, new_g, neighbor, path + [neighbor])
                    )

        return None, float("inf"), nodes_expanded

    def __repr__(self):
        return (
            f"AStarSearch(initial={self.initial_state!r}, "
            f"goal={self.goal_state!r})"
        )
