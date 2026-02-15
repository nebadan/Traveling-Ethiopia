"""
Question 2: Uniform Cost Search (UCS)

2.2 — Standard UCS from Addis Ababa to Lalibela.
2.3 — Customized multi-goal UCS that visits all specified goal states
       while preserving local optimum (greedy nearest-unvisited approach).
"""

import heapq


class UniformCostSearch:
    """
    Uniform Cost Search (UCS) finds the least-cost path from an initial
    state to a goal state in a weighted graph.

    Uses a priority queue (min-heap) ordered by cumulative path cost g(n).

    Attributes:
        graph (dict): Weighted adjacency list.
                      {city: [(neighbor, cost), ...]}
        initial_state (str): Starting city.
        goal_state (str): Destination city.
    """

    def __init__(self, graph, initial_state, goal_state):
        self.graph = graph
        self.initial_state = initial_state
        self.goal_state = goal_state

    def search(self):
        """
        Execute UCS to find the optimal path.

        Returns:
            tuple: (path, total_cost) where path is a list of city names
                   and total_cost is the cumulative edge weight.
                   Returns (None, float('inf')) if no path exists.
        """
        # Priority queue: (cumulative_cost, city, path)
        frontier = [(0, self.initial_state, [self.initial_state])]
        explored = set()

        while frontier:
            cost, current, path = heapq.heappop(frontier)

            # Goal test on expansion (after popping from frontier)
            if current == self.goal_state:
                return path, cost

            if current in explored:
                continue
            explored.add(current)

            # Expand neighbors
            for neighbor, edge_cost in self.graph.get(current, []):
                if neighbor not in explored:
                    new_cost = cost + edge_cost
                    heapq.heappush(frontier, (new_cost, neighbor, path + [neighbor]))

        return None, float("inf")

    def __repr__(self):
        return (
            f"UniformCostSearch(initial={self.initial_state!r}, "
            f"goal={self.goal_state!r})"
        )


class MultiGoalUCS:
    """
    Customized UCS that visits multiple goal states while preserving
    local optimum at each step.

    Strategy: Greedy nearest-unvisited — from the current position,
    use standard UCS to find the cheapest path to any unvisited goal
    city, move there, and repeat until all goals are visited.

    This preserves local optimality: each individual leg of the journey
    is the shortest possible path to the nearest unvisited goal.

    Attributes:
        graph (dict): Weighted adjacency list.
        initial_state (str): Starting city.
        goal_states (list): List of all cities that must be visited.
    """

    def __init__(self, graph, initial_state, goal_states):
        self.graph = graph
        self.initial_state = initial_state
        self.goal_states = list(goal_states)

    def search(self):
        """
        Find a path visiting all goal states using greedy nearest-unvisited.

        Returns:
            tuple: (full_path, total_cost, visit_order) where:
                   - full_path: complete list of cities visited
                   - total_cost: total cumulative cost
                   - visit_order: order in which goals were reached
        """
        unvisited_goals = set(self.goal_states)
        current_position = self.initial_state
        full_path = [self.initial_state]
        total_cost = 0
        visit_order = []

        while unvisited_goals:
            # Find the nearest unvisited goal from current position
            best_path = None
            best_cost = float("inf")
            best_goal = None

            for goal in unvisited_goals:
                ucs = UniformCostSearch(self.graph, current_position, goal)
                path, cost = ucs.search()
                if path is not None and cost < best_cost:
                    best_path = path
                    best_cost = cost
                    best_goal = goal

            if best_path is None:
                print(f"Warning: Cannot reach any remaining goals from {current_position}")
                break

            # Append the path (skip the first city since it's current position)
            full_path.extend(best_path[1:])
            total_cost += best_cost
            current_position = best_goal
            unvisited_goals.remove(best_goal)
            visit_order.append(best_goal)

            # Also mark any other goals we passed through along the way
            for city in best_path:
                if city in unvisited_goals:
                    unvisited_goals.remove(city)
                    visit_order.append(city)

        return full_path, total_cost, visit_order

    def __repr__(self):
        return (
            f"MultiGoalUCS(initial={self.initial_state!r}, "
            f"goals={self.goal_states})"
        )
