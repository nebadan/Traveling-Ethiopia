"""
Question 1.2: Search Agent — BFS & DFS

A class that takes a state space graph, initial state, goal state,
and a search strategy ('bfs' or 'dfs'), then returns the corresponding
solution path.
"""

from collections import deque


class SearchAgent:
    """
    A search agent that can find a path from an initial state to a goal
    state using either Breadth-First Search (BFS) or Depth-First Search (DFS).

    Attributes:
        graph (dict): Adjacency list representation of the state space.
                      {city: [neighbor1, neighbor2, ...]}
        initial_state (str): The starting city.
        goal_state (str): The destination city.
        strategy (str): The search strategy — 'bfs' or 'dfs'.
    """

    def __init__(self, graph, initial_state, goal_state, strategy):
        """
        Initialize the SearchAgent.

        Args:
            graph (dict): Adjacency list (unweighted).
            initial_state (str): Starting city name.
            goal_state (str): Target city name.
            strategy (str): 'bfs' for Breadth-First Search,
                            'dfs' for Depth-First Search.

        Raises:
            ValueError: If strategy is not 'bfs' or 'dfs'.
            KeyError: If initial_state or goal_state not in graph.
        """
        if strategy not in ("bfs", "dfs"):
            raise ValueError(f"Unknown strategy '{strategy}'. Use 'bfs' or 'dfs'.")
        if initial_state not in graph:
            raise KeyError(f"Initial state '{initial_state}' not found in graph.")
        if goal_state not in graph:
            raise KeyError(f"Goal state '{goal_state}' not found in graph.")

        self.graph = graph
        self.initial_state = initial_state
        self.goal_state = goal_state
        self.strategy = strategy

    def search(self):
        """
        Execute the search using the configured strategy.

        Returns:
            list or None: The path from initial_state to goal_state as a
                          list of city names, or None if no path exists.
        """
        if self.strategy == "bfs":
            return self._bfs()
        else:
            return self._dfs()

    def _bfs(self):
        """
        Breadth-First Search implementation using a FIFO queue.

        BFS explores nodes level by level, guaranteeing the shortest path
        in terms of the number of edges (hops).

        Returns:
            list or None: Shortest path (by hops) or None.
        """
        # Each element in the queue is (current_node, path_so_far)
        queue = deque([(self.initial_state, [self.initial_state])])
        visited = {self.initial_state}

        while queue:
            current, path = queue.popleft()

            # Goal test
            if current == self.goal_state:
                return path

            # Expand neighbors
            for neighbor in self.graph.get(current, []):
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append((neighbor, path + [neighbor]))

        return None  # No path found

    def _dfs(self):
        """
        Depth-First Search implementation using a LIFO stack.

        DFS explores as deep as possible before backtracking.
        Does not guarantee the shortest path.

        Returns:
            list or None: A valid path or None.
        """
        # Each element in the stack is (current_node, path_so_far)
        stack = [(self.initial_state, [self.initial_state])]
        visited = set()

        while stack:
            current, path = stack.pop()

            if current in visited:
                continue
            visited.add(current)

            # Goal test
            if current == self.goal_state:
                return path

            # Expand neighbors (reversed to maintain left-to-right order)
            for neighbor in reversed(self.graph.get(current, [])):
                if neighbor not in visited:
                    stack.append((neighbor, path + [neighbor]))

        return None  # No path found

    def __repr__(self):
        return (
            f"SearchAgent(strategy={self.strategy!r}, "
            f"initial={self.initial_state!r}, "
            f"goal={self.goal_state!r})"
        )
