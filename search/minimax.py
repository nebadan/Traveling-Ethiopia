"""
Question 4: MiniMax Search

Implements the Minimax algorithm for the adversarial Traveling Ethiopia
problem (Figure 4). The agent (MAX player) aims to reach a destination
with the highest coffee quality, while the adversary (MIN player) tries
to direct the agent to the worst possible destination.
"""


class MiniMaxSearch:
    """
    MiniMax Search for the adversarial Traveling Ethiopia problem.

    The algorithm recursively evaluates the game tree:
      - At MAX nodes: the agent chooses the action with the highest value
      - At MIN nodes: the adversary chooses the action with the lowest value
      - At terminal nodes: the utility value (coffee quality) is returned

    Attributes:
        game_tree (dict): The game tree with structure:
            {"name": str, "type": "max"|"min"|"terminal",
             "children": [...], "utility": int (if terminal)}
    """

    def __init__(self, game_tree):
        self.game_tree = game_tree
        self.decision_trace = []  # Records the decision at each level

    def search(self):
        """
        Run the Minimax algorithm on the game tree.

        Returns:
            tuple: (best_value, best_action, trace) where:
                   - best_value: the minimax value of the root
                   - best_action: the best first move for the agent
                   - trace: list of (node_name, computed_value) pairs
        """
        self.decision_trace = []
        value = self._minimax(self.game_tree)
        best_action = self._get_best_action()
        return value, best_action, self.decision_trace

    def _minimax(self, node):
        """
        Recursive Minimax evaluation.

        Args:
            node (dict): Current node in the game tree.

        Returns:
            int: The minimax value of this node.
        """
        # Base case: terminal node
        if node["type"] == "terminal":
            self.decision_trace.append((node["name"], node["utility"]))
            return node["utility"]

        children = node["children"]

        if node["type"] == "max":
            # MAX player: choose the maximum value among children
            best_value = float("-inf")
            for child in children:
                child_value = self._minimax(child)
                best_value = max(best_value, child_value)
            self.decision_trace.append((node["name"], best_value))
            return best_value

        else:  # node["type"] == "min"
            # MIN player: choose the minimum value among children
            best_value = float("inf")
            for child in children:
                child_value = self._minimax(child)
                best_value = min(best_value, child_value)
            self.decision_trace.append((node["name"], best_value))
            return best_value

    def _get_best_action(self):
        """
        Determine the best first move for the agent (MAX at root).

        Returns:
            str: Name of the best child to move to from the root.
        """
        root = self.game_tree
        best_value = float("-inf")
        best_child = None

        for child in root["children"]:
            child_value = self._minimax_value(child)
            if child_value > best_value:
                best_value = child_value
                best_child = child["name"]

        return best_child

    def _minimax_value(self, node):
        """
        Compute the minimax value of a node (without tracing).
        Used by _get_best_action to evaluate children independently.
        """
        if node["type"] == "terminal":
            return node["utility"]

        children = node["children"]

        if node["type"] == "max":
            return max(self._minimax_value(c) for c in children)
        else:
            return min(self._minimax_value(c) for c in children)

    def print_tree(self, node=None, indent=0):
        """
        Pretty-print the game tree with minimax values.

        Args:
            node (dict): Current node (defaults to root).
            indent (int): Current indentation level.
        """
        if node is None:
            node = self.game_tree

        prefix = "  " * indent
        value = self._minimax_value(node)

        if node["type"] == "terminal":
            print(f"{prefix}└── {node['name']} [TERMINAL] utility={node['utility']}")
        else:
            player = "MAX" if node["type"] == "max" else "MIN"
            print(f"{prefix}├── {node['name']} [{player}] value={value}")
            for child in node["children"]:
                self.print_tree(child, indent + 1)
