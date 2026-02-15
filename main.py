"""
AI Principles — Course Project: Traveling Ethiopia Search Problem

Main entry point that runs all questions (1–4) and displays results.

Usage:
    python main.py
"""

import sys
import os

# Add project root to path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from graphs.figure1_graph import graph as unweighted_graph
from graphs.figure2_graph import graph as weighted_graph
from graphs.figure3_graph import graph as astar_graph, heuristics
from graphs.figure4_graph import game_tree

from search.search_agent import SearchAgent
from search.ucs import UniformCostSearch, MultiGoalUCS
from search.astar import AStarSearch
from search.minimax import MiniMaxSearch


def print_separator(title):
    """Print a formatted section separator."""
    print("\n" + "=" * 70)
    print(f"  {title}")
    print("=" * 70)


def print_path(path, cost=None):
    """Print a path in a readable format."""
    if path is None:
        print("  No path found!")
        return
    print(f"  Path: {' -> '.join(path)}")
    print(f"  Steps: {len(path) - 1}")
    if cost is not None:
        print(f"  Total Cost: {cost}")


# ──────────────────────────────────────────────────────────
#  QUESTION 1: BFS & DFS on Unweighted Graph (Figure 1)
# ──────────────────────────────────────────────────────────

def run_question_1():
    print_separator("QUESTION 1: BFS & DFS (Figure 1 — Unweighted Graph)")

    # Q1.1: The graph is already converted to an adjacency list
    print("\n  Q1.1: State space graph converted to adjacency list.")
    print(f"  Number of cities: {len(unweighted_graph)}")
    print(f"  Sample — Addis Ababa neighbors: {unweighted_graph['Addis Ababa']}")

    # Q1.2: BFS and DFS examples
    test_cases = [
        ("Addis Ababa", "Lalibela"),
        ("Addis Ababa", "Moyale"),
        ("Addis Ababa", "Axum"),
    ]

    for initial, goal in test_cases:
        print(f"\n  --- {initial} → {goal} ---")

        # BFS
        agent_bfs = SearchAgent(unweighted_graph, initial, goal, "bfs")
        path_bfs = agent_bfs.search()
        print(f"\n  BFS:")
        print_path(path_bfs)

        # DFS
        agent_dfs = SearchAgent(unweighted_graph, initial, goal, "dfs")
        path_dfs = agent_dfs.search()
        print(f"\n  DFS:")
        print_path(path_dfs)


# ──────────────────────────────────────────────────────────
#  QUESTION 2: Uniform Cost Search (Figure 2)
# ──────────────────────────────────────────────────────────

def run_question_2():
    print_separator("QUESTION 2: Uniform Cost Search (Figure 2 — Weighted Graph)")

    # Q2.1: The weighted graph is already converted
    print("\n  Q2.1: Weighted state space graph converted to adjacency list.")
    print(f"  Number of cities: {len(weighted_graph)}")
    sample = weighted_graph["Addis Ababa"]
    print(f"  Sample — Addis Ababa: {sample}")

    # Q2.2: UCS from Addis Ababa to Lalibela
    print("\n  Q2.2: UCS — Addis Ababa → Lalibela")
    ucs = UniformCostSearch(weighted_graph, "Addis Ababa", "Lalibela")
    path, cost = ucs.search()
    print_path(path, cost)

    # Q2.3: Multi-goal UCS
    print("\n  Q2.3: Multi-Goal UCS — Visit all goal states")
    goals = [
        "Axum", "Gondar", "Lalibela", "Babile",
        "Jimma", "Bale", "Sof Oumer", "Arba Minch"
    ]
    print(f"  Goal states: {goals}")

    multi_ucs = MultiGoalUCS(weighted_graph, "Addis Ababa", goals)
    full_path, total_cost, visit_order = multi_ucs.search()

    print(f"\n  Visit order: {' -> '.join(visit_order)}")
    print(f"\n  Full path:")
    # Print path in segments for readability
    segment_size = 8
    for i in range(0, len(full_path), segment_size):
        segment = full_path[i:i + segment_size]
        prefix = "    " if i > 0 else "    "
        connector = " -> " if i > 0 else ""
        print(f"{prefix}{connector}{' -> '.join(segment)}", end="")
        if i + segment_size < len(full_path):
            print(" ->", end="")
        print()
    print(f"  Total Cost: {total_cost}")
    print(f"  Cities visited: {len(full_path)}")


# ──────────────────────────────────────────────────────────
#  QUESTION 3: A* Search (Figure 3)
# ──────────────────────────────────────────────────────────

def run_question_3():
    print_separator("QUESTION 3: A* Search (Figure 3 — Heuristic + Backward Cost)")

    print(f"\n  Graph cities: {len(astar_graph)}")
    print(f"  Heuristic values: {len(heuristics)} cities")
    print(f"  h(Addis Ababa) = {heuristics['Addis Ababa']}")
    print(f"  h(Moyale) = {heuristics['Moyale']}")

    # A* from Addis Ababa to Moyale
    astar = AStarSearch(astar_graph, heuristics, "Addis Ababa", "Moyale")
    path, cost, nodes_expanded = astar.search()

    print(f"\n  A* Search — Addis Ababa → Moyale")
    print_path(path, cost)
    print(f"  Nodes expanded: {nodes_expanded}")


# ──────────────────────────────────────────────────────────
#  QUESTION 4: MiniMax Search (Figure 4)
# ──────────────────────────────────────────────────────────

def run_question_4():
    print_separator("QUESTION 4: MiniMax Search (Figure 4 — Adversarial)")

    print("\n  Game Tree Structure:")
    minimax = MiniMaxSearch(game_tree)
    minimax.print_tree()

    print("\n  Running Minimax Algorithm...")
    value, best_action, trace = minimax.search()

    print(f"\n  Minimax Value (root): {value}")
    print(f"  Best Action for Agent: Move to '{best_action}'")
    print(f"\n  Decision Trace (node → backed-up value):")
    for name, val in trace:
        print(f"    {name}: {val}")

    print(f"\n  Interpretation:")
    print(f"  The agent should move to '{best_action}' from Addis Ababa.")
    print(f"  Even with the adversary playing optimally, the agent is")
    print(f"  guaranteed a coffee quality of at least {value}.")


# ──────────────────────────────────────────────────────────
#  Main
# ──────────────────────────────────────────────────────────

if __name__ == "__main__":
    print("╔══════════════════════════════════════════════════════════════════════╗")
    print("║     AI Principles — Traveling Ethiopia Search Problem              ║")
    print("║     Course Project                                                 ║")
    print("╚══════════════════════════════════════════════════════════════════════╝")

    run_question_1()
    run_question_2()
    run_question_3()
    run_question_4()

    print("\n" + "=" * 70)
    print("  All questions completed successfully!")
    print("=" * 70)
