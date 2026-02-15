"""
Figure 4: Traveling Ethiopia — Adversarial Search Problem

This module provides the game tree for the Minimax algorithm.
The adversary (MIN player) is positioned at Addis Ababa (initial state).
The agent (MAX player) wants to reach the city with the best coffee quality.

Tree structure:
  - Addis Ababa (MAX) -> [Ambo, Adama, Diredawa] -- adversary blocks here
    - Ambo (MIN) -> [Gedo, Nekemte]
      - Gedo (MAX) -> [Shambu(4), Fincha(5)]
      - Nekemte (MAX) -> [Gimbi(8), Limu(8)]
    - Adama (MIN) -> [Buta Jirra, Mojo, Wolkite]
      - Buta Jirra (MAX) -> [Worabe, Hossana]
        - Worabe (MIN) -> [Limu(8), Hossana(6)]   -- Note: Limu appears twice
        - Hossana (Terminal) -> utility 6
      - Mojo (MAX) -> [Dilla(9), Kaffa(7)]
      - Wolkite (MAX) -> [Bench Maji(5), Tepi(6), Durame(5)]
    - Diredawa (MIN) -> [Harar(10), Chiro(6)]

Terminal nodes (pink) have utility values representing coffee quality.
"""

# Game tree represented as nested dictionary
# Each node is: {"name": str, "type": "max"|"min"|"terminal", "children": [...], "utility": int (if terminal)}

game_tree = {
    "name": "Addis Ababa",
    "type": "max",      # Agent moves first (MAX)
    "children": [
        {
            "name": "Ambo",
            "type": "min",   # Adversary's turn
            "children": [
                {
                    "name": "Gedo",
                    "type": "max",
                    "children": [
                        {"name": "Shambu", "type": "terminal", "utility": 4, "children": []},
                        {"name": "Fincha", "type": "terminal", "utility": 5, "children": []},
                    ]
                },
                {
                    "name": "Nekemte",
                    "type": "max",
                    "children": [
                        {"name": "Gimbi", "type": "terminal", "utility": 8, "children": []},
                        {"name": "Limu", "type": "terminal", "utility": 8, "children": []},
                    ]
                },
            ]
        },
        {
            "name": "Adama",
            "type": "min",   # Adversary's turn
            "children": [
                {
                    "name": "Buta Jirra",
                    "type": "max",
                    "children": [
                        {
                            "name": "Worabe",
                            "type": "min",
                            "children": [
                                {"name": "Limu", "type": "terminal", "utility": 8, "children": []},
                                {"name": "Hossana", "type": "terminal", "utility": 6, "children": []},
                            ]
                        },
                        {"name": "Hossana", "type": "terminal", "utility": 6, "children": []},
                    ]
                },
                {
                    "name": "Mojo",
                    "type": "max",
                    "children": [
                        {"name": "Dilla", "type": "terminal", "utility": 9, "children": []},
                        {"name": "Kaffa", "type": "terminal", "utility": 7, "children": []},
                    ]
                },
                {
                    "name": "Wolkite",
                    "type": "max",
                    "children": [
                        {"name": "Bench Maji", "type": "terminal", "utility": 5, "children": []},
                        {"name": "Tepi", "type": "terminal", "utility": 6, "children": []},
                        {"name": "Durame", "type": "terminal", "utility": 5, "children": []},
                    ]
                },
            ]
        },
        {
            "name": "Diredawa",
            "type": "min",   # Adversary's turn
            "children": [
                {"name": "Harar", "type": "terminal", "utility": 10, "children": []},
                {"name": "Chiro", "type": "terminal", "utility": 6, "children": []},
            ]
        },
    ]
}
