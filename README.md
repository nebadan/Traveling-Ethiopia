# Traveling Ethiopia — AI Principles Course Project

Search algorithms applied to the **Traveling Ethiopia** problem: finding paths between Ethiopian cities using various AI search strategies.

## Repository Structure

```
├── graphs/                         # Graph data (Figures 1–4)
│   ├── figure1_graph.py            # Unweighted adjacency list (83 cities)
│   ├── figure2_graph.py            # Weighted adjacency list (backward costs)
│   ├── figure3_graph.py            # Weighted + heuristic values (A*)
│   └── figure4_graph.py            # Adversarial game tree (Minimax)
│
├── search/                         # Search algorithm implementations
│   ├── search_agent.py             # BFS & DFS
│   ├── ucs.py                      # Uniform Cost Search + Multi-Goal UCS
│   ├── astar.py                    # A* Search
│   └── minimax.py                  # Minimax Search
│
├── main.py                         # Entry point — runs Q1–Q4
├── Figures/                        # Original figure images
│
└── q5_traveling_ethiopia_ros2/     # Q5: ROS2 + Gazebo + Nav2
    ├── urdf/robot.urdf             # Three-wheel robot (diff drive + sensors)
    ├── worlds/ethiopia.sdf         # Gazebo world with city markers
    ├── scripts/city_navigator.py   # BFS → Nav2 autonomous driving
    ├── config/nav2_params.yaml     # Nav2 parameters
    ├── launch/simulation.launch.py # Full launch (Gazebo + Nav2 + RViz)
    └── rviz/visualizer.rviz        # RViz config
```

## Questions

| Q | Topic | Algorithm | Run |
|---|-------|-----------|-----|
| 1 | Unweighted graph | BFS, DFS | `python3 main.py` |
| 2 | Weighted graph | UCS, Multi-Goal UCS | `python3 main.py` |
| 3 | Heuristic graph | A* Search | `python3 main.py` |
| 4 | Game tree | Minimax | `python3 main.py` |
| 5 | Robot simulation | BFS + Nav2 | See below |

## Running Q1–Q4

```bash
python3 main.py
```

## Running Q5 (ROS2 + Gazebo + Nav2)

**Requirements:** ROS2 Jazzy, Gazebo Sim 8, Nav2

```bash
# Copy package to your ROS2 workspace
cp -r q5_traveling_ethiopia_ros2 ~/ros2_ws/src/traveling_ethiopia

# Build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select traveling_ethiopia
source install/setup.bash

# Launch — robot starts at Addis Ababa
ros2 launch traveling_ethiopia simulation.launch.py

# In RViz: click "Nav2 Goal" near any city to start driving
```

## Key Results

- **BFS** finds shortest-hop paths (8 steps: Addis Ababa → Moyale)
- **UCS** finds least-cost path (cost 30: Addis Ababa → Lalibela)
- **A\*** expands fewest nodes via heuristic (cost 27, 8 nodes: Addis Ababa → Moyale)
- **Minimax** selects optimal action under adversary (Adama, guaranteed quality ≥ 6)
- **Nav2** robot physically drives the BFS path in Gazebo simulation
