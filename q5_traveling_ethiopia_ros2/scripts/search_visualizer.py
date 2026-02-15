#!/usr/bin/env python3
"""
Question 5.3: Search Visualizer Node

A ROS2 node that uses BFS (uninformed search) to find a path between
cities in the Figure 5 relaxed state space graph, then publishes
visualization markers to RViz2 showing:
  - City locations as sphere markers with labels
  - Graph edges as thin lines
  - The search path as thick colored lines (animated step-by-step)

Usage (after building and sourcing):
    ros2 run traveling_ethiopia search_visualizer.py
    ros2 run traveling_ethiopia search_visualizer.py --ros-args -p initial_state:=Jimma -p goal_state:=Harar
"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from collections import deque
import time


# ──────────────────────────────────────────────────────────────────
#  Figure 5: Relaxed State Space Graph — Adjacency List + Coords
# ──────────────────────────────────────────────────────────────────

# City coordinates (x, y) in the Gazebo world — Cartesian system
CITY_COORDS = {
    "Addis Ababa":  (0.0, 0.0),
    "Ambo":         (-3.0, 1.0),
    "Nekemte":      (-6.0, 2.0),
    "Gimbi":        (-8.0, 3.0),
    "Dembi Dollo":  (-10.0, 2.0),
    "Bedelle":      (-6.0, 0.0),
    "Gore":         (-8.0, -1.0),
    "Gambella":     (-10.0, -1.0),
    "Jimma":        (-5.0, -2.0),
    "Tepi":         (-7.0, -3.0),
    "Bonga":        (-6.0, -3.0),
    "Mezan Teferi": (-7.0, -4.0),
    "Dawro":        (-5.0, -5.0),
    "Wolkite":      (-3.0, -1.0),
    "Hossana":      (-3.0, -3.0),
    "Worabe":       (-2.0, -2.0),
    "Wolaita Sodo": (-3.0, -5.0),
    "Hawassa":      (-1.0, -5.0),
    "Shashemene":   (0.0, -4.0),
    "Adama":        (2.0, -1.0),
    "Matahara":     (3.0, -1.0),
    "Buta Jirra":   (-1.0, -2.0),
    "Batu":         (0.0, -2.5),
    "Assella":      (2.0, -3.0),
    "Assasa":       (3.0, -4.0),
    "Dodolla":      (2.0, -5.0),
    "Bale":         (4.0, -6.0),
    "Goba":         (5.0, -5.0),
    "Sof Oumer":    (7.0, -5.0),
    "Kebri Dehar":  (9.0, -4.0),
    "Dega Habur":   (9.0, -2.0),
    "Gode":         (10.0, -6.0),
    "Debre Birhan": (1.0, 2.0),
    "Awash":        (4.0, 0.0),
    "Chiro":        (5.0, 1.0),
    "Dire Dawa":    (6.0, 1.0),
    "Harar":        (7.0, 1.0),
    "Babile":       (8.0, 0.0),
    "Jigjiga":      (9.0, 0.0),
    "Dilla":        (-1.0, -7.0),
    "Arba Minch":   (-3.0, -8.0),
}

# Adjacency list for Figure 5 (Relaxed graph — unweighted)
GRAPH = {
    "Addis Ababa":  ["Ambo", "Adama", "Debre Birhan"],
    "Ambo":         ["Addis Ababa", "Wolkite", "Nekemte"],
    "Nekemte":      ["Ambo", "Bedelle", "Gimbi"],
    "Gimbi":        ["Nekemte", "Dembi Dollo"],
    "Dembi Dollo":  ["Gimbi", "Gambella"],
    "Bedelle":      ["Nekemte", "Gore", "Jimma"],
    "Gore":         ["Bedelle", "Tepi", "Gambella"],
    "Gambella":     ["Gore", "Dembi Dollo"],
    "Jimma":        ["Bedelle", "Bonga", "Wolkite", "Hossana", "Tepi"],
    "Tepi":         ["Gore", "Bonga", "Jimma"],
    "Bonga":        ["Tepi", "Jimma", "Mezan Teferi", "Dawro"],
    "Mezan Teferi": ["Bonga"],
    "Dawro":        ["Bonga", "Wolaita Sodo"],
    "Wolkite":      ["Ambo", "Jimma", "Worabe", "Buta Jirra"],
    "Hossana":      ["Jimma", "Worabe", "Wolaita Sodo"],
    "Worabe":       ["Wolkite", "Hossana", "Buta Jirra"],
    "Wolaita Sodo": ["Hossana", "Dawro", "Arba Minch", "Hawassa"],
    "Hawassa":      ["Wolaita Sodo", "Shashemene", "Dilla"],
    "Shashemene":   ["Hawassa", "Batu", "Assasa", "Dodolla"],
    "Adama":        ["Addis Ababa", "Matahara", "Batu", "Assella"],
    "Matahara":     ["Adama", "Awash"],
    "Buta Jirra":   ["Wolkite", "Worabe", "Batu"],
    "Batu":         ["Buta Jirra", "Adama", "Shashemene", "Assella"],
    "Assella":      ["Adama", "Batu", "Assasa"],
    "Assasa":       ["Assella", "Shashemene", "Dodolla"],
    "Dodolla":      ["Shashemene", "Assasa", "Bale"],
    "Bale":         ["Dodolla", "Goba", "Sof Oumer"],
    "Goba":         ["Bale", "Sof Oumer", "Kebri Dehar"],
    "Sof Oumer":    ["Bale", "Goba", "Kebri Dehar"],
    "Kebri Dehar":  ["Goba", "Sof Oumer", "Dega Habur", "Gode"],
    "Dega Habur":   ["Kebri Dehar", "Jigjiga"],
    "Gode":         ["Kebri Dehar"],
    "Debre Birhan": ["Addis Ababa"],
    "Awash":        ["Matahara", "Chiro", "Dire Dawa"],
    "Chiro":        ["Awash", "Dire Dawa"],
    "Dire Dawa":    ["Awash", "Chiro", "Harar"],
    "Harar":        ["Dire Dawa", "Babile"],
    "Babile":       ["Harar", "Jigjiga", "Dega Habur"],
    "Jigjiga":      ["Babile", "Dega Habur"],
    "Dilla":        ["Hawassa", "Arba Minch"],
    "Arba Minch":   ["Wolaita Sodo", "Dilla"],
}


# ──────────────────────────────────────────────────────────────────
#  BFS Search (Uninformed)
# ──────────────────────────────────────────────────────────────────

def bfs_search(graph, start, goal):
    """
    Breadth-First Search on the relaxed graph.

    Returns:
        tuple: (path, explored_order) — the solution path and the
               order in which nodes were explored.
    """
    queue = deque([(start, [start])])
    visited = {start}
    explored_order = []

    while queue:
        current, path = queue.popleft()
        explored_order.append(current)

        if current == goal:
            return path, explored_order

        for neighbor in graph.get(current, []):
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, path + [neighbor]))

    return None, explored_order


# ──────────────────────────────────────────────────────────────────
#  ROS2 Visualization Node
# ──────────────────────────────────────────────────────────────────

class SearchVisualizer(Node):
    """
    ROS2 node that visualizes the Traveling Ethiopia search problem
    in RViz2 using MarkerArray messages.

    Publishes:
      - /ethiopia/cities   — city markers (spheres + text)
      - /ethiopia/edges    — graph edges (line strips)
      - /ethiopia/path     — search result path (thick arrows)
      - /ethiopia/explored — explored nodes during search
    """

    def __init__(self):
        super().__init__("search_visualizer")

        # Parameters
        self.declare_parameter("initial_state", "Addis Ababa")
        self.declare_parameter("goal_state", "Harar")
        self.declare_parameter("strategy", "bfs")

        self.initial = self.get_parameter("initial_state").value
        self.goal = self.get_parameter("goal_state").value
        self.strategy = self.get_parameter("strategy").value

        # Publishers
        self.city_pub = self.create_publisher(MarkerArray, "/ethiopia/cities", 10)
        self.edge_pub = self.create_publisher(MarkerArray, "/ethiopia/edges", 10)
        self.path_pub = self.create_publisher(MarkerArray, "/ethiopia/path", 10)
        self.explored_pub = self.create_publisher(MarkerArray, "/ethiopia/explored", 10)

        self.get_logger().info(
            f"Search Visualizer started: {self.initial} → {self.goal} ({self.strategy})"
        )

        # Run search
        self.path, self.explored = bfs_search(GRAPH, self.initial, self.goal)

        if self.path:
            self.get_logger().info(f"Path found: {' → '.join(self.path)}")
            self.get_logger().info(f"Steps: {len(self.path) - 1}")
            self.get_logger().info(f"Nodes explored: {len(self.explored)}")
        else:
            self.get_logger().warn(f"No path found from {self.initial} to {self.goal}!")

        # Publish visualization on a timer
        self.path_step = 0
        self.timer = self.create_timer(0.5, self.publish_markers)

    def publish_markers(self):
        """Publish all visualization markers."""
        self.publish_cities()
        self.publish_edges()
        self.publish_explored()
        if self.path:
            self.publish_path()

    def publish_cities(self):
        """Publish city location spheres and text labels."""
        markers = MarkerArray()
        marker_id = 0

        for city, (x, y) in CITY_COORDS.items():
            # Sphere marker for city
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = "cities"
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = x
            sphere.pose.position.y = y
            sphere.pose.position.z = 0.8
            sphere.scale.x = 0.5
            sphere.scale.y = 0.5
            sphere.scale.z = 0.5

            # Color: red for initial, green for goal, blue for others
            if city == self.initial:
                sphere.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
            elif city == self.goal:
                sphere.color = ColorRGBA(r=0.2, g=1.0, b=0.2, a=1.0)
            elif self.path and city in self.path:
                sphere.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0)
            else:
                sphere.color = ColorRGBA(r=0.3, g=0.5, b=0.9, a=0.8)

            sphere.lifetime.sec = 0
            markers.markers.append(sphere)
            marker_id += 1

            # Text label
            text = Marker()
            text.header.frame_id = "map"
            text.header.stamp = self.get_clock().now().to_msg()
            text.ns = "city_labels"
            text.id = marker_id
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = x
            text.pose.position.y = y
            text.pose.position.z = 1.6
            text.scale.z = 0.4
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text.text = city
            text.lifetime.sec = 0
            markers.markers.append(text)
            marker_id += 1

        self.city_pub.publish(markers)

    def publish_edges(self):
        """Publish graph edges as line strips."""
        markers = MarkerArray()
        marker_id = 0
        published_edges = set()

        for city, neighbors in GRAPH.items():
            for neighbor in neighbors:
                edge_key = tuple(sorted([city, neighbor]))
                if edge_key in published_edges:
                    continue
                published_edges.add(edge_key)

                if city not in CITY_COORDS or neighbor not in CITY_COORDS:
                    continue

                line = Marker()
                line.header.frame_id = "map"
                line.header.stamp = self.get_clock().now().to_msg()
                line.ns = "edges"
                line.id = marker_id
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.scale.x = 0.05  # Line width

                x1, y1 = CITY_COORDS[city]
                x2, y2 = CITY_COORDS[neighbor]

                p1 = Point(x=x1, y=y1, z=0.3)
                p2 = Point(x=x2, y=y2, z=0.3)
                line.points = [p1, p2]
                line.color = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.5)
                line.lifetime.sec = 0
                markers.markers.append(line)
                marker_id += 1

        self.edge_pub.publish(markers)

    def publish_explored(self):
        """Publish explored nodes as expanding rings."""
        markers = MarkerArray()

        for i, city in enumerate(self.explored):
            if city not in CITY_COORDS:
                continue

            ring = Marker()
            ring.header.frame_id = "map"
            ring.header.stamp = self.get_clock().now().to_msg()
            ring.ns = "explored"
            ring.id = i
            ring.type = Marker.CYLINDER
            ring.action = Marker.ADD

            x, y = CITY_COORDS[city]
            ring.pose.position.x = x
            ring.pose.position.y = y
            ring.pose.position.z = 0.05
            ring.scale.x = 0.8
            ring.scale.y = 0.8
            ring.scale.z = 0.05
            ring.color = ColorRGBA(r=0.9, g=0.5, b=0.1, a=0.3)
            ring.lifetime.sec = 0
            markers.markers.append(ring)

        self.explored_pub.publish(markers)

    def publish_path(self):
        """Publish the solution path as animated thick arrows."""
        markers = MarkerArray()

        # Animate: show one more segment each tick
        if self.path_step < len(self.path) - 1:
            self.path_step += 1

        for i in range(self.path_step):
            city_a = self.path[i]
            city_b = self.path[i + 1]

            if city_a not in CITY_COORDS or city_b not in CITY_COORDS:
                continue

            arrow = Marker()
            arrow.header.frame_id = "map"
            arrow.header.stamp = self.get_clock().now().to_msg()
            arrow.ns = "path"
            arrow.id = i
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD

            x1, y1 = CITY_COORDS[city_a]
            x2, y2 = CITY_COORDS[city_b]

            p1 = Point(x=x1, y=y1, z=0.5)
            p2 = Point(x=x2, y=y2, z=0.5)
            arrow.points = [p1, p2]

            arrow.scale.x = 0.15  # Shaft diameter
            arrow.scale.y = 0.3   # Head diameter
            arrow.scale.z = 0.3   # Head length
            arrow.color = ColorRGBA(r=0.0, g=1.0, b=0.4, a=1.0)
            arrow.lifetime.sec = 0
            markers.markers.append(arrow)

        self.path_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = SearchVisualizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
