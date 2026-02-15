#!/usr/bin/env python3
"""
Question 5.3: City Navigator — Interactive RViz Goal Selection + Nav2

Interactive workflow:
  1. Node starts, shows all cities and edges in RViz
  2. User clicks "2D Pose Estimate" in RViz → nearest city = START
  3. User clicks "Nav2 Goal" in RViz → nearest city = GOAL
  4. Node runs BFS to find the path, then drives via Nav2

Topics subscribed:
  /initialpose  — "2D Pose Estimate" button in RViz → sets start city
  /goal_pose    — "Nav2 Goal" button in RViz → sets goal city & starts

Topics published:
  /ethiopia/cities  — city spheres + labels
  /ethiopia/edges   — graph edge lines
  /ethiopia/path    — BFS path arrows (green/cyan/yellow)
  /ethiopia/status  — status text overlay
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from collections import deque
import math


# ──────────────────────────────────────────────────────────────────
#  Figure 5: Relaxed State Space Graph
# ──────────────────────────────────────────────────────────────────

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


def bfs_search(graph, start, goal):
    """BFS returning (path, explored_order)."""
    queue = deque([(start, [start])])
    visited = {start}
    explored = []
    while queue:
        current, path = queue.popleft()
        explored.append(current)
        if current == goal:
            return path, explored
        for nb in graph.get(current, []):
            if nb not in visited:
                visited.add(nb)
                queue.append((nb, path + [nb]))
    return None, explored


def nearest_city(x, y):
    """Find the nearest city to a given (x, y) coordinate."""
    best, best_dist = None, float("inf")
    for city, (cx, cy) in CITY_COORDS.items():
        d = math.hypot(x - cx, y - cy)
        if d < best_dist:
            best, best_dist = city, d
    return best


class CityNavigator(Node):
    """
    Interactive city navigator:
      - Click "2D Pose Estimate" in RViz to set the START city
      - Click "Nav2 Goal" in RViz to set the GOAL city and begin driving
    """

    def __init__(self):
        super().__init__("city_navigator")

        # State — start is always Addis Ababa
        self.start_city = "Addis Ababa"
        self.goal_city = None
        self.path_cities = None
        self.current_leg = 0
        self.navigating = False
        self.journey_complete = False

        # Publishers
        self.city_pub = self.create_publisher(MarkerArray, "/ethiopia/cities", 10)
        self.edge_pub = self.create_publisher(MarkerArray, "/ethiopia/edges", 10)
        self.path_pub = self.create_publisher(MarkerArray, "/ethiopia/path", 10)
        self.status_pub = self.create_publisher(MarkerArray, "/ethiopia/status", 10)

        # Subscriber: RViz goal selection
        self.create_subscription(
            PoseStamped, "/goal_pose",
            self.on_goal_pose, 10
        )

        # Nav2 action client
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # Visualization timer
        self.vis_timer = self.create_timer(1.0, self.publish_visualization)

        self.get_logger().info("=" * 60)
        self.get_logger().info("  CITY NAVIGATOR — Start: Addis Ababa")
        self.get_logger().info("  Click 'Nav2 Goal' in RViz near a city to begin!")
        self.get_logger().info("=" * 60)

    # ── RViz Input Handler ────────────────────────────────────────

    def on_goal_pose(self, msg):
        """Handle 'Nav2 Goal' click → set goal city and start driving."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.goal_city = nearest_city(x, y)

        self.get_logger().info(
            f"🎯 GOAL city set: {self.goal_city} "
            f"(clicked at x={x:.1f}, y={y:.1f})"
        )

        if self.start_city == self.goal_city:
            self.get_logger().warn("Start and goal are the same city!")
            return

        # Run BFS
        self.path_cities, explored = bfs_search(
            GRAPH, self.start_city, self.goal_city
        )

        if self.path_cities is None:
            self.get_logger().error(
                f"No path: {self.start_city} → {self.goal_city}"
            )
            return

        self.current_leg = 0
        self.journey_complete = False
        self.get_logger().info(
            f"BFS path ({len(self.path_cities)-1} steps): "
            f"{' → '.join(self.path_cities)}"
        )
        self.get_logger().info("Starting navigation...")
        self.navigate_to_next_city()

    # ── Nav2 Navigation ──────────────────────────────────────────

    def navigate_to_next_city(self):
        """Send NavigateToPose for the next city."""
        if self.current_leg >= len(self.path_cities) - 1:
            self.journey_complete = True
            self.get_logger().info(
                f"🏁 ARRIVED at {self.goal_city}! "
                f"Visited {len(self.path_cities)} cities."
            )
            self.get_logger().info(
                "Click 'Nav2 Goal' again to start a new journey!"
            )
            return

        next_city = self.path_cities[self.current_leg + 1]
        x, y = CITY_COORDS[next_city]

        # Compute yaw towards target
        curr_x, curr_y = CITY_COORDS[self.path_cities[self.current_leg]]
        yaw = math.atan2(y - curr_y, x - curr_x)

        self.get_logger().info(
            f"[{self.current_leg+1}/{len(self.path_cities)-1}] "
            f"Driving: {self.path_cities[self.current_leg]} → {next_city}"
        )

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 action server not available!")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.navigating = True
        future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self.nav_feedback
        )
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected by Nav2!")
            self.navigating = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)

    def nav_feedback(self, feedback_msg):
        pass

    def nav_result_callback(self, future):
        self.navigating = False
        self.current_leg += 1
        city = self.path_cities[self.current_leg]
        self.get_logger().info(f"✅ Arrived at {city}!")
        # Brief pause then continue
        self.create_timer(1.0, self._continue_journey)

    def _continue_journey(self):
        self.navigate_to_next_city()

    # ── Visualization ────────────────────────────────────────────

    def publish_visualization(self):
        self._publish_cities()
        self._publish_edges()
        self._publish_path()
        self._publish_status()

    def _publish_cities(self):
        markers = MarkerArray()
        mid = 0
        for city, (x, y) in CITY_COORDS.items():
            s = Marker()
            s.header.frame_id = "map"
            s.header.stamp = self.get_clock().now().to_msg()
            s.ns = "cities"
            s.id = mid
            s.type = Marker.SPHERE
            s.action = Marker.ADD
            s.pose.position.x = x
            s.pose.position.y = y
            s.pose.position.z = 0.8
            s.scale.x = s.scale.y = s.scale.z = 0.5

            if city == self.start_city:
                s.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
            elif city == self.goal_city:
                s.color = ColorRGBA(r=0.2, g=1.0, b=0.2, a=1.0)
            elif self.path_cities and city in self.path_cities:
                idx = self.path_cities.index(city)
                if idx <= self.current_leg:
                    s.color = ColorRGBA(r=1.0, g=0.7, b=0.0, a=1.0)
                else:
                    s.color = ColorRGBA(r=1.0, g=1.0, b=0.3, a=0.8)
            else:
                s.color = ColorRGBA(r=0.3, g=0.5, b=0.9, a=0.6)
            markers.markers.append(s)
            mid += 1

            t = Marker()
            t.header.frame_id = "map"
            t.header.stamp = self.get_clock().now().to_msg()
            t.ns = "city_labels"
            t.id = mid
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = x
            t.pose.position.y = y
            t.pose.position.z = 1.6
            t.scale.z = 0.4
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.text = city
            markers.markers.append(t)
            mid += 1

        self.city_pub.publish(markers)

    def _publish_edges(self):
        markers = MarkerArray()
        mid = 0
        seen = set()
        for city, neighbors in GRAPH.items():
            for nb in neighbors:
                key = tuple(sorted([city, nb]))
                if key in seen:
                    continue
                seen.add(key)
                if city not in CITY_COORDS or nb not in CITY_COORDS:
                    continue
                ln = Marker()
                ln.header.frame_id = "map"
                ln.header.stamp = self.get_clock().now().to_msg()
                ln.ns = "edges"
                ln.id = mid
                ln.type = Marker.LINE_STRIP
                ln.action = Marker.ADD
                ln.scale.x = 0.05
                x1, y1 = CITY_COORDS[city]
                x2, y2 = CITY_COORDS[nb]
                ln.points = [
                    Point(x=x1, y=y1, z=0.1),
                    Point(x=x2, y=y2, z=0.1),
                ]
                ln.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.4)
                markers.markers.append(ln)
                mid += 1
        self.edge_pub.publish(markers)

    def _publish_path(self):
        markers = MarkerArray()
        if not self.path_cities:
            # Publish empty to clear old path
            clear = Marker()
            clear.header.frame_id = "map"
            clear.ns = "path"
            clear.action = Marker.DELETEALL
            markers.markers.append(clear)
            self.path_pub.publish(markers)
            return

        for i in range(len(self.path_cities) - 1):
            a, b = self.path_cities[i], self.path_cities[i + 1]
            if a not in CITY_COORDS or b not in CITY_COORDS:
                continue
            ar = Marker()
            ar.header.frame_id = "map"
            ar.header.stamp = self.get_clock().now().to_msg()
            ar.ns = "path"
            ar.id = i
            ar.type = Marker.ARROW
            ar.action = Marker.ADD
            x1, y1 = CITY_COORDS[a]
            x2, y2 = CITY_COORDS[b]
            ar.points = [
                Point(x=x1, y=y1, z=0.3),
                Point(x=x2, y=y2, z=0.3),
            ]
            ar.scale.x = 0.12
            ar.scale.y = 0.25
            ar.scale.z = 0.25
            if i < self.current_leg:
                ar.color = ColorRGBA(r=0.0, g=0.9, b=0.3, a=1.0)
            elif i == self.current_leg and self.navigating:
                ar.color = ColorRGBA(r=0.0, g=1.0, b=1.0, a=1.0)
            else:
                ar.color = ColorRGBA(r=1.0, g=1.0, b=0.3, a=0.6)
            markers.markers.append(ar)
        self.path_pub.publish(markers)

    def _publish_status(self):
        markers = MarkerArray()
        s = Marker()
        s.header.frame_id = "map"
        s.header.stamp = self.get_clock().now().to_msg()
        s.ns = "status"
        s.id = 0
        s.type = Marker.TEXT_VIEW_FACING
        s.action = Marker.ADD
        s.pose.position.x = 0.0
        s.pose.position.y = 5.0
        s.pose.position.z = 3.0
        s.scale.z = 0.5
        s.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)

        if self.journey_complete:
            s.text = f"ARRIVED at {self.goal_city}! Click Nav2 Goal for new trip."
        elif self.path_cities and self.navigating:
            s.text = (
                f"Driving: {self.path_cities[self.current_leg]} → "
                f"{self.path_cities[self.current_leg+1]} "
                f"({self.current_leg+1}/{len(self.path_cities)-1})"
            )
        elif self.goal_city is None:
            s.text = "Start: Addis Ababa — Click 'Nav2 Goal' to set destination"
        else:
            s.text = f"Route: Addis Ababa → {self.goal_city}"

        markers.markers.append(s)
        self.status_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = CityNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
