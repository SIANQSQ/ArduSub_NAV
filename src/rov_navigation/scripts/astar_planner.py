#!/usr/bin/env python3
"""Static-obstacle A* planner that feeds safe NED waypoints to the ROV controller."""

import heapq
import math
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker


WORLD_FRAME = "world"
NED_FRAME = "dave_world_ned"
WAYPOINT_TOLERANCE_M = 0.35
DEPTH_TOLERANCE_M = 0.30


def load_config(path):
    with open(path, "r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    if not isinstance(config, dict) or not isinstance(config.get("arena"), dict):
        raise ValueError("Planner config must contain an arena section")
    if not isinstance(config.get("obstacles"), list):
        raise ValueError("Planner config must contain an obstacles list")
    return config


def obstacle_span(obstacle):
    center_depth = float(obstacle["center_ned"][2])
    height = (
        float(obstacle["size"][2])
        if obstacle["type"] == "box"
        else float(obstacle["height_m"])
    )
    return center_depth - height / 2.0, center_depth + height / 2.0


class StaticObstacleMap:
    def __init__(self, config):
        self.arena = config["arena"]
        self.obstacles = config["obstacles"]
        self.resolution = float(self.arena["resolution_m"])
        self.north_min = float(self.arena["north_min"])
        self.north_max = float(self.arena["north_max"])
        self.east_min = float(self.arena["east_min"])
        self.east_max = float(self.arena["east_max"])
        self.width = int(math.ceil((self.east_max - self.east_min) / self.resolution))
        self.height = int(math.ceil((self.north_max - self.north_min) / self.resolution))
        self.inflation = (
            float(self.arena["robot_radius_m"])
            + float(self.arena["safety_margin_m"])
        )

    def cell_for(self, north, east):
        east_index = int(math.floor((east - self.east_min) / self.resolution))
        north_index = int(math.floor((north - self.north_min) / self.resolution))
        if not self.in_bounds((east_index, north_index)):
            return None
        return east_index, north_index

    def point_for(self, cell):
        east_index, north_index = cell
        return np.array([
            self.north_min + (north_index + 0.5) * self.resolution,
            self.east_min + (east_index + 0.5) * self.resolution,
        ])

    def in_bounds(self, cell):
        east_index, north_index = cell
        return 0 <= east_index < self.width and 0 <= north_index < self.height

    def occupied(self, cell, depth):
        if not self.in_bounds(cell):
            return True
        north, east = self.point_for(cell)
        return any(self._inside(north, east, depth, obstacle) for obstacle in self.obstacles)

    def _inside(self, north, east, depth, obstacle):
        lower, upper = obstacle_span(obstacle)
        if depth < lower - self.inflation or depth > upper + self.inflation:
            return False

        center_north, center_east, _ = [float(value) for value in obstacle["center_ned"]]
        delta_north = north - center_north
        delta_east = east - center_east
        if obstacle["type"] == "cylinder":
            radius = float(obstacle["radius_m"]) + self.inflation
            return delta_north * delta_north + delta_east * delta_east <= radius * radius

        yaw = math.radians(float(obstacle.get("yaw_ned_deg", 0.0)))
        local_north = math.cos(yaw) * delta_north + math.sin(yaw) * delta_east
        local_east = -math.sin(yaw) * delta_north + math.cos(yaw) * delta_east
        size_north, size_east, _ = [float(value) for value in obstacle["size"]]
        return (
            abs(local_north) <= size_north / 2.0 + self.inflation
            and abs(local_east) <= size_east / 2.0 + self.inflation
        )

    def neighbours(self, cell, depth):
        east_index, north_index = cell
        for east_step, north_step in (
            (-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0),
            (-1, 1), (0, 1), (1, 1),
        ):
            neighbour = east_index + east_step, north_index + north_step
            if self.occupied(neighbour, depth):
                continue
            # Do not cut diagonally through an inflated obstacle corner.
            if east_step and north_step:
                if self.occupied((east_index + east_step, north_index), depth):
                    continue
                if self.occupied((east_index, north_index + north_step), depth):
                    continue
            yield neighbour, math.hypot(east_step, north_step)


def astar(grid, start, goal, depth):
    if start is None or goal is None:
        raise ValueError("Start or goal is outside the navigation arena")
    if grid.occupied(start, depth):
        raise ValueError("Start lies inside an inflated obstacle")
    if grid.occupied(goal, depth):
        raise ValueError("Goal lies inside an inflated obstacle")

    frontier = [(0.0, start)]
    came_from = {start: None}
    cost = {start: 0.0}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal:
            cells = []
            while current is not None:
                cells.append(current)
                current = came_from[current]
            return list(reversed(cells))

        for neighbour, step_cost in grid.neighbours(current, depth):
            new_cost = cost[current] + step_cost
            if neighbour in cost and new_cost >= cost[neighbour]:
                continue
            cost[neighbour] = new_cost
            priority = new_cost + math.hypot(
                goal[0] - neighbour[0], goal[1] - neighbour[1]
            )
            heapq.heappush(frontier, (priority, neighbour))
            came_from[neighbour] = current
    raise ValueError("No collision-free path exists for this goal")


def line_is_free(grid, start, finish, depth):
    """Test a straight line at half-cell increments against inflated cells."""
    start_point = grid.point_for(start)
    finish_point = grid.point_for(finish)
    distance = float(np.linalg.norm(finish_point - start_point))
    samples = max(1, int(math.ceil(2.0 * distance / grid.resolution)))
    for index in range(samples + 1):
        point = start_point + (finish_point - start_point) * index / samples
        cell = grid.cell_for(point[0], point[1])
        if cell is None or grid.occupied(cell, depth):
            return False
    return True


def simplify_cells(grid, cells, depth):
    """Replace grid stair-steps with the fewest visible collision-free turns."""
    if len(cells) <= 2:
        return cells
    result = [cells[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        furthest = anchor + 1
        for candidate in range(anchor + 1, len(cells)):
            if line_is_free(grid, cells[anchor], cells[candidate], depth):
                furthest = candidate
            else:
                break
        result.append(cells[furthest])
        anchor = furthest
    return result


class AStarPlanner:
    def __init__(self):
        self.grid = StaticObstacleMap(load_config(rospy.get_param("~config")))
        self.position_ned = None
        self.goal_ned = None
        self.route = []
        self.route_index = 0
        self.last_target_publish_at = 0.0

        self.target_pub = rospy.Publisher(
            "/companion/target_position_ned", PointStamped, queue_size=1
        )
        self.path_pub = rospy.Publisher(
            "/rov_navigation/planned_path", Path, queue_size=1, latch=True
        )
        self.marker_pub = rospy.Publisher(
            "/rov_navigation/planner_markers", Marker, queue_size=1, latch=True
        )
        rospy.Subscriber(
            "/companion/dave_position_ned", PointStamped,
            self.position_callback, queue_size=1,
        )
        rospy.Subscriber(
            "/rov_navigation/goal_ned", PointStamped,
            self.goal_callback, queue_size=1,
        )
        rospy.Timer(rospy.Duration(0.2), self.advance_route)
        rospy.loginfo("A* planner ready; submit goals on /rov_navigation/goal_ned")

    def position_callback(self, message):
        self.position_ned = np.array([
            message.point.x, message.point.y, message.point.z,
        ], dtype=float)
        if self.goal_ned is not None and not self.route:
            self.plan()

    def goal_callback(self, message):
        goal = np.array([
            message.point.x, message.point.y, message.point.z,
        ], dtype=float)
        if (
            self.goal_ned is not None
            and self.route
            and np.allclose(goal, self.goal_ned, atol=1e-4)
        ):
            return
        self.goal_ned = goal
        self.route = []
        self.route_index = 0
        self.plan()

    def plan(self):
        if self.position_ned is None or self.goal_ned is None:
            rospy.loginfo("Planner is waiting for current position")
            return
        try:
            cells = astar(
                self.grid,
                self.grid.cell_for(self.position_ned[0], self.position_ned[1]),
                self.grid.cell_for(self.goal_ned[0], self.goal_ned[1]),
                self.goal_ned[2],
            )
        except ValueError as error:
            rospy.logerr("Planner rejected goal: %s", error)
            self.publish_empty_path()
            return

        cells = simplify_cells(self.grid, cells, self.goal_ned[2])
        route = []
        for cell in cells[1:-1]:
            north, east = self.grid.point_for(cell)
            route.append(np.array([north, east, self.goal_ned[2]], dtype=float))
        route.append(self.goal_ned.copy())
        self.route = route
        self.route_index = 0
        self.publish_path()
        rospy.loginfo(
            "Planned %d safe waypoint(s) from N=%.2f E=%.2f to N=%.2f E=%.2f",
            len(route), self.position_ned[0], self.position_ned[1],
            self.goal_ned[0], self.goal_ned[1],
        )
        self.publish_current_waypoint()

    def advance_route(self, _event):
        if self.position_ned is None or not self.route:
            return
        waypoint = self.route[self.route_index]
        horizontal_error = float(np.linalg.norm((waypoint - self.position_ned)[:2]))
        depth_error = abs(float(waypoint[2] - self.position_ned[2]))
        if horizontal_error > WAYPOINT_TOLERANCE_M or depth_error > DEPTH_TOLERANCE_M:
            if time.monotonic() - self.last_target_publish_at >= 1.0:
                self.publish_current_waypoint()
            return

        if self.route_index + 1 < len(self.route):
            self.route_index += 1
            rospy.loginfo("Reached planner waypoint; advancing to %d/%d",
                          self.route_index + 1, len(self.route))
            self.publish_current_waypoint()
        else:
            rospy.loginfo_throttle(10.0, "Navigation goal reached; holding position")

    def publish_current_waypoint(self):
        if not self.route:
            return
        waypoint = self.route[self.route_index]
        message = PointStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = NED_FRAME
        message.point.x, message.point.y, message.point.z = waypoint
        self.target_pub.publish(message)
        self.last_target_publish_at = time.monotonic()
        rospy.loginfo("Controller target %d/%d: N=%.2f E=%.2f D=%.2f",
                      self.route_index + 1, len(self.route), *waypoint)

    def publish_empty_path(self):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = WORLD_FRAME
        self.path_pub.publish(path)

    def publish_path(self):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = WORLD_FRAME
        path_points = []
        if self.position_ned is not None:
            path_points.append(self.position_ned)
        path_points.extend(self.route)
        for waypoint in path_points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = waypoint[1]
            pose.pose.position.y = waypoint[0]
            pose.pose.position.z = -waypoint[2]
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

        marker = Marker()
        marker.header = path.header
        marker.ns = "planner_goal"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = self.goal_ned[1]
        marker.pose.position.y = self.goal_ned[0]
        marker.pose.position.z = -self.goal_ned[2]
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.7
        marker.color.r = 0.1
        marker.color.g = 0.95
        marker.color.b = 0.2
        marker.color.a = 1.0
        self.marker_pub.publish(marker)


def main():
    rospy.init_node("astar_planner")
    try:
        AStarPlanner()
        rospy.spin()
    except (OSError, ValueError) as error:
        rospy.logfatal("A* planner failed: %s", error)
        raise


if __name__ == "__main__":
    main()
