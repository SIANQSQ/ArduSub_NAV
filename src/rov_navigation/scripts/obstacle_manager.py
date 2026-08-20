#!/usr/bin/env python3
"""Spawn a YAML-defined DAVE obstacle course and publish its RViz/map views."""

import math
import os
from xml.sax.saxutils import escape

import rospy
import yaml
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from tf.transformations import quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray


WORLD_FRAME = "world"
MODEL_PREFIX = "rov_navigation_"


def ned_to_enu(north, east, down):
    """Convert DAVE NED coordinates to Gazebo/RViz world ENU."""
    return east, north, -down


def yaml_config(path):
    with open(path, "r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    if not isinstance(config, dict):
        raise ValueError("Navigation environment config must be a YAML object")
    if not isinstance(config.get("arena"), dict):
        raise ValueError("Navigation environment needs an arena section")
    if not isinstance(config.get("obstacles"), list):
        raise ValueError("Navigation environment needs an obstacles list")
    return config


def color_values(obstacle):
    color = obstacle.get("color", [0.85, 0.25, 0.10, 0.9])
    if not isinstance(color, list) or len(color) != 4:
        raise ValueError("Obstacle color must be [red, green, blue, alpha]")
    return [float(value) for value in color]


def obstacle_vertical_span(obstacle):
    center = obstacle["center_ned"]
    if obstacle["type"] == "box":
        height = float(obstacle["size"][2])
    else:
        height = float(obstacle["height_m"])
    return float(center[2]) - height / 2.0, float(center[2]) + height / 2.0


class ObstacleManager:
    def __init__(self):
        path = rospy.get_param("~config")
        self.config = yaml_config(path)
        self.arena = self.config["arena"]
        self.obstacles = self.config["obstacles"]
        self._validate()

        self.marker_pub = rospy.Publisher(
            "/rov_navigation/obstacle_markers", MarkerArray, queue_size=1, latch=True
        )
        self.map_pub = rospy.Publisher(
            "/rov_navigation/occupancy_grid", OccupancyGrid, queue_size=1, latch=True
        )

        rospy.loginfo("Waiting for Gazebo obstacle services")
        rospy.wait_for_service("/gazebo/spawn_sdf_model")
        rospy.wait_for_service("/gazebo/delete_model")
        self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)

        self._spawn_obstacles()
        self._publish_environment()
        rospy.loginfo(
            "Navigation arena ready: %d obstacle models, %.2f m grid resolution",
            len(self.obstacles), float(self.arena["resolution_m"]),
        )

    def _validate(self):
        required = (
            "north_min", "north_max", "east_min", "east_max", "seafloor_depth",
            "planning_depth", "resolution_m", "robot_radius_m", "safety_margin_m",
        )
        missing = [key for key in required if key not in self.arena]
        if missing:
            raise ValueError("Arena is missing: {}".format(", ".join(missing)))
        if self.arena["north_min"] >= self.arena["north_max"]:
            raise ValueError("arena north_min must be less than north_max")
        if self.arena["east_min"] >= self.arena["east_max"]:
            raise ValueError("arena east_min must be less than east_max")
        if float(self.arena["resolution_m"]) <= 0.0:
            raise ValueError("arena resolution_m must be positive")

        names = set()
        for obstacle in self.obstacles:
            if not isinstance(obstacle, dict):
                raise ValueError("Every obstacle must be an object")
            name = obstacle.get("name")
            if not name or name in names:
                raise ValueError("Every obstacle needs a unique name")
            names.add(name)
            obstacle_type = obstacle.get("type")
            if obstacle_type not in ("box", "cylinder"):
                raise ValueError("{} has unsupported type {}".format(name, obstacle_type))
            center = obstacle.get("center_ned")
            if not isinstance(center, list) or len(center) != 3:
                raise ValueError("{} needs center_ned [N, E, D]".format(name))
            if obstacle_type == "box":
                size = obstacle.get("size")
                if not isinstance(size, list) or len(size) != 3 or min(size) <= 0.0:
                    raise ValueError("{} needs positive size [N, E, D]".format(name))
            else:
                if float(obstacle.get("radius_m", 0.0)) <= 0.0:
                    raise ValueError("{} needs positive radius_m".format(name))
                if float(obstacle.get("height_m", 0.0)) <= 0.0:
                    raise ValueError("{} needs positive height_m".format(name))
            color_values(obstacle)

    def _spawn_obstacles(self):
        for obstacle in self.obstacles:
            model_name = MODEL_PREFIX + obstacle["name"]
            try:
                self.delete_model(model_name)
            except rospy.ServiceException:
                # A missing old model is normal when the arena starts fresh.
                pass

            pose = self._gazebo_pose(obstacle)
            response = self.spawn_model(
                model_name=model_name,
                model_xml=self._model_sdf(model_name, obstacle),
                robot_namespace="/rov_navigation",
                initial_pose=pose,
                reference_frame=WORLD_FRAME,
            )
            if not response.success:
                raise RuntimeError("Could not spawn {}: {}".format(
                    model_name, response.status_message))

    def _gazebo_pose(self, obstacle):
        north, east, down = [float(value) for value in obstacle["center_ned"]]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = ned_to_enu(north, east, down)
        yaw_ned = math.radians(float(obstacle.get("yaw_ned_deg", 0.0)))
        # Gazebo yaw is counter-clockwise from East; NED yaw is clockwise North.
        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, math.pi / 2.0 - yaw_ned)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def _model_sdf(self, model_name, obstacle):
        color = color_values(obstacle)
        color_text = " ".join("{:.5f}".format(value) for value in color)
        if obstacle["type"] == "box":
            north, east, down = [float(value) for value in obstacle["size"]]
            geometry = "<box><size>{:.5f} {:.5f} {:.5f}</size></box>".format(
                east, north, down)
        else:
            geometry = "<cylinder><radius>{:.5f}</radius><length>{:.5f}</length></cylinder>".format(
                float(obstacle["radius_m"]), float(obstacle["height_m"]))

        return """<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='link'>
      <collision name='collision'><geometry>{geometry}</geometry></collision>
      <visual name='visual'>
        <geometry>{geometry}</geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>""".format(name=escape(model_name), geometry=geometry, color=color_text)

    def _publish_environment(self):
        self.marker_pub.publish(self._marker_array())
        self.map_pub.publish(self._occupancy_grid())

    def _marker_array(self):
        now = rospy.Time.now()
        markers = MarkerArray()

        terrain = Marker()
        terrain.header.frame_id = WORLD_FRAME
        terrain.header.stamp = now
        terrain.ns = "terrain"
        terrain.id = 0
        terrain.type = Marker.CUBE
        terrain.action = Marker.ADD
        terrain.pose.position.x = (float(self.arena["east_min"]) + float(self.arena["east_max"])) / 2.0
        terrain.pose.position.y = (float(self.arena["north_min"]) + float(self.arena["north_max"])) / 2.0
        terrain.pose.position.z = -float(self.arena["seafloor_depth"])
        terrain.pose.orientation.w = 1.0
        terrain.scale.x = float(self.arena["east_max"]) - float(self.arena["east_min"])
        terrain.scale.y = float(self.arena["north_max"]) - float(self.arena["north_min"])
        terrain.scale.z = 0.12
        terrain.color.r = 0.22
        terrain.color.g = 0.31
        terrain.color.b = 0.16
        terrain.color.a = 0.45
        markers.markers.append(terrain)

        for index, obstacle in enumerate(self.obstacles, start=1):
            marker = Marker()
            marker.header.frame_id = WORLD_FRAME
            marker.header.stamp = now
            marker.ns = "obstacles"
            marker.id = index
            marker.action = Marker.ADD
            marker.pose = self._gazebo_pose(obstacle)
            if obstacle["type"] == "box":
                marker.type = Marker.CUBE
                north, east, down = [float(value) for value in obstacle["size"]]
                marker.scale.x = east
                marker.scale.y = north
                marker.scale.z = down
            else:
                marker.type = Marker.CYLINDER
                marker.scale.x = 2.0 * float(obstacle["radius_m"])
                marker.scale.y = 2.0 * float(obstacle["radius_m"])
                marker.scale.z = float(obstacle["height_m"])
            color = color_values(obstacle)
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            markers.markers.append(marker)
        return markers

    def _occupancy_grid(self):
        resolution = float(self.arena["resolution_m"])
        north_min = float(self.arena["north_min"])
        north_max = float(self.arena["north_max"])
        east_min = float(self.arena["east_min"])
        east_max = float(self.arena["east_max"])
        width = int(math.ceil((east_max - east_min) / resolution))
        height = int(math.ceil((north_max - north_min) / resolution))

        grid = OccupancyGrid()
        grid.header.stamp = rospy.Time.now()
        grid.header.frame_id = WORLD_FRAME
        grid.info.resolution = resolution
        grid.info.width = width
        grid.info.height = height
        grid.info.origin.position.x = east_min
        grid.info.origin.position.y = north_min
        grid.info.origin.position.z = -float(self.arena["planning_depth"])
        grid.info.origin.orientation.w = 1.0

        inflation = float(self.arena["robot_radius_m"]) + float(self.arena["safety_margin_m"])
        data = []
        for north_index in range(height):
            north = north_min + (north_index + 0.5) * resolution
            for east_index in range(width):
                east = east_min + (east_index + 0.5) * resolution
                occupied = any(
                    self._occupies(north, east, float(self.arena["planning_depth"]), obstacle, inflation)
                    for obstacle in self.obstacles
                )
                data.append(100 if occupied else 0)
        grid.data = data
        return grid

    @staticmethod
    def _occupies(north, east, depth, obstacle, inflation):
        lower, upper = obstacle_vertical_span(obstacle)
        if depth < lower - inflation or depth > upper + inflation:
            return False
        center_north, center_east, _ = [float(value) for value in obstacle["center_ned"]]
        delta_north = north - center_north
        delta_east = east - center_east
        if obstacle["type"] == "cylinder":
            radius = float(obstacle["radius_m"]) + inflation
            return delta_north * delta_north + delta_east * delta_east <= radius * radius

        yaw = math.radians(float(obstacle.get("yaw_ned_deg", 0.0)))
        local_north = math.cos(yaw) * delta_north + math.sin(yaw) * delta_east
        local_east = -math.sin(yaw) * delta_north + math.cos(yaw) * delta_east
        size_north, size_east, _ = [float(value) for value in obstacle["size"]]
        return (
            abs(local_north) <= size_north / 2.0 + inflation
            and abs(local_east) <= size_east / 2.0 + inflation
        )


def main():
    rospy.init_node("obstacle_manager")
    try:
        ObstacleManager()
        rospy.spin()
    except (OSError, ValueError, RuntimeError, rospy.ROSException) as error:
        rospy.logfatal("Navigation obstacle manager failed: %s", error)
        raise


if __name__ == "__main__":
    main()
