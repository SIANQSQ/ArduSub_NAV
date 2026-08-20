#!/usr/bin/env python3
"""Build a 2-D world occupancy map from the simulated forward sonar scan."""

import math

import numpy as np
import rospy
import tf
import yaml
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan


WORLD_FRAME = "world"


def load_arena(path):
    with open(path, "r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    arena = config.get("arena") if isinstance(config, dict) else None
    required = ("north_min", "north_max", "east_min", "east_max", "planning_depth", "resolution_m")
    if not isinstance(arena, dict) or any(key not in arena for key in required):
        raise ValueError("Sonar mapper config needs a complete arena section")
    return arena


class SonarMapper:
    def __init__(self):
        self.arena = load_arena(rospy.get_param("~config"))
        self.resolution = float(rospy.get_param("~resolution", self.arena["resolution_m"]))
        self.east_min = float(self.arena["east_min"])
        self.east_max = float(self.arena["east_max"])
        self.north_min = float(self.arena["north_min"])
        self.north_max = float(self.arena["north_max"])
        self.width = int(math.ceil((self.east_max - self.east_min) / self.resolution))
        self.height = int(math.ceil((self.north_max - self.north_min) / self.resolution))
        self.free_update = float(rospy.get_param("~free_update", -0.45))
        self.hit_update = float(rospy.get_param("~hit_update", 2.5))
        self.min_log_odds = float(rospy.get_param("~min_log_odds", -8.0))
        self.max_log_odds = float(rospy.get_param("~max_log_odds", 12.0))
        self.publish_rate = float(rospy.get_param("~publish_rate", 4.0))
        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)
        self.listener = tf.TransformListener()
        self.map_pub = rospy.Publisher(
            "/rov_navigation/sonar_occupancy_grid", OccupancyGrid, queue_size=1, latch=True
        )
        topic = rospy.get_param("~sonar_topic", "/rexrov/sonar")
        self.sonar_frame = rospy.get_param("~sonar_frame", "rexrov/sonar_link")
        rospy.Subscriber(topic, LaserScan, self.scan_callback, queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.publish_map)
        rospy.loginfo("Sonar mapper listening on %s; publishing /rov_navigation/sonar_occupancy_grid", topic)

    def world_to_cell(self, east, north):
        column = int(math.floor((east - self.east_min) / self.resolution))
        row = int(math.floor((north - self.north_min) / self.resolution))
        if 0 <= column < self.width and 0 <= row < self.height:
            return row, column
        return None

    def update_cell(self, east, north, update):
        cell = self.world_to_cell(east, north)
        if cell is None:
            return
        row, column = cell
        self.log_odds[row, column] = np.clip(
            self.log_odds[row, column] + update,
            self.min_log_odds,
            self.max_log_odds,
        )

    def scan_callback(self, scan):
        stamp = scan.header.stamp if not scan.header.stamp.is_zero() else rospy.Time(0)
        translation, rotation = self.lookup_sensor_transform(scan.header.frame_id, stamp)
        if translation is None:
            return

        rotation_matrix = tf.transformations.quaternion_matrix(rotation)[:3, :3]
        sensor_origin = np.array(translation[:3], dtype=float)
        stride = max(1, len(scan.ranges) // 256)
        for index in range(0, len(scan.ranges), stride):
            measurement = scan.ranges[index]
            hit = math.isfinite(measurement) and scan.range_min <= measurement < scan.range_max
            ray_length = measurement if hit else scan.range_max
            if not math.isfinite(ray_length) or ray_length <= scan.range_min:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            direction = rotation_matrix.dot(np.array([math.cos(angle), math.sin(angle), 0.0]))
            samples = max(1, int(ray_length / self.resolution))
            # Ray tracing marks observed water as free. The final cell is reserved for a hit.
            free_samples = samples - 1 if hit else samples
            for step in range(1, free_samples + 1):
                point = sensor_origin + direction * (ray_length * step / samples)
                self.update_cell(point[0], point[1], self.free_update)
            if hit:
                point = sensor_origin + direction * ray_length
                self.update_cell(point[0], point[1], self.hit_update)

    def lookup_sensor_transform(self, message_frame, stamp):
        """Resolve legacy Gazebo's un-namespaced frameName to the URDF link."""
        raw_frame = message_frame.lstrip("/")
        candidates = [raw_frame, self.sonar_frame.lstrip("/")]
        if "/" not in raw_frame:
            candidates.append("rexrov/" + raw_frame)
        for frame in dict.fromkeys(candidates):
            try:
                return self.listener.lookupTransform(WORLD_FRAME, frame, stamp)
            except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                pass
        rospy.logwarn_throttle(
            5.0,
            "Sonar mapper is waiting for TF from %s (or %s) to world",
            raw_frame,
            self.sonar_frame,
        )
        return None, None

    def publish_map(self, _event):
        grid = OccupancyGrid()
        grid.header.stamp = rospy.Time.now()
        grid.header.frame_id = WORLD_FRAME
        grid.info.resolution = self.resolution
        grid.info.width = self.width
        grid.info.height = self.height
        grid.info.origin.position.x = self.east_min
        grid.info.origin.position.y = self.north_min
        grid.info.origin.position.z = -float(self.arena["planning_depth"])
        grid.info.origin.orientation.w = 1.0

        data = np.full((self.height, self.width), -1, dtype=np.int8)
        data[self.log_odds < -1.0] = 0
        data[self.log_odds > 1.5] = 100
        grid.data = data.ravel().tolist()
        self.map_pub.publish(grid)


def main():
    rospy.init_node("sonar_mapping")
    try:
        SonarMapper()
        rospy.spin()
    except (OSError, ValueError, rospy.ROSException) as error:
        rospy.logfatal("Sonar mapping failed: %s", error)
        raise


if __name__ == "__main__":
    main()
