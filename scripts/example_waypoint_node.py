#!/usr/bin/env python3
"""Example companion node that sends DAVE relative NED waypoints in sequence."""

import time

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped


# Edit only this list for a new relative mission: [North, East, Down] metres.
# A Down offset of 0.0 keeps the depth selected by the position controller.
WAYPOINTS_RELATIVE_NED = [
    [1.0, 0.0, 0.0],
    [1.0, 1.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0],
]

HORIZONTAL_TOLERANCE_M = 0.25
DEPTH_TOLERANCE_M = 0.25
WAYPOINT_TIMEOUT_S = 180.0


def current_position():
    message = rospy.wait_for_message(
        "/companion/dave_position_ned", PointStamped, timeout=5.0
    )
    return np.array([message.point.x, message.point.y, message.point.z])


def publish_goal(publisher, target):
    message = PointStamped()
    message.header.frame_id = "dave_world_ned"
    message.point.x = target[0]
    message.point.y = target[1]
    message.point.z = target[2]

    # The companion controller stores the goal after receipt. Repeating it for
    # one second avoids losing a first ROS message during publisher startup.
    rate = rospy.Rate(10)
    for _ in range(10):
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        rate.sleep()


def wait_until_reached(target):
    deadline = time.monotonic() + WAYPOINT_TIMEOUT_S
    while not rospy.is_shutdown():
        position = current_position()
        horizontal_error = float(np.linalg.norm((target - position)[:2]))
        depth_error = abs(float(target[2] - position[2]))
        if (
            horizontal_error <= HORIZONTAL_TOLERANCE_M
            and depth_error <= DEPTH_TOLERANCE_M
        ):
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(
                "Timed out at N={:.2f} E={:.2f} D={:.2f}".format(*position)
            )


def main():
    rospy.init_node("example_dave_waypoint_node")
    publisher = rospy.Publisher(
        "/companion/target_position_ned", PointStamped, queue_size=1
    )

    origin = current_position()
    rospy.loginfo(
        "Mission origin: N=%.2f E=%.2f D=%.2f", *origin
    )
    for index, offset in enumerate(WAYPOINTS_RELATIVE_NED, start=1):
        target = origin + np.asarray(offset, dtype=float)
        rospy.loginfo(
            "Sending waypoint %d/%d: N=%.2f E=%.2f D=%.2f",
            index, len(WAYPOINTS_RELATIVE_NED), *target
        )
        publish_goal(publisher, target)
        wait_until_reached(target)
        rospy.loginfo("Reached waypoint %d/%d", index, len(WAYPOINTS_RELATIVE_NED))

    rospy.loginfo("Waypoint mission complete; controller holds the final point")


if __name__ == "__main__":
    main()
