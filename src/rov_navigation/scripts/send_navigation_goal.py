#!/usr/bin/env python3
"""Submit one absolute or relative NED goal to the ROV A* planner."""

import argparse

import rospy
from geometry_msgs.msg import PointStamped


def main():
    parser = argparse.ArgumentParser(
        description="Send a goal to /rov_navigation/goal_ned"
    )
    parser.add_argument("--north", type=float, required=True, help="North metres")
    parser.add_argument("--east", type=float, required=True, help="East metres")
    parser.add_argument("--depth", type=float, required=True, help="Down/depth metres")
    parser.add_argument(
        "--relative", action="store_true",
        help="interpret the coordinates as offsets from the current NED pose",
    )
    args = parser.parse_args()

    rospy.init_node("send_navigation_goal", anonymous=True)
    target = [args.north, args.east, args.depth]
    if args.relative:
        current = rospy.wait_for_message(
            "/companion/dave_position_ned", PointStamped, timeout=10.0
        )
        target = [
            current.point.x + args.north,
            current.point.y + args.east,
            current.point.z + args.depth,
        ]

    publisher = rospy.Publisher(
        "/rov_navigation/goal_ned", PointStamped, queue_size=1
    )
    rospy.sleep(0.5)
    message = PointStamped()
    message.header.frame_id = "dave_world_ned"
    message.point.x, message.point.y, message.point.z = target
    for _ in range(5):
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        rospy.sleep(0.1)
    rospy.loginfo("Submitted navigation goal: N=%.2f E=%.2f D=%.2f", *target)


if __name__ == "__main__":
    main()
