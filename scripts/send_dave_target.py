#!/usr/bin/env python3
"""Send an absolute or relative NED position target to the DAVE controller."""

import argparse

import rospy
from geometry_msgs.msg import PointStamped


def main():
    parser = argparse.ArgumentParser(
        description="Send a DAVE NED position target to the companion controller"
    )
    parser.add_argument("--north", type=float, required=True, help="North metres")
    parser.add_argument("--east", type=float, required=True, help="East metres")
    parser.add_argument("--depth", type=float, required=True, help="Down/depth metres")
    parser.add_argument(
        "--relative",
        action="store_true",
        help="interpret north/east/depth as offsets from the current DAVE NED pose",
    )
    args = parser.parse_args()

    rospy.init_node("send_dave_target", anonymous=True)
    target = [args.north, args.east, args.depth]
    if args.relative:
        rospy.loginfo("Waiting for the current DAVE NED position")
        current = rospy.wait_for_message(
            "/companion/dave_position_ned", PointStamped, timeout=10.0
        )
        target = [
            current.point.x + args.north,
            current.point.y + args.east,
            current.point.z + args.depth,
        ]

    publisher = rospy.Publisher(
        "/companion/target_position_ned", PointStamped, queue_size=1
    )
    # Publish repeatedly so the command is received even if ROS just connected.
    rospy.sleep(0.5)
    message = PointStamped()
    message.header.frame_id = "dave_world_ned"
    message.point.x = target[0]
    message.point.y = target[1]
    message.point.z = target[2]
    rate = rospy.Rate(10)
    for _ in range(10):
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        rate.sleep()

    rospy.loginfo(
        "Sent DAVE NED target: N=%.2f E=%.2f D=%.2f",
        target[0], target[1], target[2],
    )


if __name__ == "__main__":
    main()
