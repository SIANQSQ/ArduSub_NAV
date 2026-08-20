#!/usr/bin/env python3
"""Publish the DAVE ground-truth pose as the RexROV world TF transform."""

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


class PoseToTf:
    def __init__(self):
        self.parent_frame = rospy.get_param("~parent_frame", "world").lstrip("/")
        self.child_frame = rospy.get_param("~child_frame", "rexrov/base_link").lstrip("/")
        topic = rospy.get_param("~odometry_topic", "/rexrov/pose_gt")
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(topic, Odometry, self.callback, queue_size=10)
        rospy.loginfo("Publishing TF %s -> %s from %s", self.parent_frame, self.child_frame, topic)

    def callback(self, message):
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.parent_frame
        transform.child_frame_id = self.child_frame
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rospy.init_node("pose_to_tf")
    PoseToTf()
    rospy.spin()


if __name__ == "__main__":
    main()
