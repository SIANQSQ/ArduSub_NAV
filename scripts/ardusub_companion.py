#!/usr/bin/env python3
"""ROS companion-computer interface for ArduSub SITL over MAVLink.

Inputs:
  /companion/cmd_vel_ned       geometry_msgs/Twist
      linear.x/y/z are North/East/Down velocity commands in m/s.
  /companion/cmd_position_ned  geometry_msgs/PointStamped
      point.x/y/z are North/East/Down position targets in m.

Outputs:
  /companion/local_position_ned  geometry_msgs/PointStamped
  /companion/local_velocity_ned  geometry_msgs/TwistStamped
"""

import argparse
import threading
import time

import rospy
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
from pymavlink import mavutil


# Ignore position, acceleration, yaw, and yaw-rate fields. Use vx/vy/vz only.
VELOCITY_ONLY_MASK = 3527
# Ignore velocity, acceleration, yaw, and yaw-rate fields. Use x/y/z only.
POSITION_ONLY_MASK = 3576
VELOCITY_TIMEOUT_S = 0.75


class CompanionController:
    def __init__(self, connection, publish_position, publish_velocity):
        self.connection = connection
        self.publish_position = publish_position
        self.publish_velocity = publish_velocity
        self.lock = threading.Lock()
        self.command_mode = "velocity"
        self.velocity = (0.0, 0.0, 0.0)
        self.position = (0.0, 0.0, 0.0)
        self.last_velocity_time = 0.0
        self.start_time = time.monotonic()
        self.last_heartbeat_log = 0.0
        self.last_gcs_heartbeat = 0.0

        rospy.Subscriber(
            "/companion/cmd_vel_ned", Twist, self.velocity_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/companion/cmd_position_ned", PointStamped,
            self.position_callback, queue_size=1,
        )
        rospy.Timer(rospy.Duration(0.1), self.send_setpoint)

    def velocity_callback(self, msg):
        with self.lock:
            self.command_mode = "velocity"
            self.velocity = (
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.linear.z),
            )
            self.last_velocity_time = time.monotonic()

    def position_callback(self, msg):
        with self.lock:
            self.command_mode = "position"
            self.position = (
                float(msg.point.x),
                float(msg.point.y),
                float(msg.point.z),
            )

    def send_setpoint(self, _event):
        now = time.monotonic()
        if now - self.last_gcs_heartbeat >= 1.0:
            self.connection.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            self.last_gcs_heartbeat = now

        with self.lock:
            mode = self.command_mode
            velocity = self.velocity
            position = self.position
            velocity_age = time.monotonic() - self.last_velocity_time

        if mode == "velocity":
            if velocity_age > VELOCITY_TIMEOUT_S:
                velocity = (0.0, 0.0, 0.0)
            self.connection.mav.set_position_target_local_ned_send(
                self.time_boot_ms(),
                self.connection.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                VELOCITY_ONLY_MASK,
                0.0, 0.0, 0.0,
                velocity[0], velocity[1], velocity[2],
                0.0, 0.0, 0.0,
                0.0, 0.0,
            )
        else:
            self.connection.mav.set_position_target_local_ned_send(
                self.time_boot_ms(),
                self.connection.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                POSITION_ONLY_MASK,
                position[0], position[1], position[2],
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0,
                0.0, 0.0,
            )

    def time_boot_ms(self):
        return int((time.monotonic() - self.start_time) * 1000) & 0xFFFFFFFF

    def process_messages(self):
        while not rospy.is_shutdown():
            message = self.connection.recv_match(blocking=False)
            if message is None:
                return

            message_type = message.get_type()
            if message_type == "LOCAL_POSITION_NED":
                stamp = rospy.Time.now()
                position = PointStamped()
                position.header.stamp = stamp
                position.header.frame_id = "local_ned"
                position.point.x = message.x
                position.point.y = message.y
                position.point.z = message.z
                self.publish_position.publish(position)

                velocity = TwistStamped()
                velocity.header.stamp = stamp
                velocity.header.frame_id = "local_ned"
                velocity.twist.linear.x = message.vx
                velocity.twist.linear.y = message.vy
                velocity.twist.linear.z = message.vz
                self.publish_velocity.publish(velocity)

            elif message_type == "HEARTBEAT":
                now = time.monotonic()
                if now - self.last_heartbeat_log > 2.0:
                    armed = bool(
                        message.base_mode
                        & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )
                    rospy.loginfo("ArduSub heartbeat: armed=%s", armed)
                    self.last_heartbeat_log = now

            elif message_type == "COMMAND_ACK":
                rospy.loginfo(
                    "ArduSub ACK: command=%d result=%d",
                    message.command, message.result,
                )

            elif message_type == "STATUSTEXT":
                rospy.logwarn("ArduSub: %s", message.text)

    def send_zero_velocity(self):
        self.connection.mav.set_position_target_local_ned_send(
            self.time_boot_ms(),
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            VELOCITY_ONLY_MASK,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0,
        )


def wait_for_heartbeat(connection, timeout_s=15.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = connection.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if heartbeat is not None:
            return heartbeat
    raise RuntimeError("No ArduSub MAVLink heartbeat received")


def set_guided_mode(connection):
    modes = connection.mode_mapping()
    if not modes or "GUIDED" not in modes:
        raise RuntimeError("ArduSub GUIDED mode is unavailable")
    connection.set_mode(modes["GUIDED"])
    rospy.loginfo("Requested GUIDED mode")


def wait_for_command_ack(connection, command, timeout_s=3.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        message = connection.recv_match(
            type="COMMAND_ACK", blocking=True, timeout=0.5
        )
        if message is not None and message.command == command:
            return message
    return None


def arm(connection):
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )
    rospy.loginfo("Requested arm")


def disarm(connection):
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )
    rospy.loginfo("Requested disarm")
    ack = wait_for_command_ack(
        connection, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
    )
    if ack is None:
        rospy.logerr("Timed out waiting for ArduSub disarm acknowledgement")
        return False

    if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        rospy.logerr("ArduSub rejected disarm: result=%d", ack.result)
        return False

    rospy.loginfo("ArduSub confirmed disarm")
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--arm", action="store_true", help="arm after requesting GUIDED mode"
    )
    parser.add_argument(
        "--disarm-on-exit", action="store_true",
        help="disarm when this development node exits",
    )
    args = parser.parse_args()

    rospy.init_node("ardusub_companion", anonymous=False)
    position_publisher = rospy.Publisher(
        "/companion/local_position_ned", PointStamped, queue_size=10
    )
    velocity_publisher = rospy.Publisher(
        "/companion/local_velocity_ned", TwistStamped, queue_size=10
    )

    rospy.loginfo("Connecting companion computer to tcp:127.0.0.1:5760")
    connection = mavutil.mavlink_connection(
        "tcp:127.0.0.1:5760", source_system=42, source_component=191
    )
    heartbeat = wait_for_heartbeat(connection)
    rospy.loginfo(
        "Connected to ArduSub system=%d component=%d",
        heartbeat.get_srcSystem(), heartbeat.get_srcComponent(),
    )

    set_guided_mode(connection)
    # Let ArduSub process the mode change before a possible arm command.
    time.sleep(1.0)
    if args.arm:
        arm(connection)

    controller = CompanionController(
        connection, position_publisher, velocity_publisher
    )

    try:
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            controller.process_messages()
            rate.sleep()
    except KeyboardInterrupt:
        pass
    finally:
        controller.send_zero_velocity()
        # Give the zero-velocity packet a chance to enter the TCP send buffer.
        time.sleep(0.1)
        if args.disarm_on_exit:
            disarm(connection)
        connection.close()


if __name__ == "__main__":
    main()
