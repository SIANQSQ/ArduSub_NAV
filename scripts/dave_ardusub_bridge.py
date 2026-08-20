#!/usr/bin/env python3
"""Bridge DAVE RexROV state and thruster commands to ArduSub JSON SITL.

The bridge uses DAVE ground-truth pose for the initial closed-loop test. The
sensor topics can be substituted with an estimator once the transport and
thruster mapping have been validated.
"""

import argparse
import json
import socket
import struct
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf.transformations import quaternion_from_matrix, quaternion_matrix
from uuv_gazebo_ros_plugins_msgs.msg import FloatStamped


STATE_LOCK = threading.Lock()
POSE_SEQUENCE = 0
STATE = {
    "gyro": [0.0, 0.0, 0.0],
    "accel": [0.0, 0.0, -9.81],
    "position": [0.0, 0.0, 0.0],
    "velocity": [0.0, 0.0, 0.0],
    "quaternion": [1.0, 0.0, 0.0, 0.0],
    "stamp": 0.0,
    "imu_ready": False,
    "pose_ready": False,
}

# World ENU -> NED and body FLU -> FRD are distinct transforms.
WORLD_ENU_TO_NED = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])

BODY_FLU_TO_FRD = np.array([
    [1.0, 0.0, 0.0, 0.0],
    [0.0, -1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])

# ArduSub VECTORED_6DOF motor order -> DAVE RexROV thruster order.
AP_TO_DAVE = (7, 6, 5, 4, 0, 1, 2, 3)

# DAVE's RexROV topics accept propeller angular velocity, while ArduSub sends
# PWM. A direct microsecond-to-input mapping produces imperceptibly small
# horizontal thrust because the DAVE thrust curve is quadratic. Apply this
# calibrated scale to the four horizontal RexROV thrusters. The vertical
# thrusters use a lower scale that is sufficient for depth changes.
HORIZONTAL_DAVE_THRUSTERS = frozenset((4, 5, 6, 7))
HORIZONTAL_INPUT_SCALE = 3.0
VERTICAL_INPUT_SCALE = 2.0
MAX_DAVE_INPUT = 1200.0


def enu_to_ned(vector):
    return [float(vector[1]), float(vector[0]), float(-vector[2])]


def flu_to_frd(vector):
    return [float(vector[0]), float(-vector[1]), float(-vector[2])]


def imu_callback(msg):
    with STATE_LOCK:
        STATE["gyro"] = flu_to_frd([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ])
        STATE["accel"] = flu_to_frd([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ])
        STATE["imu_ready"] = True


def pose_callback(msg):
    global POSE_SEQUENCE

    orientation = msg.pose.pose.orientation
    ros_quaternion = [
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    ]
    rotation_enu_flu = quaternion_matrix(ros_quaternion)
    rotation_ned_frd = (
        WORLD_ENU_TO_NED.dot(rotation_enu_flu).dot(BODY_FLU_TO_FRD)
    )
    quaternion_ned_xyzw = quaternion_from_matrix(rotation_ned_frd)

    stamp = msg.header.stamp.to_sec()
    if stamp <= 0.0:
        stamp = time.monotonic()

    with STATE_LOCK:
        STATE["position"] = enu_to_ned([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        ])
        STATE["velocity"] = enu_to_ned([
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z,
        ])
        # ArduPilot JSON quaternion order is [q1, q2, q3, q4] = [w, x, y, z].
        STATE["quaternion"] = [
            float(quaternion_ned_xyzw[3]),
            float(quaternion_ned_xyzw[0]),
            float(quaternion_ned_xyzw[1]),
            float(quaternion_ned_xyzw[2]),
        ]
        STATE["stamp"] = stamp
        STATE["pose_ready"] = True
        POSE_SEQUENCE += 1


def decode_pwm(data):
    if len(data) >= 40:
        magic, _, frame_count = struct.unpack_from("<HHI", data, 0)
        if magic == 18458:
            return frame_count, list(struct.unpack_from("<16H", data, 8))

    if len(data) >= 72:
        magic, _, frame_count = struct.unpack_from("<HHI", data, 0)
        if magic == 29569:
            return frame_count, list(struct.unpack_from("<32H", data, 8))

    return None, None


def pwm_to_dave_commands(pwm):
    commands = [0.0] * 8
    for ap_index, dave_index in enumerate(AP_TO_DAVE):
        value = int(pwm[ap_index]) - 1500
        # Match ArduPilot's approximately +/-25 us motor dead zone.
        if abs(value) <= 25:
            value = 0
        scale = (
            HORIZONTAL_INPUT_SCALE
            if dave_index in HORIZONTAL_DAVE_THRUSTERS
            else VERTICAL_INPUT_SCALE
        )
        commands[dave_index] = float(max(
            -MAX_DAVE_INPUT,
            min(MAX_DAVE_INPUT, scale * value),
        ))
    return commands


def publish_thrusters(publishers, pwm):
    if pwm is None or len(pwm) < 8:
        return []

    commands = pwm_to_dave_commands(pwm)
    stamp = rospy.Time.now()
    for publisher, command in zip(publishers, commands):
        message = FloatStamped()
        message.header.stamp = stamp
        message.data = command
        publisher.publish(message)
    return commands


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--sensor-only",
        action="store_true",
        help="send JSON sensors but do not publish DAVE thruster commands",
    )
    args = parser.parse_args()

    rospy.init_node("dave_ardusub_bridge", anonymous=False)
    rospy.Subscriber("/rexrov/imu", Imu, imu_callback, queue_size=1)
    rospy.Subscriber("/rexrov/pose_gt", Odometry, pose_callback, queue_size=1)

    publishers = []
    if not args.sensor_only:
        publishers = [
            rospy.Publisher(
                "/rexrov/thrusters/{}/input".format(index),
                FloatStamped,
                queue_size=1,
            )
            for index in range(8)
        ]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", 9002))
    sock.setblocking(False)

    mode = "sensor-only" if args.sensor_only else "active"
    print("[bridge] listening on 127.0.0.1:9002", flush=True)
    print("[bridge] mode: {}".format(mode), flush=True)

    last_addr = None
    last_pwm = None
    last_frame = -1
    last_sent_pose_sequence = -1
    last_sent_timestamp = -1.0
    time_origin = None
    last_log_time = 0.0

    try:
        while not rospy.is_shutdown():
            try:
                while True:
                    data, address = sock.recvfrom(2048)
                    last_addr = address
                    frame_count, pwm = decode_pwm(data)
                    if pwm is not None:
                        last_frame = frame_count
                        last_pwm = pwm
            except BlockingIOError:
                pass

            with STATE_LOCK:
                ready = STATE["imu_ready"] and STATE["pose_ready"]
                current_sequence = POSE_SEQUENCE
                current_state = {
                    "gyro": list(STATE["gyro"]),
                    "accel": list(STATE["accel"]),
                    "position": list(STATE["position"]),
                    "velocity": list(STATE["velocity"]),
                    "quaternion": list(STATE["quaternion"]),
                    "stamp": float(STATE["stamp"]),
                }

            if (
                last_addr is not None
                and ready
                and current_sequence != last_sent_pose_sequence
            ):
                if time_origin is None:
                    time_origin = current_state["stamp"]

                timestamp = max(
                    0.001, current_state["stamp"] - time_origin
                )
                if timestamp <= last_sent_timestamp:
                    timestamp = last_sent_timestamp + 0.05

                payload = {
                    "timestamp": timestamp,
                    "imu": {
                        "gyro": current_state["gyro"],
                        "accel_body": current_state["accel"],
                    },
                    "position": current_state["position"],
                    "velocity": current_state["velocity"],
                    "quaternion": current_state["quaternion"],
                }
                packet = (
                    b"\n"
                    + json.dumps(payload, separators=(",", ":")).encode("ascii")
                    + b"\n"
                )
                sock.sendto(packet, last_addr)
                last_sent_pose_sequence = current_sequence
                last_sent_timestamp = timestamp

                commands = []
                if not args.sensor_only:
                    commands = publish_thrusters(publishers, last_pwm)

                now = time.monotonic()
                if now - last_log_time > 1.0:
                    print(
                        "[bridge] frame={} pwm={} dave_cmd={} position_ned={}".format(
                            last_frame,
                            last_pwm[:8] if last_pwm else "waiting",
                            [round(value, 1) for value in commands]
                            if commands else "disabled",
                            [round(value, 3) for value in current_state["position"]],
                        ),
                        flush=True,
                    )
                    last_log_time = now

            time.sleep(0.002)
    except KeyboardInterrupt:
        print("\n[bridge] stopped", flush=True)
    finally:
        sock.close()


if __name__ == "__main__":
    main()
