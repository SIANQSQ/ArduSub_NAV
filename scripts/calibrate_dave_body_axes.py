#!/usr/bin/env python3
"""Measure the DAVE NED displacement caused by ArduSub forward/lateral inputs."""

import argparse
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from tf.transformations import euler_from_quaternion, quaternion_matrix


POSE_LOCK = threading.Lock()
POSITION_NED = None
YAW_ENU_RAD = None
ROTATION_NED_FRD = None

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


def pose_callback(msg):
    global POSITION_NED, YAW_ENU_RAD, ROTATION_NED_FRD
    position = np.array([
        msg.pose.pose.position.y,
        msg.pose.pose.position.x,
        -msg.pose.pose.position.z,
    ], dtype=float)
    orientation = msg.pose.pose.orientation
    quaternion_xyzw = [
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    ]
    yaw = euler_from_quaternion(quaternion_xyzw)[2]
    rotation_enu_flu = quaternion_matrix(quaternion_xyzw)
    rotation_ned_frd = (
        WORLD_ENU_TO_NED.dot(rotation_enu_flu).dot(BODY_FLU_TO_FRD)
    )
    with POSE_LOCK:
        POSITION_NED = position
        YAW_ENU_RAD = yaw
        ROTATION_NED_FRD = rotation_ned_frd[:3, :3]


def latest_position(timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        with POSE_LOCK:
            if POSITION_NED is not None:
                return POSITION_NED.copy()
        time.sleep(0.05)
    raise RuntimeError("No /rexrov/pose_gt message received")


def latest_state(timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        with POSE_LOCK:
            if (
                POSITION_NED is not None
                and YAW_ENU_RAD is not None
                and ROTATION_NED_FRD is not None
            ):
                return (
                    POSITION_NED.copy(),
                    float(YAW_ENU_RAD),
                    ROTATION_NED_FRD.copy(),
                )
        time.sleep(0.05)
    raise RuntimeError("No /rexrov/pose_gt message received")


def wait_for_heartbeat(connection, timeout_s=15.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = connection.recv_match(
            type="HEARTBEAT", blocking=True, timeout=1
        )
        if heartbeat is not None:
            return heartbeat
    raise RuntimeError("No ArduSub MAVLink heartbeat received")


def wait_for_ack(connection, command, timeout_s=3.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        message = connection.recv_match(
            type="COMMAND_ACK", blocking=True, timeout=0.5
        )
        if message is not None and message.command == command:
            return message
    return None


def set_manual_mode(connection):
    modes = connection.mode_mapping()
    manual_mode = modes.get("MANUAL") if modes else None
    if manual_mode is None:
        raise RuntimeError("ArduSub MANUAL mode is unavailable")
    connection.set_mode(manual_mode)
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        heartbeat = connection.recv_match(
            type="HEARTBEAT", blocking=True, timeout=1
        )
        if heartbeat is not None and heartbeat.custom_mode == manual_mode:
            rospy.loginfo("ArduSub confirmed MANUAL mode")
            return
    raise RuntimeError("ArduSub did not confirm MANUAL mode")


def arm(connection):
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )
    ack = wait_for_ack(
        connection, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
    )
    if ack is None or ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        raise RuntimeError("ArduSub rejected the arm request")
    rospy.loginfo("ArduSub confirmed arm")


def disarm(connection):
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )
    ack = wait_for_ack(
        connection, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
    )
    if ack is None or ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        rospy.logwarn("ArduSub disarm acknowledgement was not received")
    else:
        rospy.loginfo("ArduSub confirmed disarm")


def send_rc_override(
    connection, forward_pwm=1500, lateral_pwm=1500, vertical_pwm=1500
):
    connection.mav.rc_channels_override_send(
        connection.target_system,
        connection.target_component,
        1500, 1500, int(vertical_pwm), 1500,
        int(forward_pwm),
        int(lateral_pwm),
        1500, 1500,
    )


def read_servo_pwm(connection):
    message = connection.recv_match(
        type="SERVO_OUTPUT_RAW", blocking=False
    )
    if message is None:
        return None
    return [
        message.servo1_raw,
        message.servo2_raw,
        message.servo3_raw,
        message.servo4_raw,
        message.servo5_raw,
        message.servo6_raw,
        message.servo7_raw,
        message.servo8_raw,
    ]


def pulse(
    connection, label, forward_pwm, lateral_pwm, vertical_pwm,
    duration_s, settle_s,
):
    for _ in range(10):
        send_rc_override(connection)
        time.sleep(0.1)

    start, start_yaw, start_rotation = latest_state()
    rospy.loginfo(
        "%s predicted axes NED: forward=(%.3f, %.3f) right=(%.3f, %.3f)",
        label,
        start_rotation[0, 0], start_rotation[1, 0],
        start_rotation[0, 1], start_rotation[1, 1],
    )
    rospy.loginfo(
        "%s pulse: RC3=%d RC5=%d RC6=%d for %.1f s",
        label, vertical_pwm, forward_pwm, lateral_pwm, duration_s,
    )
    deadline = time.monotonic() + duration_s
    last_pwm = None
    while time.monotonic() < deadline:
        send_rc_override(
            connection, forward_pwm, lateral_pwm, vertical_pwm
        )
        observed_pwm = read_servo_pwm(connection)
        if observed_pwm is not None:
            last_pwm = observed_pwm
        time.sleep(0.1)
    for _ in range(int(round(settle_s * 10))):
        send_rc_override(connection)
        time.sleep(0.1)
    end, end_yaw, _ = latest_state()
    delta = end - start
    yaw_delta_deg = np.degrees(np.arctan2(
        np.sin(end_yaw - start_yaw), np.cos(end_yaw - start_yaw)
    ))
    rospy.loginfo(
        "%s displacement NED: dN=%.3f m dE=%.3f m dD=%.3f m yaw_delta=%.1f deg",
        label, delta[0], delta[1], delta[2], yaw_delta_deg,
    )
    rospy.loginfo("%s ArduSub servo PWM: %s", label, last_pwm)
    return delta


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--axis",
        choices=("neutral", "forward", "lateral", "vertical", "both"),
        default="both",
    )
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--settle", type=float, default=3.0)
    parser.add_argument("--pwm", type=int, default=1700)
    args = parser.parse_args()
    if (
        not 1200 <= args.pwm <= 1800
        or not 0.5 <= args.duration <= 15.0
        or not 0.0 <= args.settle <= 10.0
    ):
        parser.error(
            "use --pwm 1200..1800, --duration 0.5..15.0, and --settle 0..10.0"
        )

    rospy.init_node("dave_body_axis_calibration", anonymous=False)
    rospy.Subscriber("/rexrov/pose_gt", Odometry, pose_callback, queue_size=1)
    latest_position()

    connection = mavutil.mavlink_connection(
        "tcp:127.0.0.1:5760", source_system=255, source_component=192
    )
    try:
        heartbeat = wait_for_heartbeat(connection)
        rospy.loginfo(
            "Connected to ArduSub system=%d component=%d",
            heartbeat.get_srcSystem(), heartbeat.get_srcComponent(),
        )
        set_manual_mode(connection)
        arm(connection)
        deltas = {}
        if args.axis == "neutral":
            deltas["neutral"] = pulse(
                connection, "neutral", 1500, 1500, 1500,
                args.duration, args.settle,
            )
        if args.axis in ("forward", "both"):
            deltas["forward"] = pulse(
                connection, "forward", args.pwm, 1500,
                1500,
                args.duration, args.settle,
            )
        if args.axis in ("lateral", "both"):
            deltas["lateral"] = pulse(
                connection, "lateral", 1500, args.pwm,
                1500,
                args.duration, args.settle,
            )
        if args.axis == "vertical":
            deltas["vertical"] = pulse(
                connection, "vertical", 1500, 1500, args.pwm,
                args.duration, args.settle,
            )
        rospy.loginfo(
            "Calibration vectors: %s",
            {name: np.round(delta[:2], 3) for name, delta in deltas.items()},
        )
    finally:
        for _ in range(3):
            send_rc_override(connection)
            time.sleep(0.1)
        disarm(connection)
        connection.close()


if __name__ == "__main__":
    main()
