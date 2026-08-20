#!/usr/bin/env python3
"""External position and depth controller for DAVE RexROV via ArduSub.

The controller currently uses /rexrov/pose_gt as its navigation source to
validate the companion-computer control path. On hardware, replace that
subscriber with the companion estimator's NED pose output from IMU, DVL and
pressure measurements.

Input:
  /companion/target_position_ned  geometry_msgs/PointStamped
      point.x/y/z are DAVE world North/East/Down metres. The controller uses
      all three coordinates; z is the requested Down depth in metres.

Output:
  /companion/dave_position_ned    geometry_msgs/PointStamped
"""

import argparse
import json
import socket
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from tf.transformations import quaternion_matrix


MAX_HORIZONTAL_SPEED = 0.40  # m/s requested by the external P controller
POSITION_KP = 1.00           # m/s per metre of horizontal position error
POSITION_TOLERANCE = 0.15    # metres
MANUAL_HORIZONTAL_LIMIT = 500

# RexROV needs a small upward trim to counter its passive descent. The PI term
# is expressed directly in RC3 PWM microseconds: positive depth error means
# the target is deeper, therefore it commands more downward thrust.
DEPTH_TRIM_PWM = 1450
DEPTH_KP_PWM_PER_M = 250.0
DEPTH_KI_PWM_PER_M_S = 12.0
DEPTH_INTEGRAL_LIMIT = 100.0
DEPTH_TOLERANCE = 0.10
VERTICAL_PWM_MIN = 1150
VERTICAL_PWM_MAX = 1850
TARGET_TIMEOUT_S = 0.0  # Position mode holds the last target indefinitely.
STUCK_TIMEOUT_S = 0.0  # Disable early cancellation during DAVE tuning.
MIN_PROGRESS_M = 0.005

STATE_LOCK = threading.Lock()
STATE = {
    "position_ned": None,
    "rotation_ned_frd": None,
}

WORLD_ENU_TO_NED = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])

# DAVE body axes are FLU; ArduSub pilot axes are FRD.
BODY_FLU_TO_FRD = np.array([
    [1.0, 0.0, 0.0, 0.0],
    [0.0, -1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])


def clip(value, lower, upper):
    return max(lower, min(upper, value))


def pose_callback(msg, publisher):
    orientation = msg.pose.pose.orientation
    rotation_enu_flu = quaternion_matrix([
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    ])
    rotation_ned_frd = (
        WORLD_ENU_TO_NED.dot(rotation_enu_flu).dot(BODY_FLU_TO_FRD)
    )
    position_ned = np.array([
        msg.pose.pose.position.y,
        msg.pose.pose.position.x,
        -msg.pose.pose.position.z,
    ], dtype=float)

    with STATE_LOCK:
        STATE["position_ned"] = position_ned
        STATE["rotation_ned_frd"] = rotation_ned_frd[:3, :3]

    output = PointStamped()
    output.header.stamp = msg.header.stamp
    output.header.frame_id = "dave_world_ned"
    output.point.x = position_ned[0]
    output.point.y = position_ned[1]
    output.point.z = position_ned[2]
    publisher.publish(output)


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
    if not modes or "MANUAL" not in modes:
        raise RuntimeError("ArduSub MANUAL mode is unavailable")
    manual_mode = modes["MANUAL"]
    connection.set_mode(manual_mode)
    rospy.loginfo("Requested MANUAL mode")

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
    if ack is None:
        rospy.logerr("Timed out waiting for ArduSub disarm acknowledgement")
    elif ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
        rospy.loginfo("ArduSub confirmed disarm")
    else:
        rospy.logerr("ArduSub rejected disarm: result=%d", ack.result)


class ExternalPositionController:
    def __init__(self, connection):
        self.connection = connection
        self.target_lock = threading.Lock()
        self.target_ned = None
        self.depth_target_ned = None
        self.depth_integral = 0.0
        self.last_depth_control_at = None
        self.target_started_at = 0.0
        self.last_progress_at = 0.0
        self.best_error = float("inf")
        self.last_gcs_heartbeat = 0.0
        self.last_log_time = 0.0

        rospy.Subscriber(
            "/companion/target_position_ned", PointStamped,
            self.target_callback, queue_size=1,
        )
        rospy.Timer(rospy.Duration(0.1), self.control_timer)

    def set_target(self, target, source="ROS"):
        target = np.asarray(target, dtype=float)
        if target.shape != (3,):
            raise ValueError("A target must contain N, E and D coordinates")
        with self.target_lock:
            if (
                self.target_ned is not None
                and np.allclose(target, self.target_ned, atol=1e-4)
            ):
                return False
            self.target_ned = target.copy()
            self.depth_target_ned = target[2]
            self.depth_integral = 0.0
            self.last_depth_control_at = None
            now = time.monotonic()
            self.target_started_at = now
            self.last_progress_at = now
            self.best_error = float("inf")
        rospy.loginfo(
            "%s target: N=%.2f E=%.2f D=%.2f",
            source, target[0], target[1], target[2],
        )
        return True

    def target_callback(self, msg):
        self.set_target([msg.point.x, msg.point.y, msg.point.z])

    def set_depth_target(self, depth_ned, source="Depth hold"):
        """Set a depth-only target without enabling horizontal position hold."""
        with self.target_lock:
            self.target_ned = None
            self.depth_target_ned = float(depth_ned)
            self.depth_integral = 0.0
            self.last_depth_control_at = None
        rospy.loginfo("%s target: D=%.2f m", source, depth_ned)

    def send_rc_override(self, forward, lateral, vertical_pwm=1500):
        # These are RCMAP_FORWARD=5 and RCMAP_LATERAL=6, respectively.
        # The conversion matches ArduSub's MANUAL_CONTROL scaling at gain 1.
        forward_pwm = int(round(clip(1500.0 + 0.4 * forward, 1100, 1900)))
        lateral_pwm = int(round(clip(1500.0 + 0.4 * lateral, 1100, 1900)))
        self.connection.mav.rc_channels_override_send(
            self.connection.target_system,
            self.connection.target_component,
            1500,  # channel 1: pitch
            1500,  # channel 2: roll
            int(round(clip(vertical_pwm, VERTICAL_PWM_MIN, VERTICAL_PWM_MAX))),
            # channel 3: throttle / vertical
            1500,  # channel 4: yaw
            forward_pwm,
            lateral_pwm,
            1500,
            1500,
        )

    def control_timer(self, _event):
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

        with STATE_LOCK:
            position = None
            rotation = None
            if STATE["position_ned"] is not None:
                position = STATE["position_ned"].copy()
                rotation = STATE["rotation_ned_frd"].copy()

        with self.target_lock:
            target = None if self.target_ned is None else self.target_ned.copy()

            # Keep the vehicle at its initial depth until a target supplies a
            # new one. This also prevents passive descent during idle periods.
            if position is not None and self.depth_target_ned is None:
                self.depth_target_ned = float(position[2])
                self.depth_integral = 0.0
                self.last_depth_control_at = now
                rospy.loginfo(
                    "Depth hold initialized at D=%.2f m",
                    self.depth_target_ned,
                )
            depth_target = self.depth_target_ned

        forward = 0
        lateral = 0
        horizontal_error = 0.0
        if position is not None and target is not None:
            error_ned = target - position
            horizontal_error = float(np.linalg.norm(error_ned[:2]))

            cancel_reason = None
            with self.target_lock:
                if (
                    TARGET_TIMEOUT_S > 0.0
                    and now - self.target_started_at > TARGET_TIMEOUT_S
                ):
                    cancel_reason = "target timed out"
                elif horizontal_error + MIN_PROGRESS_M < self.best_error:
                    self.best_error = horizontal_error
                    self.last_progress_at = now
                elif (
                    STUCK_TIMEOUT_S > 0.0
                    and now - self.last_progress_at > STUCK_TIMEOUT_S
                ):
                    cancel_reason = "no horizontal progress"

                if cancel_reason is not None:
                    self.target_ned = None

            if cancel_reason is not None:
                rospy.logwarn("Stopping external target: %s", cancel_reason)
                target = None

        if position is not None and target is not None:
            error_ned = target - position
            horizontal_error = float(np.linalg.norm(error_ned[:2]))
            desired_ned = np.array([
                POSITION_KP * error_ned[0],
                POSITION_KP * error_ned[1],
                0.0,
            ])
            desired_speed = float(np.linalg.norm(desired_ned[:2]))
            if desired_speed > MAX_HORIZONTAL_SPEED:
                desired_ned *= MAX_HORIZONTAL_SPEED / desired_speed

            if horizontal_error <= POSITION_TOLERANCE:
                desired_ned[:2] = 0.0

            # Convert the world-NED demand to RexROV body-FRD axes.
            desired_body = rotation.transpose().dot(desired_ned)
            forward = int(round(clip(
                desired_body[0] / MAX_HORIZONTAL_SPEED * MANUAL_HORIZONTAL_LIMIT,
                -MANUAL_HORIZONTAL_LIMIT,
                MANUAL_HORIZONTAL_LIMIT,
            )))
            lateral = int(round(clip(
                desired_body[1] / MAX_HORIZONTAL_SPEED * MANUAL_HORIZONTAL_LIMIT,
                -MANUAL_HORIZONTAL_LIMIT,
                MANUAL_HORIZONTAL_LIMIT,
            )))

        vertical_pwm = 1500
        depth_error = 0.0
        if position is not None and depth_target is not None:
            depth_error = float(depth_target - position[2])
            elapsed = 0.1
            if self.last_depth_control_at is not None:
                elapsed = clip(now - self.last_depth_control_at, 0.01, 0.25)
            self.last_depth_control_at = now

            if abs(depth_error) <= DEPTH_TOLERANCE:
                depth_error = 0.0
            else:
                self.depth_integral = clip(
                    self.depth_integral + depth_error * elapsed,
                    -DEPTH_INTEGRAL_LIMIT,
                    DEPTH_INTEGRAL_LIMIT,
                )

            vertical_pwm = clip(
                DEPTH_TRIM_PWM
                + DEPTH_KP_PWM_PER_M * depth_error
                + DEPTH_KI_PWM_PER_M_S * self.depth_integral,
                VERTICAL_PWM_MIN,
                VERTICAL_PWM_MAX,
            )

        self.send_rc_override(forward, lateral, vertical_pwm)

        if now - self.last_log_time > 1.0:
            rospy.loginfo(
                "External position: error_xy=%.2f m error_d=%.2f m "
                "manual=(%d, %d) rc3=%d",
                horizontal_error, depth_error, forward, lateral, vertical_pwm,
            )
            self.last_log_time = now

    def stop(self):
        for _ in range(3):
            self.send_rc_override(0, 0, 1500)
            time.sleep(0.05)


def load_mission(path):
    with open(path, "r", encoding="utf-8") as mission_file:
        mission = json.load(mission_file)

    if not isinstance(mission, dict):
        raise ValueError("Mission JSON must be an object")

    frame = mission.get("frame", "relative_ned")
    if frame not in ("relative_ned", "absolute_ned"):
        raise ValueError("Mission frame must be relative_ned or absolute_ned")

    raw_waypoints = mission.get("waypoints")
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise ValueError("Mission must contain at least one waypoint")

    waypoints = []
    for index, waypoint in enumerate(raw_waypoints, start=1):
        if not isinstance(waypoint, list) or len(waypoint) != 3:
            raise ValueError(
                "Waypoint {} must be a [north, east, down] array".format(index)
            )
        point = np.asarray(waypoint, dtype=float)
        if not np.all(np.isfinite(point)):
            raise ValueError("Waypoint {} contains a non-finite value".format(index))
        waypoints.append(point)

    acceptance_radius = float(mission.get("acceptance_radius_m", 0.35))
    depth_tolerance = float(mission.get("depth_tolerance_m", 0.25))
    if acceptance_radius <= 0.0 or depth_tolerance <= 0.0:
        raise ValueError("Mission tolerances must be positive")

    return (
        waypoints,
        frame == "relative_ned",
        acceptance_radius,
        depth_tolerance,
    )


class WaypointMission:
    """Advance only when the DAVE pose reaches each requested NED waypoint."""

    def __init__(
        self, controller, waypoints, relative, acceptance_radius, depth_tolerance
    ):
        self.controller = controller
        self.requested_waypoints = waypoints
        self.relative = relative
        self.acceptance_radius = acceptance_radius
        self.depth_tolerance = depth_tolerance
        self.waypoints = None
        self.index = 0
        self.completed = False
        rospy.Timer(rospy.Duration(0.2), self.control_timer)

    def control_timer(self, _event):
        with STATE_LOCK:
            if STATE["position_ned"] is None:
                return
            position = STATE["position_ned"].copy()

        if self.waypoints is None:
            origin = position.copy()
            if self.relative:
                self.waypoints = [origin + point for point in self.requested_waypoints]
                rospy.loginfo(
                    "Mission origin: N=%.2f E=%.2f D=%.2f",
                    origin[0], origin[1], origin[2],
                )
            else:
                self.waypoints = [point.copy() for point in self.requested_waypoints]
            self.controller.set_target(self.waypoints[0], "Mission waypoint 1")
            return

        if self.completed:
            return

        target = self.waypoints[self.index]
        horizontal_error = float(np.linalg.norm((target - position)[:2]))
        depth_error = abs(float(target[2] - position[2]))
        if (
            horizontal_error > self.acceptance_radius
            or depth_error > self.depth_tolerance
        ):
            return

        rospy.loginfo(
            "Reached waypoint %d/%d: horizontal_error=%.2f m depth_error=%.2f m",
            self.index + 1,
            len(self.waypoints),
            horizontal_error,
            depth_error,
        )
        self.index += 1
        if self.index >= len(self.waypoints):
            self.completed = True
            rospy.loginfo("Mission complete; holding the final waypoint")
            return

        self.controller.set_target(
            self.waypoints[self.index],
            "Mission waypoint {}".format(self.index + 1),
        )


class FixedDepthHold:
    """Move to one absolute NED depth without commanding horizontal motion."""

    def __init__(self, controller, depth_ned):
        self.controller = controller
        self.depth_ned = float(depth_ned)
        self.commanded = False
        rospy.Timer(rospy.Duration(0.2), self.control_timer)

    def control_timer(self, _event):
        if self.commanded:
            return
        with STATE_LOCK:
            if STATE["position_ned"] is None:
                return

        self.controller.set_depth_target(self.depth_ned)
        self.commanded = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm", action="store_true")
    parser.add_argument("--disarm-on-exit", action="store_true")
    parser.add_argument(
        "--mission",
        help=(
            "JSON waypoint mission. Use frame relative_ned for offsets from "
            "the vehicle's position when this program starts."
        ),
    )
    parser.add_argument(
        "--hold-depth",
        type=float,
        help="hold this absolute NED Down depth in metres without horizontal motion",
    )
    args = parser.parse_args()

    if args.mission and args.hold_depth is not None:
        parser.error("--mission and --hold-depth cannot be used together")
    if args.hold_depth is not None and args.hold_depth < 0.0:
        parser.error("--hold-depth must be zero or positive")

    rospy.init_node("dave_companion_position", anonymous=False)
    position_publisher = rospy.Publisher(
        "/companion/dave_position_ned", PointStamped, queue_size=10
    )
    rospy.Subscriber(
        "/rexrov/pose_gt", Odometry,
        lambda msg: pose_callback(msg, position_publisher),
        queue_size=1,
    )

    rospy.loginfo("Connecting companion computer to tcp:127.0.0.1:5760")
    connection = mavutil.mavlink_connection(
        # ArduSub accepts pilot input only from SYSID_MYGCS (255 by default).
        "tcp:127.0.0.1:5760", source_system=255, source_component=191
    )
    heartbeat = wait_for_heartbeat(connection)
    rospy.loginfo(
        "Connected to ArduSub system=%d component=%d",
        heartbeat.get_srcSystem(), heartbeat.get_srcComponent(),
    )
    set_manual_mode(connection)
    if args.arm:
        arm(connection)

    controller = ExternalPositionController(connection)
    if args.mission:
        try:
            mission = load_mission(args.mission)
            WaypointMission(controller, *mission)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            connection.close()
            raise RuntimeError("Could not load mission: {}".format(error))
    elif args.hold_depth is not None:
        FixedDepthHold(controller, args.hold_depth)
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    finally:
        controller.stop()
        if args.disarm_on_exit:
            disarm(connection)
        connection.close()


if __name__ == "__main__":
    main()
