#!/usr/bin/env python3
"""Record wheel, command, odometry, IMU and firmware PID data to CSV files.

Each run creates ``<output_dir>/motion_<YYYYmmdd_HHMMSS>[_<label>]/`` with one
CSV per stream. Every row starts with ``t``: the ROS time (seconds) at which the
recorder received the message, so all files share one time base. Analyse a
session with ``motion_analysis.py <session_dir>``.
"""

import csv
import json
import math
import os
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32, Float64MultiArray, String, UInt8, UInt16

PID_COLUMNS = [
    "pico_ms", "target_l", "target_r", "actual_l", "actual_r",
    "ff_l", "ff_r", "pid_l", "pid_r", "pwm_l", "pwm_r", "battery_v", "skipped",
]

STREAM_COLUMNS = {
    "cmd_vel": ["t", "vx", "wz"],
    "cmd_vel_mux": ["t", "vx", "wz"],
    "cmd_vel_limited": ["t", "stamp", "vx", "wz"],
    "joint_states": ["t", "stamp", "pos_l", "pos_r", "vel_l", "vel_r"],
    "odom": ["t", "stamp", "x", "y", "yaw", "vx", "wz"],
    "imu": ["t", "stamp", "gx", "gy", "gz", "ax", "ay", "az"],
    "battery": ["t", "voltage"],
    "bumper": ["t", "state"],
    "pid": ["t"] + PID_COLUMNS,
    "events": ["t", "event"],
}


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MotionRecorder(Node):

    def __init__(self):
        super().__init__("motion_recorder")

        self.declare_parameter("output_dir", os.path.expanduser("~/alphabot_logs"))
        self.declare_parameter("label", "")
        # Firmware PID row period requested via the hardware interface; 0 leaves it untouched.
        self.declare_parameter("pid_debug_period_ms", 40)
        self.declare_parameter("left_wheel_joint", "wheel_left_joint")
        self.declare_parameter("right_wheel_joint", "wheel_right_joint")
        self.declare_parameter("wheel_radius", 0.0533)
        self.declare_parameter("wheel_separation", 0.222)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("cmd_vel_mux_topic", "/alphabot_controller/cmd_vel_unstamped")
        self.declare_parameter("cmd_vel_limited_topic", "/alphabot_controller/cmd_vel_out")
        self.declare_parameter("odom_topic", "/alphabot_controller/odom")

        param = lambda name: self.get_parameter(name).value  # noqa: E731
        self.left_joint = param("left_wheel_joint")
        self.right_joint = param("right_wheel_joint")
        self.pid_period_ms = int(param("pid_debug_period_ms"))

        label = str(param("label")).strip().replace(" ", "_")
        session_name = "motion_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        if label:
            session_name += "_" + label
        self.session_dir = os.path.join(os.path.expanduser(param("output_dir")), session_name)
        os.makedirs(self.session_dir, exist_ok=True)

        meta = {
            "label": label,
            "start_time_ros": self.now(),
            "start_time_wall": datetime.now().isoformat(),
            "wheel_radius": float(param("wheel_radius")),
            "wheel_separation": float(param("wheel_separation")),
            "left_wheel_joint": self.left_joint,
            "right_wheel_joint": self.right_joint,
            "pid_debug_period_ms": self.pid_period_ms,
            "pid_columns": PID_COLUMNS,
        }
        with open(os.path.join(self.session_dir, "meta.json"), "w") as meta_file:
            json.dump(meta, meta_file, indent=2)

        self.files = {}
        self.writers = {}
        self.counts = {}
        for stream, columns in STREAM_COLUMNS.items():
            handle = open(os.path.join(self.session_dir, stream + ".csv"), "w", newline="")
            writer = csv.writer(handle)
            writer.writerow(columns)
            self.files[stream] = handle
            self.writers[stream] = writer
            self.counts[stream] = 0

        qos = QoSProfile(depth=100)
        self.create_subscription(Twist, param("cmd_vel_topic"), self.on_cmd_vel, qos)
        self.create_subscription(Twist, param("cmd_vel_mux_topic"), self.on_cmd_vel_mux, qos)
        self.create_subscription(
            TwistStamped, param("cmd_vel_limited_topic"), self.on_cmd_vel_limited, qos)
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, qos)
        self.create_subscription(Odometry, param("odom_topic"), self.on_odom, qos)
        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, qos)
        self.create_subscription(Float32, "/battery_voltage", self.on_battery, qos)
        self.create_subscription(UInt8, "/bumper_state", self.on_bumper, qos)
        self.create_subscription(Float64MultiArray, "/pico/pid_debug", self.on_pid, qos)
        self.create_subscription(String, "/motion_test/event", self.on_event, qos)

        self.pid_period_pub = self.create_publisher(UInt16, "/pico/pid_debug_period_ms", 10)
        self.last_pid_time = None
        self.pid_warned = False

        self.create_timer(1.0, self.flush)
        self.create_timer(2.0, self.keep_pid_stream_alive)

        self.get_logger().info(f"Recording to {self.session_dir}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def write(self, stream, row):
        self.writers[stream].writerow([f"{value:.6f}" if isinstance(value, float) else value
                                       for value in row])
        self.counts[stream] += 1

    def on_cmd_vel(self, msg):
        self.write("cmd_vel", [self.now(), msg.linear.x, msg.angular.z])

    def on_cmd_vel_mux(self, msg):
        self.write("cmd_vel_mux", [self.now(), msg.linear.x, msg.angular.z])

    def on_cmd_vel_limited(self, msg):
        self.write("cmd_vel_limited", [self.now(), stamp_to_sec(msg.header.stamp),
                                       msg.twist.linear.x, msg.twist.angular.z])

    def on_joint_states(self, msg):
        try:
            left = msg.name.index(self.left_joint)
            right = msg.name.index(self.right_joint)
        except ValueError:
            return
        value = lambda values, index: values[index] if index < len(values) else math.nan  # noqa: E731
        self.write("joint_states", [
            self.now(), stamp_to_sec(msg.header.stamp),
            value(msg.position, left), value(msg.position, right),
            value(msg.velocity, left), value(msg.velocity, right),
        ])

    def on_odom(self, msg):
        pose = msg.pose.pose
        twist = msg.twist.twist
        self.write("odom", [
            self.now(), stamp_to_sec(msg.header.stamp), pose.position.x, pose.position.y,
            yaw_from_quaternion(pose.orientation), twist.linear.x, twist.angular.z,
        ])

    def on_imu(self, msg):
        g = msg.angular_velocity
        a = msg.linear_acceleration
        self.write("imu", [self.now(), stamp_to_sec(msg.header.stamp),
                           g.x, g.y, g.z, a.x, a.y, a.z])

    def on_battery(self, msg):
        self.write("battery", [self.now(), msg.data])

    def on_bumper(self, msg):
        self.write("bumper", [self.now(), msg.data])

    def on_pid(self, msg):
        if len(msg.data) != len(PID_COLUMNS):
            return
        self.last_pid_time = self.now()
        self.write("pid", [self.last_pid_time] + list(msg.data))

    def on_event(self, msg):
        self.write("events", [self.now(), msg.data])
        self.get_logger().info(f"event: {msg.data}")

    def keep_pid_stream_alive(self):
        # Re-request the stream if rows stop (e.g. Pico or hardware interface restarted).
        if self.pid_period_ms <= 0:
            return
        if self.last_pid_time is not None and self.now() - self.last_pid_time < 2.0:
            self.pid_warned = False
            return
        self.pid_period_pub.publish(UInt16(data=self.pid_period_ms))
        if self.last_pid_time is None and not self.pid_warned and self.counts["joint_states"] > 0:
            self.get_logger().warn(
                "No /pico/pid_debug rows yet: is the temporary PID_DEBUG UART firmware "
                "and hardware interface installed? Recording the other streams anyway.")
            self.pid_warned = True

    def flush(self):
        for handle in self.files.values():
            handle.flush()

    def close(self):
        if self.pid_period_ms > 0:
            try:
                self.pid_period_pub.publish(UInt16(data=0))
            except Exception:  # Context may already be shut down by Ctrl-C.
                self.get_logger().warn("Could not disable PID debug stream on exit.")
        for handle in self.files.values():
            handle.close()
        summary = ", ".join(f"{name}={count}" for name, count in self.counts.items())
        self.get_logger().info(f"Saved {self.session_dir} ({summary})")


def main(args=None):
    rclpy.init(args=args)
    node = MotionRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
