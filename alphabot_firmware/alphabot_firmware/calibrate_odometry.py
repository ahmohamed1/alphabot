#!/usr/bin/env python3
"""Odometry geometry calibration helper (wheel radius / wheel separation).

The diff_drive_controller (instance name ``alphabot_controller``) computes
odometry from the wheel encoders using two geometry parameters, each scaled
by a calibration multiplier:

    effective radius      = wheel_radius     * {left,right}_wheel_radius_multiplier
    effective separation  = wheel_separation * wheel_separation_multiplier

Nominal values live in ``alphabot_controller/config/<robot_model>/controllers.yaml``.

Two tests, run in this order (radius first -- the rotation test depends on it):

  1. STRAIGHT test  -> wheel radius multiplier
     Drive straight for a known distance D (tape measure). Odom reports
     D_odom. Because D_odom is proportional to the radius:

         radius_correction = D / D_odom

  2. ROTATE test    -> wheel separation multiplier
     Rotate in place N full turns (mark the floor / align to a wall and stop
     when you are back exactly on the mark). Odom accumulates yaw theta_odom.
     Because theta_odom = (dR - dL) / separation:

         separation_correction = theta_odom / (N * 2*pi)

     (If odom thinks you turned MORE than you did, the separation is too
     small -> correction > 1.)

The script reads the controller's current multipliers (via the parameter
service) so the values it prints are the FINAL multipliers to apply, i.e.
``new = current * correction``. Run each test 2-3 times and average.

Usage
-----
  # 1. Start the robot with the current geometry:
  ROBOT_MODEL=servicebot ros2 launch alphabot_bringup real_robot.launch.py

  # 2. In a second terminal, run the straight test (drive by joystick/teleop):
  ros2 run alphabot_firmware calibrate_odometry.py straight --distance 2.0

  # 3. Apply the printed radius multipliers live, then run the rotate test:
  ros2 run alphabot_firmware calibrate_odometry.py rotate --turns 5

  # 4. Persist the final values in controllers.yaml (printed at the end).

The script is read-only: it only subscribes to odometry and prints results.
You drive the robot yourself so the test reflects real wheel/floor contact.
"""

import argparse
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters

MULTIPLIER_PARAMS = (
    "wheel_separation_multiplier",
    "left_wheel_radius_multiplier",
    "right_wheel_radius_multiplier",
)


def _quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomCalibrator(Node):
    """Accumulates displacement, path length and unwrapped yaw from odometry."""

    def __init__(self, odom_topic: str, controller_name: str):
        super().__init__("odom_calibrator")
        self._lock = threading.Lock()
        self.controller_name = controller_name
        self.reset()
        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.get_logger().info(f"Subscribed to {odom_topic}")

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        with self._lock:
            if self.first_pose is None:
                self.first_pose = (p.x, p.y, yaw)
            else:
                self.total_path += math.hypot(p.x - self.last_pose[0], p.y - self.last_pose[1])
                self.total_yaw += _wrap(yaw - self.last_pose[2])
            self.last_pose = (p.x, p.y, yaw)
            self.msg_count += 1

    def reset(self):
        with self._lock:
            self.first_pose = None
            self.last_pose = None
            self.total_path = 0.0
            self.total_yaw = 0.0
            self.msg_count = 0

    def snapshot(self):
        with self._lock:
            displacement = 0.0
            if self.first_pose and self.last_pose:
                displacement = math.hypot(
                    self.last_pose[0] - self.first_pose[0],
                    self.last_pose[1] - self.first_pose[1])
            return {
                "displacement": displacement,
                "path": self.total_path,
                "yaw": self.total_yaw,
                "count": self.msg_count,
            }

    def get_current_multipliers(self, timeout_s: float = 3.0):
        """Read the controller's current multipliers; fall back to 1.0 if unreachable."""
        defaults = {name: 1.0 for name in MULTIPLIER_PARAMS}
        client = self.create_client(GetParameters, f"/{self.controller_name}/get_parameters")
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().warn(
                f"/{self.controller_name}/get_parameters not available; assuming multipliers = 1.0")
            return defaults
        req = GetParameters.Request(names=list(MULTIPLIER_PARAMS))
        future = client.call_async(req)
        t0 = time.time()
        while not future.done() and time.time() - t0 < timeout_s:
            time.sleep(0.05)
        if not future.done() or future.result() is None:
            self.get_logger().warn("Parameter query timed out; assuming multipliers = 1.0")
            return defaults
        values = {}
        for name, pv in zip(MULTIPLIER_PARAMS, future.result().values):
            v = parameter_value_to_python(pv)
            values[name] = float(v) if v is not None else 1.0
        return values


def _wait_for_odom(node: OdomCalibrator, timeout_s: float = 5.0) -> bool:
    t0 = time.time()
    while node.msg_count == 0 and (time.time() - t0) < timeout_s:
        time.sleep(0.1)
    return node.msg_count > 0


def _prompt(label: str, hint: str, node: OdomCalibrator):
    print(f"\n=== {label} ===")
    print(hint)
    input("Position the robot at the START mark, then press ENTER to begin recording ...")
    node.reset()
    input("Perform the manoeuvre. Press ENTER when the robot has STOPPED on the END mark ...")
    snap = node.snapshot()
    if snap["count"] < 2:
        node.get_logger().error("Not enough odometry messages were received during the test.")
        return None
    return snap


def _print_apply(node: OdomCalibrator, new_values: dict):
    print("\n  Apply live (controller re-reads params on the fly):")
    for name, value in new_values.items():
        print(f"    ros2 param set /{node.controller_name} {name} {value:.4f}")
    print("\n  Persist in alphabot_controller/config/<robot_model>/controllers.yaml:")
    for name, value in new_values.items():
        print(f"    {name}: {value:.4f}")


def run_straight_test(node: OdomCalibrator, measured_distance: float):
    current = node.get_current_multipliers()
    snap = _prompt(
        "STRAIGHT TEST (wheel radius)",
        f"Drive the robot in a straight line for exactly {measured_distance:.3f} m\n"
        "(tape measure / laser target). Keep it as straight as you can.",
        node)
    if snap is None:
        return
    odom_distance = snap["displacement"]
    if odom_distance < 1e-3:
        node.get_logger().error("Odom displacement ~0 -- did the robot move?")
        return
    correction = measured_distance / odom_distance
    print(f"\n  measured distance   : {measured_distance:.4f} m")
    print(f"  odom displacement   : {odom_distance:.4f} m   (path length {snap['path']:.4f} m)")
    print(f"  odom error          : {(odom_distance / measured_distance - 1) * 100:+.2f} %")
    print(f"  radius correction   : x {correction:.4f}")
    new_values = {
        "left_wheel_radius_multiplier": current["left_wheel_radius_multiplier"] * correction,
        "right_wheel_radius_multiplier": current["right_wheel_radius_multiplier"] * correction,
    }
    _print_apply(node, new_values)


def run_rotate_test(node: OdomCalibrator, turns: float):
    current = node.get_current_multipliers()
    expected_yaw = turns * 2.0 * math.pi
    snap = _prompt(
        "ROTATE TEST (wheel separation)",
        f"Rotate the robot IN PLACE for exactly {turns:g} full turn(s) "
        f"({math.degrees(expected_yaw):.0f} deg).\n"
        "Mark the heading on the floor (or align to a wall) and stop when you are "
        "back exactly on the mark. Rotate slowly to avoid wheel slip.",
        node)
    if snap is None:
        return
    odom_yaw = snap["yaw"]
    if abs(odom_yaw) < 1e-2:
        node.get_logger().error("Odom yaw change ~0 -- did the robot rotate?")
        return
    if snap["displacement"] > 0.10:
        node.get_logger().warn(
            f"Robot drifted {snap['displacement']:.2f} m during the rotation; "
            "result may be inaccurate.")
    correction = abs(odom_yaw) / expected_yaw
    print(f"\n  expected rotation    : {math.degrees(expected_yaw):.1f} deg")
    print(f"  odom rotation        : {math.degrees(abs(odom_yaw)):.1f} deg")
    print(f"  odom error           : {(correction - 1) * 100:+.2f} %")
    print(f"  separation correction: x {correction:.4f}")
    new_values = {
        "wheel_separation_multiplier": current["wheel_separation_multiplier"] * correction,
    }
    _print_apply(node, new_values)


def main():
    parser = argparse.ArgumentParser(
        description="Calibrate diff-drive odometry geometry (wheel radius / separation).")
    parser.add_argument("--odom-topic", default="/alphabot_controller/odom",
                        help="Odometry topic (default /alphabot_controller/odom)")
    parser.add_argument("--controller", default="alphabot_controller",
                        help="diff_drive_controller node name (default alphabot_controller)")
    sub = parser.add_subparsers(dest="mode", required=True)

    p_straight = sub.add_parser("straight", help="Straight-line test -> wheel radius multipliers")
    p_straight.add_argument("--distance", type=float, default=2.0,
                            help="Measured straight-line distance in metres (default 2.0)")

    p_rotate = sub.add_parser("rotate", help="In-place rotation test -> wheel separation multiplier")
    p_rotate.add_argument("--turns", type=float, default=5.0,
                          help="Number of full in-place turns performed (default 5)")

    args = parser.parse_args()

    rclpy.init()
    node = OdomCalibrator(args.odom_topic, args.controller)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        if not _wait_for_odom(node):
            node.get_logger().error(
                f"No messages on {args.odom_topic} within 5 s. Is the robot running?")
            return
        if args.mode == "straight":
            run_straight_test(node, args.distance)
        else:
            run_rotate_test(node, args.turns)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
