#!/usr/bin/env python3
"""Drive repeatable velocity test profiles and mark each segment for analysis.

Publishes ``geometry_msgs/Twist`` on ``/cmd_vel`` (twist_mux "navigation" input,
so the joystick still overrides it) and events on ``/motion_test/event``:
``begin,<segment>,<v>,<w>`` / ``end,<segment>`` / ``sequence_done`` / ``aborted,<reason>``.

Profiles: ``rotate``, ``straight``, ``ramp`` (slow ramps to find breakaway) or ``all``.
Run it together with ``motion_recorder.py``. Make sure navigation is not publishing
``/cmd_vel`` and the robot has room (straight steps go forward then back).
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, UInt8


class Segment:

    def __init__(self, name, duration, linear=0.0, angular=0.0, ramp=False):
        self.name = name
        self.duration = duration
        self.linear = linear
        self.angular = angular
        self.ramp = ramp

    def command(self, elapsed):
        scale = min(elapsed / self.duration, 1.0) if self.ramp else 1.0
        return self.linear * scale, self.angular * scale


def build_segments(profile, linear_speeds, angular_speeds, hold, rest, repeats,
                   ramp_duration, ramp_linear, ramp_angular):
    segments = []

    def add(name, linear=0.0, angular=0.0, duration=hold, ramp=False):
        segments.append(Segment(name, duration, linear, angular, ramp))
        segments.append(Segment("rest", rest))

    for repeat in range(repeats):
        suffix = f"_r{repeat + 1}" if repeats > 1 else ""
        if profile in ("rotate", "all"):
            for w in angular_speeds:
                add(f"rotate_ccw_{w:.2f}{suffix}", angular=w)
                add(f"rotate_cw_{w:.2f}{suffix}", angular=-w)
        if profile in ("straight", "all"):
            for v in linear_speeds:
                add(f"forward_{v:.2f}{suffix}", linear=v)
                add(f"backward_{v:.2f}{suffix}", linear=-v)
        if profile in ("ramp", "all"):
            add(f"ramp_forward{suffix}", linear=ramp_linear, duration=ramp_duration, ramp=True)
            add(f"ramp_backward{suffix}", linear=-ramp_linear, duration=ramp_duration, ramp=True)
            add(f"ramp_ccw{suffix}", angular=ramp_angular, duration=ramp_duration, ramp=True)
            add(f"ramp_cw{suffix}", angular=-ramp_angular, duration=ramp_duration, ramp=True)
    return segments


class MotionTestSequencer(Node):

    def __init__(self):
        super().__init__("motion_test_sequencer")

        self.declare_parameter("profile", "rotate")
        self.declare_parameter("linear_speeds", [0.1, 0.2, 0.25])
        self.declare_parameter("angular_speeds", [0.5, 1.0, 1.5, 2.0])
        self.declare_parameter("hold_s", 3.0)
        self.declare_parameter("rest_s", 2.0)
        self.declare_parameter("repeats", 1)
        self.declare_parameter("ramp_duration_s", 8.0)
        self.declare_parameter("ramp_max_linear", 0.15)
        self.declare_parameter("ramp_max_angular", 1.5)
        self.declare_parameter("start_delay_s", 3.0)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("abort_on_bumper", True)

        param = lambda name: self.get_parameter(name).value  # noqa: E731
        profile = param("profile")
        if profile not in ("rotate", "straight", "ramp", "all"):
            raise ValueError(f"Unknown profile '{profile}' (rotate|straight|ramp|all)")

        self.segments = [Segment("start_delay", float(param("start_delay_s")))] + build_segments(
            profile,
            [float(v) for v in param("linear_speeds")],
            [float(w) for w in param("angular_speeds")],
            float(param("hold_s")), float(param("rest_s")), int(param("repeats")),
            float(param("ramp_duration_s")), float(param("ramp_max_linear")),
            float(param("ramp_max_angular")),
        )
        self.abort_on_bumper = bool(param("abort_on_bumper"))

        self.cmd_pub = self.create_publisher(Twist, param("cmd_vel_topic"), 10)
        self.event_pub = self.create_publisher(String, "/motion_test/event", 10)
        self.create_subscription(UInt8, "/bumper_state", self.on_bumper, 10)

        self.index = -1
        self.segment_start = None
        self.finished = False
        self.timer = self.create_timer(1.0 / float(param("rate_hz")), self.step)

        total = sum(segment.duration for segment in self.segments)
        self.get_logger().info(
            f"Profile '{profile}': {len(self.segments)} segments, ~{total:.0f} s. "
            "Joystick overrides /cmd_vel; Ctrl-C stops the robot.")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text):
        self.event_pub.publish(String(data=text))

    def publish(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def start_segment(self, index):
        self.index = index
        self.segment_start = self.now()
        segment = self.segments[index]
        if segment.name not in ("rest", "start_delay"):
            self.event(f"begin,{segment.name},{segment.linear:.4f},{segment.angular:.4f}")
            kind = "ramp to" if segment.ramp else "hold"
            self.get_logger().info(
                f"{segment.name}: {kind} v={segment.linear:.2f} m/s w={segment.angular:.2f} rad/s")

    def end_segment(self):
        segment = self.segments[self.index]
        if segment.name not in ("rest", "start_delay"):
            self.event(f"end,{segment.name}")

    def step(self):
        if self.finished:
            return
        if self.index < 0:
            self.start_segment(0)
        elapsed = self.now() - self.segment_start
        if elapsed >= self.segments[self.index].duration:
            self.end_segment()
            if self.index + 1 >= len(self.segments):
                self.finish("sequence_done")
                return
            self.start_segment(self.index + 1)
            elapsed = 0.0
        self.publish(*self.segments[self.index].command(elapsed))

    def on_bumper(self, msg):
        if self.abort_on_bumper and msg.data != 0 and not self.finished and self.index >= 0:
            self.get_logger().error("Bumper pressed: aborting sequence.")
            self.finish("aborted,bumper")

    def finish(self, event):
        self.finished = True
        for _ in range(3):
            self.publish(0.0, 0.0)
        self.event(event)
        self.get_logger().info(f"{event}. Stop the recorder (Ctrl-C) to save the session.")
        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MotionTestSequencer()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if not node.finished:
                node.finish("aborted,interrupted")
        except Exception:  # Context may already be shut down by Ctrl-C.
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
