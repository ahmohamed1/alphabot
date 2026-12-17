"""Record wheel/command/IMU/PID data, optionally while running a test profile.

  # record only (drive with joystick/nav, Ctrl-C to save):
  ros2 launch alphabot_utils motion_test.launch.py label:=floor_manual
  # run a repeatable profile; the session closes itself when the profile ends:
  ros2 launch alphabot_utils motion_test.launch.py run_sequence:=true profile:=rotate label:=floor
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument("label", default_value="", description="Session name suffix"),
        DeclareLaunchArgument("output_dir", default_value="~/alphabot_logs"),
        DeclareLaunchArgument("pid_debug_period_ms", default_value="40",
                              description="Firmware PID row period (20-1000), 0 = off"),
        DeclareLaunchArgument("run_sequence", default_value="false"),
        DeclareLaunchArgument("profile", default_value="rotate",
                              description="rotate | straight | ramp | all"),
        DeclareLaunchArgument("repeats", default_value="1"),
        DeclareLaunchArgument("hold_s", default_value="3.0"),
        DeclareLaunchArgument("rest_s", default_value="2.0"),
    ]

    recorder = Node(
        package="alphabot_utils",
        executable="motion_recorder.py",
        name="motion_recorder",
        output="screen",
        parameters=[{
            "label": LaunchConfiguration("label"),
            "output_dir": LaunchConfiguration("output_dir"),
            "pid_debug_period_ms": ParameterValue(
                LaunchConfiguration("pid_debug_period_ms"), value_type=int),
        }],
    )

    sequencer = Node(
        package="alphabot_utils",
        executable="motion_test_sequencer.py",
        name="motion_test_sequencer",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_sequence")),
        parameters=[{
            "profile": LaunchConfiguration("profile"),
            "repeats": ParameterValue(LaunchConfiguration("repeats"), value_type=int),
            "hold_s": ParameterValue(LaunchConfiguration("hold_s"), value_type=float),
            "rest_s": ParameterValue(LaunchConfiguration("rest_s"), value_type=float),
        }],
    )

    # Give the recorder time to log the robot settling, then close the session.
    stop_after_sequence = RegisterEventHandler(
        OnProcessExit(
            target_action=sequencer,
            on_exit=[TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown(
                reason="motion test sequence finished"))])],
        ),
        condition=IfCondition(LaunchConfiguration("run_sequence")),
    )

    return LaunchDescription(args + [recorder, sequencer, stop_after_sequence])
