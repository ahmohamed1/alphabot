import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import TimerAction

sys.path.append(os.path.dirname(__file__))
from robot_model import get_robot_model, VALID_ROBOT_MODELS  # noqa: E402


def generate_launch_description():

    selected_model = get_robot_model()

    robot_model_arg = DeclareLaunchArgument(
        name="robot_model",
        default_value="servicebot",
        description=f"Robot model to bring up. One of {VALID_ROBOT_MODELS}"
    )
    robot_model = LaunchConfiguration("robot_model")
    is_servicebot = PythonExpression(["'", robot_model, "' == 'servicebot'"])

    serial_device_arg = DeclareLaunchArgument(
        "serial_device",
        default_value=os.environ.get("SERIAL_DEVICE", "/dev/ttyS0"),
        description="Pico serial device: /dev/ttyACM0 for USB or /dev/serial0 for GPIO UART",
    )


    use_sim_time_arg = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="False",
        description="Use simulated time"
    )
    alphabot_controller_pkg = get_package_share_directory("alphabot_controller")

    use_slam_arg = DeclareLaunchArgument(
        "use_slam",
        default_value="false"
    )

    hardware_interface = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("alphabot_firmware"),
            "launch",
            "hardware_interface.launch.py"
        ),
        launch_arguments={
            "robot_model": robot_model,
            "serial_device": LaunchConfiguration("serial_device"),
        }.items(),
    )

    # 1. Remap the raw scanner output to /scan_raw
    scanner = Node(
        package="xv_11_driver",
        executable="xv_11_driver",
        condition=UnlessCondition(is_servicebot),
        remappings=[
            ('/scan', '/scan_raw')
        ]
    )

    # 2. Add the Laser Scan Filter Node
    # Assumes your configuration file is placed in your controller package config folder
    laser_filter_config = os.path.join(
        alphabot_controller_pkg,
        "config",
        "laser_filter_config.yaml"
    )

    laser_filter_node = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        name="laser_filter_node",
        condition=UnlessCondition(is_servicebot),
        parameters=[laser_filter_config],
        remappings=[
            ('/scan', '/scan_raw'),          # Target the incoming raw data
            ('/scan_filtered', '/scan')      # Output clean data to the default /scan topic
        ]
    )

    controller = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("alphabot_controller"),
            "launch",
            "controller.launch.py",
        ),
        launch_arguments={
            "use_simple_controller": "False",
            "use_python": "False",
        }.items(),
    )

    twist_mux_launch = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("twist_mux"),
            "launch",
            "twist_mux_launch.py"
        ),
        launch_arguments={
            "cmd_vel_out": "alphabot_controller/cmd_vel_unstamped",
            "config_locks": os.path.join(alphabot_controller_pkg, "config", "twist_mux_locks.yaml"),
            "config_topics": os.path.join(alphabot_controller_pkg, "config", "twist_mux_topics.yaml"),
            "config_joy": os.path.join(alphabot_controller_pkg, "config", "twist_mux_joy.yaml"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )

    twist_relay_node = Node(
        package="alphabot_controller",
        executable="twist_relay",
        name="twist_relay",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}]
    )


    robot_localization_launch = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[{"use_sim_time": False}]
    )



    return LaunchDescription(
        [
            SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
            robot_model_arg,
            serial_device_arg,
            use_sim_time_arg,
            use_slam_arg,
            hardware_interface,
            controller,
            scanner,
            laser_filter_node,  # Added to the running node execution list
            twist_relay_node,
            twist_mux_launch,
            robot_localization_launch,
        ]
    )