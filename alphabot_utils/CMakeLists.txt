cmake_minimum_required(VERSION 3.8)
project(alphabot_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(twist_mux_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SERIAL libserial)

# find_package(cv_bridge REQUIRED)
# find_package(OpenCV REQUIRED)


# include_directories(
#   include
#   ${OpenCV_INCLUDE_DIRS}
# )

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)


add_executable(safety_stop src/safety_stop.cpp)
ament_target_dependencies(safety_stop rclcpp std_msgs sensor_msgs geometry_msgs twist_mux_msgs rclcpp_action visualization_msgs)

add_executable(robot_drive src/robot_drive.cpp)
ament_target_dependencies(robot_drive rclcpp std_msgs sensor_msgs geometry_msgs tf2_ros tf2_geometry_msgs)

add_executable(imu_publisher src/imu_publisher.cpp)
ament_target_dependencies(imu_publisher rclcpp std_msgs sensor_msgs)


add_executable(follow_wall src/follow_wall.cpp)
ament_target_dependencies(follow_wall rclcpp geometry_msgs sensor_msgs)

add_executable(follow_gap src/follow_gap.cpp)
ament_target_dependencies(follow_gap rclcpp geometry_msgs sensor_msgs)


add_executable(pure_pursuit src/pure_pursuit.cpp)
ament_target_dependencies(pure_pursuit rclcpp geometry_msgs sensor_msgs nav_msgs visualization_msgs tf2_ros)

add_executable(servicebot_scan_filter src/servicebot_scan_filter.cpp)
ament_target_dependencies(servicebot_scan_filter rclcpp sensor_msgs)


target_include_directories(imu_publisher PUBLIC
 "${SERIAL_INCLUDE_DIRS}")
 target_link_libraries(imu_publisher
 "${SERIAL_LDFLAGS}")

# add_executable(tack_robot_position src/tack_robot_position.cpp)
# ament_target_dependencies(tack_robot_position rclcpp std_msgs sensor_msgs cv_bridge)

# target_link_libraries(tack_robot_position
#   ${OpenCV_LIBS}
# )

ament_python_install_package(${PROJECT_NAME})


install(TARGETS
  safety_stop
  robot_drive
  imu_publisher
  follow_wall
  follow_gap
  pure_pursuit
  servicebot_scan_filter
  # tack_robot_position
  DESTINATION lib/${PROJECT_NAME}
)


install(PROGRAMS
  ${PROJECT_NAME}/safety_stop.py
  ${PROJECT_NAME}/virtual_joystick.py
  ${PROJECT_NAME}/detect_edge.py
  ${PROJECT_NAME}/gotogoal.py
  ${PROJECT_NAME}/motion_recorder.py
  ${PROJECT_NAME}/motion_test_sequencer.py
  ${PROJECT_NAME}/motion_analysis.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_motion_analysis test/test_motion_analysis.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
