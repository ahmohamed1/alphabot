cmake_minimum_required(VERSION 3.8)
project(alphabot_firmware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

pkg_check_modules(SERIAL libserial)

ament_python_install_package(${PROJECT_NAME})

add_library(${PROJECT_NAME} SHARED 
  src/alphabot_interface.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE 
  include
  "${SERIAL_INCLUDE_DIRS}"
)
target_link_libraries(${PROJECT_NAME}
 "${SERIAL_LDFLAGS}")
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  diagnostic_msgs
  std_msgs
)

pluginlib_export_plugin_description_file(hardware_interface alphabot_interface.xml)


install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(
  DIRECTORY include
  DESTINATION include
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/mpu6050_driver.py
  ${PROJECT_NAME}/calibrate_odometry.py
  ${PROJECT_NAME}/uart_diagnostics.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${PROJECT_NAME}
)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  diagnostic_msgs
  std_msgs
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_serial_connection test/test_serial_connection.cpp)
  target_include_directories(test_serial_connection PRIVATE include "${SERIAL_INCLUDE_DIRS}")
  target_link_libraries(test_serial_connection ${PROJECT_NAME} util)
  target_compile_options(test_serial_connection PRIVATE -UNDEBUG)
  ament_target_dependencies(test_serial_connection hardware_interface rclcpp rclcpp_lifecycle std_msgs)
  add_test(NAME serial_connection COMMAND test_serial_connection --ros-args -r __ns:=/alphabot_serial_test)
  set_tests_properties(serial_connection PROPERTIES TIMEOUT 20 ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
