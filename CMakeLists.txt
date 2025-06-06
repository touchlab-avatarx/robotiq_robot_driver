cmake_minimum_required(VERSION 3.20)
project(robotiq_robot_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  message("${PROJECT_NAME}: You did not request a specific build type: selecting 'Release'.")
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(realtime_tools REQUIRED)

pkg_check_modules(modbus REQUIRED libmodbus)

include_directories(include)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_manager
  controller_manager_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)

add_library(robotiq_robot_driver_plugin
  SHARED
  src/hardware_interface.cpp
)
target_link_libraries(
  robotiq_robot_driver_plugin
  ${modbus_LIBRARIES}
)
target_include_directories(
  robotiq_robot_driver_plugin
  PRIVATE
  include
  ${modbus_INCLUDE_DIRS}
)
target_compile_options(
  robotiq_robot_driver_plugin
  PUBLIC
  ${modbus_CFLAGS_OTHER}
)
ament_target_dependencies(
  robotiq_robot_driver_plugin
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)
pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)

add_executable(robotiq_ros2_control_node src/node.cpp)
target_include_directories(robotiq_ros2_control_node PUBLIC ${controller_manager_INCLUDE_DIRS})
target_link_libraries(robotiq_ros2_control_node ${controller_manager_LIBRARIES})
ament_target_dependencies(robotiq_ros2_control_node
  controller_interface
  hardware_interface
  rclcpp
)

install(
  TARGETS robotiq_ros2_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS robotiq_robot_driver_plugin
  DESTINATION lib
)
install(
  DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch udev
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  include
)
ament_export_libraries(
  robotiq_robot_driver_plugin
)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()
