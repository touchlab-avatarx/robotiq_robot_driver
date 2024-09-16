# Robotiq Robot Driver

## Overview

The `robotiq_robot_driver` package provides a ROS2 interface for the Robotiq 2F gripper, integrating the hardware with the ROS2 control framework. This package includes a hardware interface for controlling and monitoring the gripper's state and commands, with support for position, velocity, and effort interfaces.

## ROS2 Control Hardware Interface

### Hardware Interface

The `RobotiqPositionHardwareInterface` class implements a hardware interface for the Robotiq 2F gripper. It provides:
- **Effort Command**: To send commands to the gripper.
- **Position State**: To read the current position state of the gripper.
- **Velocity State**: To read the current velocity state of the gripper.

### C++ API

The API is encapsulated in the `hardware_interface` namespace. The key class is `RobotiqPositionHardwareInterface`, which handles communication with the gripper hardware using the Modbus protocol. It provides methods to initialize, activate, deactivate, and read/write commands and states.

### Configuration Files

- **`robotiq_controllers.yaml`**: Contains configurations for different controllers such as joint state broadcaster, joint trajectory controller, and position controllers. 
  - **Port Names**: Define the communication ports.
  - **Filter Values**: Set parameters like update rates and constraints.
  - **Dependencies**: Make sure to have the `controller_manager`, `hardware_interface`, `rclcpp`, and `modbus` libraries installed.

## Nodes and Scripts

### Nodes

- **`robotiq_ros2_control_node`**: The main ROS2 node for interfacing with the Robotiq gripper.

### Parameters and Configuration

- **`roboti1_control.py`**: Launch file that starts the ROS2 nodes and sets up parameters. It includes configurations for robot description, controllers, and optional RViz visualization.

### Library/Module Overview

- **`hardware_interface.cpp`**: Implements the `RobotiqPositionHardwareInterface` class.
- **`node.cpp`**: Contains the implementation of the ROS2 control node.

### Launch Files

- **`robotiq_control.py`**: Launch file that sets up the gripper control node and other necessary nodes. It supports configuring parameters for different controllers and the robot description.

### Example Usage

To use the package, create a ROS2 workspace, build the package, and launch it with the provided launch file. Example commands:

```sh
# Build the package
colcon build --packages-select robotiq_robot_driver

# Source the workspace
source install/setup.bash

# Launch the nodes
ros2 launch robotiq_robot_driver roboti1_control.py
```

### Dependencies

- **ROS2 Packages**: `controller_manager`, `robot_state_publisher`, `rviz2`, `rclcpp`, `rclcpp_lifecycle`
- **C++ Libraries**: `libmodbus-dev`

## C++ Executables/Library

### Executables

- **`robotiq_ros2_control_node`**: Main executable for the ROS2 control interface.

### Library

- **`robotiq_robot_driver_plugin`**: Shared library that provides the `RobotiqPositionHardwareInterface` implementation.

### Dependencies

Ensure you have the required ROS2 packages and C++ libraries:

- `ament_cmake`
- `controller_manager`
- `hardware_interface`
- `pluginlib`
- `rclcpp`
- `rclcpp_lifecycle`
- `libmodbus-dev`

### Installation

To install the package, follow these steps:

1. Clone the repository into your ROS2 workspace:

   ```sh
   cd ~/ros2_ws/src
   git clone https://github.com/your-repo/robotiq_robot_driver.git
   ```

2. Build the package:

   ```sh
   cd ~/ros2_ws
   colcon build
   ```

3. Source the workspace:

   ```sh
   source install/setup.bash
   ```

### Examples/CLI

- **CLI Example**: Use the provided launch file to start the system and interact with the gripper through ROS2 commands.

## License

This package is licensed under the Touchlab Limited license.

## Maintainer

- Vladimir Ivan (vlad@touchlab.io)
