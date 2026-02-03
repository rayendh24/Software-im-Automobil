# PS4 Controller Package

This ROS2 package provides PS4 controller integration for the AUNA project.

## Overview

The package includes:
- PS4 controller configuration for joystick input
- Launch files for starting the joy and joy_teleop nodes
- Namespace support for multi-robot scenarios

## Nodes

### joy_node
- **Package**: `joy`
- **Executable**: `joy_node`
- **Description**: Reads input from the PS4 controller and publishes joy messages

### joy_teleop
- **Package**: `joy_teleop`
- **Executable**: `joy_teleop`
- **Description**: Maps joystick inputs to ROS topics and services

## Configuration

The controller mapping is defined in `config/ps4_controller.yml`:

- **Manual Control**: Left stick controls drive speed and steering
- **Emergency Stop**: Options button triggers emergency stop
- **Release Emergency**: Share button releases emergency stop
- **Source Selection**: Different buttons select command velocity sources

## Usage

### Basic Launch
```bash
ros2 launch ps4_controller ps4_controller.launch.py
```

### With Custom Device
```bash
ros2 launch ps4_controller ps4_controller.launch.py joy_device:=/dev/input/js0
```

### With Namespace
```bash
ros2 launch ps4_controller ps4_controller.launch.py namespace:=robot1
```

## Button Mapping

- **Left Stick**: Drive control (speed/steering)
- **R2**: Deadman switch for manual control
- **Square**: Select PS4 control source
- **Circle**: Turn off control source
- **Triangle**: Select navigation control source
- **X**: Select teleop control source
- **Options**: Emergency stop
- **Share**: Release emergency stop

## Requirements

- PS4 controller connected via USB or Bluetooth
- Device accessible at `/dev/input/ps4-controller` (or specified device path)
- `joy` and `joy_teleop` packages installed
