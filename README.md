# Control Command Package

A ROS2 package for controlling DENSO robots through simple text commands. This package provides a unified interface for pose control, joint control, and linear insertion operations.

## Overview

The `control_command` package enables intuitive robot control through string-based commands published to a ROS2 topic. It integrates with MoveIt for motion planning and supports both simulation and real robot environments.

## Features

- **Pose Control**: Move robot to specific Cartesian coordinates
- **Joint Control**: Direct joint angle control for precise positioning  
- **Linear Insertion**: Specialized insertion operations along Z-axis
- **Status Monitoring**: Real-time robot state and position feedback
- **Dual Environment**: Automatic detection of simulation vs real robot
- **Error Handling**: Comprehensive error reporting and suggested alternatives

## Package Structure

```
control_command/
├── CMakeLists.txt
├── package.xml
├── include/
│   └── insert_strategy.hpp      # Header for insertion strategy
├── src/
│   ├── robot_controller_node.cpp  # Main control node
│   └── insert_strategy.cpp       # Insertion strategy implementation
└── launch/
    └── robot_control.launch.py   # Launch file for easy startup
```

## Dependencies

- `rclcpp` - ROS2 C++ client library
- `std_msgs` - Standard ROS2 message types
- `geometry_msgs` - Geometry-related message types
- `moveit_ros_planning_interface` - MoveIt planning interface
- `moveit_msgs` - MoveIt message types
- `tf2_geometry_msgs` - Transform geometry messages

## Installation

1. **Clone the package into your ROS2 workspace:**
   ```bash
   cd ~/your_ros2_workspace/src
   git clone <repository_url>
   ```

2. **Install dependencies:**
   ```bash
   cd ~/your_ros2_workspace
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. **Build the package:**
   ```bash
   colcon build --packages-select control_command
   source install/setup.bash
   ```

## Usage

### Starting the System

#### For Simulation (Gazebo):
```bash
# Terminal 1: Start robot simulation
ros2 launch denso_robot_bringup denso_robot_bringup.launch.py model:=vp6242 sim:=true

# Terminal 2: Start control node
ros2 run control_command robot_control_node
```

#### For Real Robot:
```bash
# Terminal 1: Start real robot
ros2 launch denso_robot_bringup denso_robot_bringup.launch.py model:=vp6242 sim:=false ip_address:=192.168.1.100

# Terminal 2: Start control node  
ros2 run control_command robot_control_node --ros-args -p use_sim_time:=false
```

### Command Interface

Send commands via the `/robot_command` topic:

```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: '<command>'"
```

## Supported Commands

### 1. Pose Control
Move robot end-effector to specific Cartesian coordinates:
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'pose <x> <y> <z>'"
```
**Example:**
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'pose 0.3 0.1 0.5'"
```

### 2. Joint Control
Control individual joint angles (in radians):
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'joints <j1> <j2> <j3> <j4> <j5> <j6>'"
```
**Example:**
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'joints 0.0 0.5 -0.3 0.0 0.0 0.0'"
```

### 3. Linear Insertion
Perform linear insertion/extraction along Z-axis:
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'insert <distance>'"
```
**Examples:**
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'insert 0.02'"   # Insert 2cm down
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'insert -0.02'"  # Extract 2cm up
```

### 4. Status Query
Get current robot position and suggested nearby targets:
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String "data: 'current'"
```

## Command Output Example

When you send a command, you'll see detailed feedback:

```
[Command #1] Input received: 'pose 0.3 0.1 0.5'
Command parsed successfully, type: 'pose'
Starting control execution...
Pose command parameters: x=0.300, y=0.100, z=0.500
Setting target pose...
Current position: (0.293, -0.006, 1.115)
Target position: (0.300, 0.100, 0.500)
Distance to target: 0.625 m
Planning motion...
Executing pose motion...
Pose motion completed successfully!
Final position: (0.300, 0.100, 0.500)
Command #1 execution time: 3.45 seconds
========================================
```

## Error Handling

The package provides comprehensive error messages and suggestions:

- **Planning failures**: Suggests alternative positions or smaller movements
- **Unreachable targets**: Provides nearby achievable coordinates
- **Joint limits**: Warns about joint constraint violations
- **Collision detection**: Reports potential obstacles

## Troubleshooting

### Common Issues:

1. **"Could not find parameter robot_description_semantic"**
   - Ensure MoveIt is running before starting the control node
   - Check that `use_sim_time` parameter matches your environment

2. **"Planning failed" or "Catastrophic failure"**
   - Target position may be outside robot workspace
   - Try smaller movements or use `current` command for suggestions
   - Consider using joint-space movements instead

3. **"Failed to fetch current robot state"**
   - Check time synchronization between nodes
   - Verify `/joint_states` topic is publishing

### Debug Commands:

```bash
# Check if MoveIt is running
ros2 node list | grep move_group

# Check joint states
ros2 topic echo /joint_states --once

# Verify robot description parameters
ros2 param list | grep robot_description
```

## Advanced Configuration

### Custom Planning Parameters

Modify planning settings in `robot_controller_node.cpp`:

```cpp
move_group_->setPlanningTime(20.0);      // Planning timeout (seconds)
move_group_->setNumPlanningAttempts(15); // Number of planning attempts
move_group_->setGoalTolerance(0.01);     // Goal position tolerance (meters)
```

### Adding New Commands

To add new command types:

1. Update the command parsing in `commandCallback()`
2. Implement the new command function
3. Add command description to `printSupportedCommands()`

## API Reference

### Main Classes

- **`RobotController`**: Primary control node class
- **`InsertStrategy`**: Specialized insertion operations

### Key Methods

- `moveToPose(x, y, z)`: Execute Cartesian movement
- `moveToJoints(joints)`: Execute joint movement
- `executeInsert(distance)`: Perform linear insertion
- `getCurrentStatus()`: Query robot state

## Contributing

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Test thoroughly in both simulation and real robot environments
5. Submit a pull request

## License

This package is licensed under the Apache License 2.0.

## Support

For issues and questions:
- Check the troubleshooting section above
- Review MoveIt documentation for planning issues
- Ensure proper robot calibration and setup

## Version History

- **v1.0.0**: Initial release with basic pose, joint, and insertion control
- **v1.1.0**: Added status monitoring and error handling improvements
- **v1.2.0**: Enhanced environment detection and debugging features
