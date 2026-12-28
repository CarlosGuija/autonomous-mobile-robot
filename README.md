# TurtleBot 4 Autonomy

A ROS 2 project for developing and testing autonomous motion behaviors on the TurtleBot 4 using Gazebo simulation.

## Features

- Linear and angular velocity control
- Odometry-based distance and rotation control
- Custom ROS 2 actions with feedback and cancellation
- Square-motion finite-state machine (FSM)
- Automatic undocking

## Architecture

```mermaid
flowchart LR
    FSM[Move Square FSM] --> Undock[Undock Action<br/>/undock]
    FSM --> Drive[Drive Distance Action<br/>/custom_drive_distance]
    FSM --> Rotate[Rotate Angle Action<br/>/custom_rotate_angle]
    Odom[/odom] --> Drive
    Odom --> Rotate
    Drive --> Cmd[/cmd_vel_unstamped]
    Rotate --> Cmd
    Cmd --> Robot[TurtleBot 4]
```

## Repository Structure

- `turtlebot4_controller`: velocity control, odometry-based motion controllers, action servers, the square-motion FSM, and the launch file.
- `turtlebot4_interfaces`: custom `DriveDistance` and `RotateAngle` ROS 2 action definitions.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo
- TurtleBot 4 simulator packages

## Installation

```bash
git clone https://github.com/CarlosGuija/autonomous-mobile-robot.git turtlebot4_autonomy_ws
cd turtlebot4_autonomy_ws
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-turtlebot4-simulator
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
```

## Usage

In one terminal, start the TurtleBot 4 Gazebo simulator:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py model:=lite
```

In another terminal, launch the square-motion behavior:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot4_controller move_square.launch.py use_sim_time:=true
```
