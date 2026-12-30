# TurtleBot 4 Autonomy

A ROS 2 project for developing and testing autonomous motion behaviors on the TurtleBot 4 using Gazebo simulation.

## Features

- Linear and angular velocity control
- Odometry-based distance and rotation control
- Custom ROS 2 actions with feedback and cancellation
- Square-motion finite-state machine (FSM)
- Automatic undocking
- LiDAR scan filtering, TF2 transformation, and PointCloud2 publication
- RViz visualization of the transformed LiDAR point cloud

## Architecture

```mermaid
flowchart TD
    FSM["Move Square FSM"] --> Undock["Undock Action"]
    FSM --> Drive["Drive Distance Action Server"]
    FSM --> Rotate["Rotate Angle Action Server"]
    Odom["/odom"] --> Drive
    Odom --> Rotate
    Drive --> Distance["Distance Controller"]
    Rotate --> Angle["Angle Controller"]
    Distance --> Cmd["/cmd_vel_unstamped"]
    Angle --> Cmd
    Cmd --> Robot["TurtleBot 4"]
    Robot --> Scan["/scan"]
    Scan --> Lidar["LiDAR Processor"]
    Lidar --> Points["/lidar/points"]
    Points --> RViz["RViz2"]
```

## Repository Structure

- `turtlebot4_controller/controllers`: ROS-independent distance and angle controllers.
- `turtlebot4_controller/action_servers`: ROS 2 action servers that connect odometry, controllers, velocity commands, feedback, and cancellation.
- `turtlebot4_controller/perception`: LiDAR processing and TF2-based point-cloud generation.
- `turtlebot4_controller/move_square.py`: square-motion FSM and action clients.
- `turtlebot4_controller/launch`: simulation, motion behavior, and LiDAR visualization launch files.
- `turtlebot4_controller/rviz`: RViz configuration for the transformed LiDAR point cloud.
- `turtlebot4_interfaces`: custom `DriveDistance` and `RotateAngle` ROS 2 action definitions.

## Requirements

The following requirements should already be installed by the user before starting work with this repository:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot 4 simulator packages
- `colcon`
- `rosdep`

## Setup and Build

These commands assume the prerequisites above are already installed. They install the project-specific dependencies and build the workspace.

```bash
git clone https://github.com/CarlosGuija/autonomous-mobile-robot.git turtlebot4_autonomy_ws
cd turtlebot4_autonomy_ws

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y

colcon build --symlink-install
source install/setup.bash
```

## Usage

In one terminal, start the TurtleBot 4 Gazebo simulator:

Before validation, restore the temporary system-file change from the experiment:

```bash
sudo cp /opt/ros/jazzy/share/irobot_create_control/config/control.yaml.bak \
  /opt/ros/jazzy/share/irobot_create_control/config/control.yaml
```

The project-owned launch file applies the calibrated differential-drive YAML before the controller initializes:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot4_controller turtlebot4_gz_calibrated.launch.py model:=lite
```

In another terminal, launch the square-motion behavior:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot4_controller move_square.launch.py use_sim_time:=true
```

To visualize the transformed LiDAR point cloud, keep the calibrated simulator running and start:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot4_controller lidar_visualization.launch.py use_sim_time:=true
```

The LiDAR processor filters invalid measurements from `/scan`, transforms valid points to `base_link` using TF2, and publishes the complete point cloud on `/lidar/points` for RViz2.
