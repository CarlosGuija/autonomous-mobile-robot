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
flowchart TD
    FSM["Move Square FSM"] --> Undock["Undock Action"]
    FSM --> Drive["Drive Distance Action"]
    FSM --> Rotate["Rotate Angle Action"]
    Odom["/odom"] --> Drive
    Odom --> Rotate
    Drive --> Cmd["/cmd_vel_unstamped"]
    Rotate --> Cmd
    Cmd --> Robot["TurtleBot 4"]
```

## Repository Structure

- `turtlebot4_controller`: velocity control, odometry-based motion controllers, action servers, the square-motion FSM, and the launch file.
- `turtlebot4_interfaces`: custom `DriveDistance` and `RotateAngle` ROS 2 action definitions.

## Requirements

- Ubuntu 24.04 — follow the [official installation documentation](https://ubuntu.com/desktop/docs/en/24.04/tutorial/install-ubuntu-desktop/).
- ROS 2 Jazzy — follow the [official installation documentation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
- Gazebo Harmonic with ROS 2 Jazzy — install the ROS vendor packages; this avoids a separate Gazebo installation:

  ```bash
  sudo apt install ros-jazzy-ros-gz
  ```

- TurtleBot 4 simulator packages:

  ```bash
  sudo apt install ros-jazzy-turtlebot4-simulator ros-jazzy-irobot-create-nodes
  ```

- `colcon` and `rosdep`:

  ```bash
  sudo apt install python3-colcon-common-extensions python3-rosdep
  ```

Initialize `rosdep` once per machine, then update its package index:

```bash
sudo rosdep init
rosdep update
```

The installation commands above are only necessary when the corresponding tools or packages are not already installed.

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
