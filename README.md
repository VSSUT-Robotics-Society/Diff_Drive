# Differential Drive AMR

A ROS 2 Jazzy-based differential-drive mobile robot featuring physical hardware integration, Gazebo Harmonic simulation, LiDAR-based SLAM and autonomous navigation using Nav2.

## 1. Project Overview

The project consists of a differential-drive mobile robot with:

- Custom URDF/Xacro robot description.
- Gazebo Harmonic simulation with a warehouse environment.
- Arduino-based motor control and encoder feedback.
- YDLIDAR G2 for environmental perception.
- ROS 2 Control for hardware interfacing.
- SLAM Toolbox for mapping.
- Nav2 for autonomous navigation.

Both simulation and physical hardware use the same basic robot model, with separate control configurations.

## 2. Requirements

### Software

| Requirement | Version / Package |
|---|---|
| Operating System | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy |
| Simulator | Gazebo Harmonic |
| Build System | Colcon |
| Python | Python 3.12 |
| Visualization | RViz2 |

### ROS 2 Packages

- `xacro`
- `robot_state_publisher`
- `joint_state_publisher`
- `joint_state_publisher_gui`
- `rviz2`
- `ros_gz`
- `ros_gz_sim`
- `ros_gz_bridge`
- `ros2_control`
- `ros2_controllers`
- `controller_manager`
- `slam_toolbox`
- `navigation2`
- `nav2_bringup`

Additional dependencies:

- `python3-serial` (PySerial)
- `joint_state_topic_hardware_interface`
- YDLIDAR ROS 2 driver dependencies.

### Hardware

| Component | Purpose |
|---|---|
| Arduino Nano | Motor control and encoder interface |
| DC Geared Motors | Differential-drive locomotion |
| Motor Driver | Motor power and direction control |
| YDLIDAR G2 | 2D environmental perception |
| Caster Wheels | Passive support |
| Battery and Power Electronics | Robot power supply |

## 3. Launch File Reference

### Robot Description and Simulation

| Package | Launch file | Description |
|---|---|---|
| `diff_drive_description` | `urdf.launch.py` | Displays the robot model in RViz without Gazebo. |
| `diff_drive_description` | `spawn_robot.launch.py` | Spawns the robot into an already-running Gazebo world. |
| `diff_drive_description` | `gazebo.launch.py` | Starts an empty Gazebo world, spawns the robot and opens RViz. |
| `rs_warehouse` | `warehouse_world.launch.py` | Launches only the warehouse world in Gazebo. |
| `rs_warehouse` | `rs_warehouse.launch.py` | Starts the complete warehouse simulation, including the robot, Gazebo-ROS bridge and RViz. |

### Physical Hardware

| Package | Launch file | Description |
|---|---|---|
| `ydlidar_ros2_driver` | `ydlidar_launch.py` | Starts the physical YDLIDAR. |
| `diff_drive_hardware` | `bringup.launch.py` | Starts the complete physical robot system. |

## 4. Installation

### Step 1: Install ROS 2 Jazzy

Install Ubuntu 24.04 and ROS 2 Jazzy.

Official installation instructions:

https://docs.ros.org/en/jazzy/Installation.html

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

### Step 2: Install Required Packages

```bash
sudo apt update

sudo apt install \
ros-jazzy-xacro \
ros-jazzy-robot-state-publisher \
ros-jazzy-joint-state-publisher \
ros-jazzy-joint-state-publisher-gui \
ros-jazzy-rviz2 \
ros-jazzy-ros-gz \
ros-jazzy-ros2-control \
ros-jazzy-ros2-controllers \
ros-jazzy-controller-manager \
ros-jazzy-joint-state-topic-hardware-interface \
ros-jazzy-slam-toolbox \
ros-jazzy-navigation2 \
ros-jazzy-nav2-bringup \
python3-serial
```

### Step 3: Clone the Repository

Create the workspace directory and clone the repository directly into its `src` folder.

```bash
mkdir -p ~/diff_drive_amr

git clone <YOUR_REPOSITORY_URL> ~/diff_drive_amr/src
```

Navigate to the workspace:

```bash
cd ~/diff_drive_amr
```

### Step 4: Install Remaining Dependencies

Install any additional dependencies declared in the package manifests:

```bash
rosdep update

rosdep install --from-paths src --ignore-src -r -y
```

### Step 5: Build the Workspace

```bash
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

For convenience, add both source commands to your `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/diff_drive_amr/install/setup.bash
```

## 5. Simulation Startup Procedure

The simulation uses Gazebo Harmonic's native DiffDrive system plugin for wheel movement, rather than the physical robot's ROS 2 Control hardware interface.

### Option A: Complete Warehouse Simulation

This is the recommended way to start the complete simulation.

```bash
source /opt/ros/jazzy/setup.bash
source ~/diff_drive_amr/install/setup.bash

ros2 launch rs_warehouse rs_warehouse.launch.py
```

This automatically starts:

1. Gazebo Harmonic with the warehouse world.
2. Robot State Publisher.
3. Robot spawning.
4. Gazebo-ROS topic bridge.
5. RViz2 with the warehouse configuration.

### Option B: Launch Warehouse and Robot Separately

**Terminal 1 – Start warehouse:**

```bash
source ~/diff_drive_amr/install/setup.bash

ros2 launch rs_warehouse warehouse_world.launch.py
```

**Terminal 2 – Spawn robot:**

```bash
source ~/diff_drive_amr/install/setup.bash

ros2 launch diff_drive_description spawn_robot.launch.py
```

### Option C: Empty Gazebo World

To test the robot in an empty world:

```bash
ros2 launch diff_drive_description gazebo.launch.py
```

## 6. Physical Robot Startup Procedure

Before starting the robot, ensure:

- Arduino is connected.
- YDLIDAR is connected.
- Motor driver and power supply are connected.

### Step 1: Upload Arduino Firmware

Open:

```text
src/Arduino/diff_hardware_arduino.ino
```

Upload the firmware to the Arduino Nano.

### Step 2: Check Serial Devices

Connect the Arduino and LiDAR.

Check the available serial devices:

```bash
ls /dev/ttyUSB*
```

The current configuration is:

| Device | Serial Port |
|---|---|
| Arduino Nano | `/dev/ttyUSB0` |
| YDLIDAR G2 | `/dev/ttyUSB1` |

### Step 3: Start Complete Hardware Bringup

```bash
source /opt/ros/jazzy/setup.bash
source ~/diff_drive_amr/install/setup.bash

ros2 launch diff_drive_hardware bringup.launch.py
```

The launch file starts the complete hardware stack, including the robot description, controller manager, controller spawners, Arduino interface, twist converter and LiDAR driver.

There is no need to launch the LiDAR or Arduino interface separately when using the complete bringup launch file.

## 7. Serial Port Configuration

The current serial port assignments are:

| Device | Current Port | Configuration |
|---|---|---|
| Arduino Nano | `/dev/ttyUSB0` | `arduino_interface.py` |
| YDLIDAR G2 | `/dev/ttyUSB1` | `params/ydlidar.yaml` |

### Changing the Arduino Port

The Arduino serial port can be changed in:

```text
src/diff_drive_hardware/diff_drive_hardware/arduino_interface.py
```

Alternatively, the bringup launch file exposes a `serial_port` launch argument.

For example:

```bash
ros2 launch diff_drive_hardware bringup.launch.py serial_port:=/dev/ttyUSB0
```

### Changing the LiDAR Port

Open:

```text
src/ydlidar_ros2_driver/params/ydlidar.yaml
```

Change the serial port parameter to match the device:

```yaml
port: /dev/ttyUSB1
```

### Serial Port Permissions

If you encounter permission errors:

```bash
sudo usermod -a -G dialout $USER
```

Log out and log back in for the group change to take effect.

**Important:** USB serial assignments can change depending on the order in which devices are connected. Always verify the ports before starting hardware bringup.

## Notes

- The simulation uses Gazebo Harmonic's native DiffDrive plugin.
- The physical robot uses ROS 2 Control with `JointStateTopicSystem`.
- The simulation and physical robot use separate robot descriptions.
- The complete simulation can be started using `rs_warehouse.launch.py`.
- The complete physical robot can be started using `bringup.launch.py`.
- SLAM and Nav2 are functional but still require optimization.