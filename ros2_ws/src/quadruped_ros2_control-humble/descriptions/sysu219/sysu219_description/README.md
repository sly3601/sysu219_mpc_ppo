# Sysu219 Description

This repository contains the URDF model of Sysu219.

## Build

Use either full workspace build command in the [project README](../../../../../../README.md#全局编译).

## Visualize the robot

From the build directory, load the workspace and open the robot description in RViz.

```bash
source install/setup.bash
ros2 launch sysu219_description visualize.launch.py
```

## Launch ROS2 Control

See the [project README](../../../../../../README.md) for the normal hardware and Gazebo Classic
startup commands.

### Mujoco Simulator

* Sysu219 Guide Controller
  ```bash
  ros2 launch sysu219_guide_controller mujoco.launch.py pkg_description:=sysu219_description
  ```

### Gazebo Harmonic (ROS2 Jazzy)

Gazebo Harmonic is provided by the `gz_quadruped_playground` package:

```bash
ros2 launch gz_quadruped_playground gazebo.launch.py
```

## Config Files

The `config/` folder holds every parameter file used by the launch files above:

| File | Used by | Content |
| --- | --- | --- |
| `hardware_config.yaml` | real robot (`ros2_control.xacro`) | per-motor port / CAN id / direction / zero offset |
| `robot_control.yaml` | real robot, Mujoco | controller manager + controller parameters, including the fixed poses |
| `gazebo.yaml` | Gazebo (Classic and Harmonic) | same as `robot_control.yaml`, loaded by the Gazebo ros2-control plugin (`gazebo_ros2_control` / `gz_ros2_control`) |

The fixed poses (`stand_pos`, `down_pos`, `prone_pos`, `stand_kp`, `stand_kd`, `prone_kp`, `prone_kd`) must be kept
in sync between `robot_control.yaml` and `gazebo.yaml` — they are duplicated on purpose because Gazebo and the real
robot load different files.
