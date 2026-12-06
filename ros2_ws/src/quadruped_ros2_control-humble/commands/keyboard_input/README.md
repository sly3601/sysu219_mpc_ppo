# Keyboard Input

This node will read the keyboard input and publish a control_input_msgs/Input message.

Tested environment:
* Ubuntu 24.04
  * ROS2 Jazzy
* Ubuntu 22.04
  * ROS2 Humble

### Build Command

Use either full workspace build command in the [project README](../../../../../README.md#全局编译).

### Launch Command

From the build directory, run:

```bash
source install/setup.bash
ros2 run keyboard_input keyboard_input
```

## 1. Use Instructions for Sysu219 Guide

### 1.1 Control Mode
The keys map directly to the `command` field of `control_input_msgs/msg/Inputs`:

With the default Hybrid controller, keys `3`, `4`, `5`, `6`, `7`, and `9` select PPO
policies from settled FIXEDSTAND. Key `3` selects the omnidirectional InEKF diagonal trot and key
`4` selects the forward-walking InEKF baseline. These keys are ignored while trotting. Press `2` and wait for FIXEDSTAND
before selecting another policy. The old assignments for these six keys have been removed.

| Key | command | Effect |
| --- | --- | --- |
| 1 | 1 | PASSIVE (kp=0, kd=1 passive damping), always available |
| 2 | 2 | Cycle the fixed poses: PRONE → DOWN → STAND → DOWN → STAND → ... |
| 3–7, 9 | 3–7, 9 | Select the corresponding Hybrid PPO policy from settled FIXEDSTAND |
| 8 | 8 | PRONE: from FIXED STAND it goes to DOWN first and then continues to PRONE automatically |
| 0 | 10 | Enter or switch the single-point stance test when using a dedicated test launch |

* Starting from PASSIVE, the first press of `2` goes to PRONE, then DOWN, then STAND, and afterwards
  `2` toggles between DOWN and STAND.
* `1` switches to PASSIVE from any state, and is not blocked by the pose transition lock.
* Wait for each fixed-pose transition to finish (about 2 seconds) before pressing the next mode key.
* While trotting, `2` returns to FIXEDSTAND and `1` enters PASSIVE. Space clears the walking
  command. Ctrl+C closes the keyboard node; return to FIXEDSTAND or PASSIVE first.

### 1.2 Control Input
* `W/S` moves forward or backward, `Z/C` moves left or right, and `A/D` turns left or right.
* The keyboard sends all three axes together. Key `3` accepts combinations such as `W+Z+A`.
  A single axis reaches its limit after about 3 seconds. For key `3`, releasing a direction sends zero
  on that axis. With all axes at zero, the active diagonal pair lands before the robot stands.
  Holding both directions requests zero on that axis.
* Space clears all movement commands immediately. `I/K` and `J/L` retain the fixed-pose adjustments outside trotting.

## 2. FixedStand Offset Keyboard

The same package also installs `fixedstand_offset_keyboard`, a small debug node that publishes a
per-joint offset on `/fixedstand_offset_cmd`. It is not started by any launch file.

```bash
ros2 run keyboard_input fixedstand_offset_keyboard
```

* `[` / `]`: select the current joint (0~11)
* `-` / `+`: decrease / increase the current joint offset by 0.01 rad
* `r`: clear the current joint offset
