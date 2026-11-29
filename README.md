# SYSU219 纯 PPO 真机与 Gazebo

本工程使用 ROS 2 Humble。v4 使用 `policy:=hybrid`，支持 InEKF 三轴相对位置的 74 维版、增加三轴线速度的 77 维版，以及直接读取低通 XY 位置和速度的 75 维版。PPO 和 InEKF 共用 250 Hz 主控步态时钟，PPO 按 50 Hz 推理。回看旧版本时，v3 使用 `policy:=local`，第一次真机测试的 v1 使用 `policy:=smooth`。

## 编译

在新终端进入本工程的 `ros2_ws`。现有环境使用 ONNX Runtime 1.18.1（`/opt/onnxruntime`）、ROS 2 `serial` 库（`/usr/local`）、Eigen3 和 yaml-cpp。Gazebo 还需要 Gazebo Classic、`gazebo_ros` 和 `gazebo_ros2_control`。已有这些依赖的机器可以直接编译。

```bash
cd /home/yzz/sysu219_mpc_ppo/ros2_ws
source /opt/ros/humble/setup.bash
```

第一次编译时，从下面两条完整构建命令中选一条执行。克隆到其他位置时，将上面的 `cd` 改成实际路径。

### 普通并行编译

```bash
colcon build \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 限制编译并行度

沿用原工程的低负载编译方式。每次构建一个包，包内最多运行一个编译任务。

```bash
MAKEFLAGS="-j1 -l1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build \
  --executor sequential \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 已有工作区更新控制器和模型

将本工程的新源码和模型文件同步到真机电脑。已有其他依赖包的编译产物时，在上面进入的 `ros2_ws` 终端增量构建。

```bash
MAKEFLAGS="-j1 -l1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build --executor sequential \
  --packages-select sysu219_guide_controller sysu219_description keyboard_input \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 加载环境

真机、Gazebo 和键盘各自的终端都先执行。克隆到其他位置时，将第一行改成对应的 `ros2_ws` 路径。

```bash
cd /home/yzz/sysu219_mpc_ppo/ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

## 真机

在已加载本工作区的终端执行。

```bash
ros2 launch sysu219_guide_controller robot_hardware.launch.py policy:=hybrid rviz:=true
```

入踏步时会检查 IMU 俯仰和横滚各在 ±5° 内。按 `2` 可回固定站姿。

## Gazebo

在已加载本工作区的终端执行，与真机启动命令二选一。

```bash
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=hybrid
```

## RViz 水平速度

真机和 Gazebo 的 RViz 在机身上方显示两支世界系 XY 速度箭头。青色是策略滤波前的 InEKF 速度，每 1 cm/s 对应 3 cm 箭长，最长 0.90 m。橙色位于上方，显示 3、4、5、6 号策略在推理时实际使用的 10 Hz 低通速度，每 1 cm/s 对应 6 cm 箭长，最长 1.20 m。速度低于 0.1 cm/s 时隐藏对应箭头。上方的单行读数并排显示滤波前后的速度大小，单位 cm/s，数值每 100 ms 更新。切回站姿后，橙色箭头和读数随最后一帧过期消失。

## 键盘

另开一个终端，按上面的步骤加载同一工作区，再运行。

```bash
ros2 run keyboard_input keyboard_input
```

每次等姿态切换完成，再按下一次 `2`。从 PASSIVE 开始依次进入全趴、半趴和 FIXEDSTAND。用 `policy:=hybrid` 启动时，在 FIXEDSTAND 站稳后按下表的策略键。踏步中按 `2` 回到固定站姿，等站稳再选下一策略。`W/S` 前后，`A/D` 转向，松开运动键回零速踏步。`6` 号可用 `Z` 左移、`C` 右移，最大横移指令为 0.035 m/s。横移指令下目标前进速度和航向角速度均为零。`1` 进被动阻尼，站稳后按 `8` 先半趴再全趴。

## v4 对照策略

| 键 | 版本 | 训练检查点 |
| --- | --- | --- |
| `3` | Windows 从零训练，74 维速度观测，加外部前后位置 PD | `2026-11-28_01-35-07/model_600.pt` |
| `4` | Windows 单周期速度跟踪版，74 维速度观测 | `2026-11-28_15-32-35/model_999.pt` |
| `5` | Windows 三轴机身加速度奖励版，74 维速度观测 | `2026-11-28_22-32-46/model_1050.pt` |
| `6` | Windows FIXEDSTAND 关节零点，75 维，含目标俯仰 | `2026-11-29_02-33-59/model_875.pt` |
| `7` | `zero_pitch`，俯仰目标 0° | `2026-11-24_12-44-42_zero_pitch/model_999.pt` |
| `9` | 真机历史步态基准，加外部前后位置 PD | `2026-11-23_23-22-04/model_750.pt` |

`3`、`4`、`5` 以当前航向对齐 InEKF 的 XY 速度，Z 保持世界竖直方向。策略以 50 Hz 更新一阶 10 Hz 低通，入场首帧直接初始化。观测最后三维为速度。运动键为 `W/S`、`A/D`。`5` 的三轴机身加速度代价仅用于训练。

`6` 的前 74 维沿用速度版的观测顺序与滤波，关节观测和动作目标均以 FIXEDSTAND 为零点。第 75 维为目标俯仰。入场从 0° 开始，原地和近零指令时以 0.9°/s 过渡到训练范围的最低目标 −2°，两轴速度指令任一超过 3.5 cm/s 或转向指令超过 3°/s 时回到 0°。

`4`、`5`、`6` 和后续新模型直接使用限幅后的运动指令。外层前后位置 PD 仅在表中 `3`、`9` 对应的旧模型上启用，按键和检查点须同时匹配。站立过渡完成且指令归零时，PD 锁定滤波后的 InEKF 位置和当时的前向，后退误差给正 `vx` 补偿。`Kd` 直接作用于滤波后的 InEKF 速度。有运动指令时补偿按配置的速率退回零，叠加补偿后的前后速度限在 ±0.30 m/s。

`3` 和 `9` 的 PD 参数见 `sysu219_description/config/pure_hybrid_gait_ppo.yaml` 的 `rl_key9_hold_*`。更新后可用上面的限制编译并行度命令构建，再沿用原启动命令。之后调参并重启即可。

真机和 Gazebo 沿用原来的键盘通道。`3/4/5/6/7/9` 的旧功能映射已取消，启用 `policy:=hybrid` 后专用于选策略，踏步中按这些键保持当前策略和运动指令。每个策略使用安装目录下的 `model/pure_hybrid_gait_key<N>.onnx`，同名 JSON 可核对轮次和校验值。控制器启动时预加载各策略，空位或模型校验失败时对应按键保持固定站姿。更新模型后需重启控制器以加载新文件。

真机的原地采集在收到原有踏步状态后延迟 0.5 秒开始。采集写入 ROS 2 工作区下的 `log/sysu219_hold/`。

## 维护

本工程的构建命令、环境加载或启动参数有变化时，同步更新本 README。
