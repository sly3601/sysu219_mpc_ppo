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

如果是在仓库根目录执行的 colcon，以上步骤也从同一个仓库根目录加载 `install/local_setup.bash`。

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

若 Gazebo 启动日志报 `X_GLXCreateContext`，并且生成机器人时找不到 `/spawn_entity`，可在这次启动中使用 Mesa 软件渲染。同一参数也可追加到下面的吊装命令。

```bash
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=hybrid software_rendering:=true
```

## 单点防倒限位测试

Gazebo 使用同一个控制器。支撑对角腿踩地承重，机身上方的单点约束允许平移和偏航，只限制俯仰和横滚。两轴各允许 ±8°，合成倾角最大约 11°，用来模拟防倒绳在接近 10° 时兜住机身的效果。

```bash
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=hybrid suspended_stance_test:=true
```

真机沿用上面的启动命令。固定好上方防倒绳，保留松量，让支撑腿正常踩地承重，再在已加载工作区的终端启用测试。

```bash
ros2 param set /sysu219_guide_controller suspended_stance_test_enabled true
```

- 到 FIXEDSTAND 后，等关节到位，再按 `0`。对齐测试名义站姿后，用约 3 秒抬起右前和左后，抬高 7 cm 后保持。测试中再按一次 `0`，两脚先降回支撑参考位，随后抬另一组。其他状态会丢弃 `0`，踏步指令照常执行。
- 每按一次 `W/S`，四足名义支撑点共同前移或后移 3 mm，总偏移限在 ±40 mm。测试参考为低头 3.4°、横滚 0°，高度取自进入时的 FIXEDSTAND 几何。实际机身由支撑腿承重，倾倒到限位附近才由防倒约束兜住。
- 按 `Q` 将关节反馈和目标、足端坐标、IMU 和参考姿态写入本次 colcon 工作区的 `log/suspended_stance/pose_*.json`。从 `ros2_ws` 编译时保存在 `ros2_ws/log` 下，从仓库根目录编译时保存在根目录的 `log` 下。
- 按 `2` 缓慢放腿并退出。吊装期间暂停向 InEKF 提交数据，返回 FIXEDSTAND 后重新初始化。真机落地站稳且里程计就绪后可按 `3`，也可按 `8` 趴下。

## 对角步态与四拍慢走

当前 `policy:=hybrid` 的 `3` 号使用 Windows 第 2725 轮模型，从第 2100 轮接续训练。20–60 N 随机后拉力只用于仿真训练。部署沿用 InEKF 对角步态，右前＋左后与左前＋右后两组交替，周期 0.650 秒，每腿支撑和摆动各 0.325 秒。`4` 号是第 400 轮 InEKF 对照，四拍周期 1.50 秒，支撑 1.175 秒，摆动 0.325 秒。站稳后再选策略，按 `2` 返回固定站姿。

`3` 号以 50 Hz 接收 76 维观测。第 7–9 维是限幅后的三轴运动指令，第 46–71 维是当前步态时钟和提前一拍的足端参考，第 72–74 维是 10 Hz 低通的 InEKF 三轴速度，第 75 维在站立和行走时都固定为目标俯仰 −3.4°（−0.05934119 rad），第 76 维是积分转向指令得到的参考航向与 IMU 当前航向之差。足端参考使用单独经 0.18 秒时间常数低通的指令。

三轴指令归零时，`3` 号让已抬起的对角组落地，随后将策略时钟观测置零并给出名义足位和零足速。内部相位时钟持续运行。已运行第 2100 轮的控制器支持本次模型，更换后重启即可。进入 `3` 号后，首次推理日志的 `obs[74] pitch target` 应显示约 −0.059341196 rad（−3.40°）。

实机与 Gazebo 的 `FIXEDSTAND` 目标都使用水平机身的关节角，足端位置和名义离地高度沿用原站姿。现有第 2725 轮仍按原 v1 契约运行，保留它的名义关节角、低头目标和步态周期。

水平站姿对角策略使用 `sysu219.pure_hybrid_gait76.fixedstand_standard_trot.v2` 契约。用下面的同一条命令导出 v2 到 `3` 号位后，首次推理日志应显示 `obs[74] pitch target 0.000000000 rad`。此时对角步态周期为 0.990 秒，支撑 0.660 秒，摆动 0.330 秒。每次对角交接有 0.165 秒的计划四脚支撑，行走时足端参考、相位和速度指令持续更新。全零指令仍完成在途摆脚后站定。

从部署仓库根目录导出 `3` 号时，`KEY3_CHECKPOINT` 指向 Windows 交付的完整检查点。

```bash
python ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/scripts/export_slow_walk_bundle.py \
  --slot 3 --actor "$KEY3_CHECKPOINT"
```

独立慢走入口仍对应原来的模型契约。

- `policy:=slow_walk` 加载 76 维里程计基线。估计器权重可选，安装后并行输出估计值供对照。
- `policy:=history_slow_walk` 加载配对的 76 维策略和 MLP。第 72、73 维是 MLP 估计的航向系 `vx/vy`，第 74 维是 InEKF 世界系 `vz`，第 75、76 维是目标俯仰和航向误差。

导出这两个独立入口时，以下变量分别指向慢走基线、历史 PPO 和独立估计器检查点。

```bash
python ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/scripts/export_slow_walk_bundle.py \
  --actor "$BASELINE_CHECKPOINT"

python ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/scripts/export_slow_walk_bundle.py \
  --actor "$HISTORY_PPO_CHECKPOINT" --estimator "$ESTIMATOR_CHECKPOINT"
```

若只交付了基线和估计器，可在导出基线时附上 `--estimator "$ESTIMATOR_CHECKPOINT"`，先做旁路记录。导出器校验模型接口、ONNX 数值一致性以及历史策略与估计器的 SHA-256 配对。部署时按本 README 的构建及环境加载命令更新工作区。

更新 Hybrid 的四拍慢走对照槽时，使用基线导出命令并加上 `--slot 4`。

```bash
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=slow_walk
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=history_slow_walk
```

```bash
ros2 launch sysu219_guide_controller robot_hardware.launch.py policy:=slow_walk rviz:=true
ros2 launch sysu219_guide_controller robot_hardware.launch.py policy:=history_slow_walk rviz:=true
```

对照话题 `/sysu219/history_velocity_comparison` 在同一条消息内给出控制时间戳、前向指令、InEKF XY、MLP XY 和实际送入 PPO 的 XY。速度单位为 m/s，前、左为正。可以同时记录关节目标和反馈。

```bash
ros2 bag record -o slow_walk_velocity_compare /sysu219/history_velocity_comparison /joint_cmd_states /joint_states
```

## RViz 水平速度与整周期航向

真机和 Gazebo 的 RViz 在机身上方显示世界系 XY 速度。青色是 InEKF 速度，每 1 cm/s 对应 3 cm 箭长，最长 0.90 m。橙色显示策略实际使用的平面速度，每 1 cm/s 对应 6 cm 箭长，最长 1.20 m。`3` 号的橙色箭头来自 10 Hz 低通的 InEKF，独立 `history_slow_walk` 模式的橙色箭头来自 MLP。

绿色箭头和 `Cycle` 读数显示整周期平移趋势。踏步中，先对 7 个 InEKF 位姿采样做中值，用窗口中间采样的时刻对齐相位。再把相隔一个完整周期的两次平面位置相减并除以周期。对角步态的周期为 0.650 s，上一周期的目标时刻落在两个控制采样点之间时做线性插值。绿色箭头每 1 cm/s 对应 10 cm 箭长，最长 1.20 m。

紫色弧形箭头和 `Cycle yaw` 读数使用同一个整周期窗口。航向先连续展开再做中值，以净转角除以周期时间，单位 deg/s。从上方看，正值为逆时针左转，负值为顺时针右转。弧从世界系 +X 开始，弧长随角速度幅值增大。

两个整周期量先对带符号的 XY 和 yaw 分量做 5 秒时间加权滑动平均，再做时间常数为 1 秒的一阶低通。短时往返会在平均窗口内相抵。机身上方的读数每 100 ms 更新。累计满 5 秒有效整周期数据后显示 `Cycle` 和 `Cycle yaw`，此前显示 `--`。9 号也显示整周期读数，`10 Hz` 一栏显示 `--`。水平速度低于 0.1 cm/s 或整周期航向速度幅值低于 0.1 deg/s 时隐藏对应箭头。切回站姿后，橙色、绿色和紫色箭头及读数随最后一帧过期消失。

## 键盘

另开一个终端，按上面的步骤加载同一工作区，再运行。

```bash
ros2 run keyboard_input keyboard_input
```

每次等姿态切换完成，再按下一次 `2`。从 PASSIVE 开始依次进入全趴、半趴和 FIXEDSTAND。用 `policy:=hybrid` 启动时，在 FIXEDSTAND 站稳后按下表的策略键。踏步中按 `2` 回到固定站姿，等站稳再选下一策略。`1` 进被动阻尼，站稳后按 `8` 先半趴再全趴。

`W/S` 前后，`Z/C` 左右平移，`A/D` 左右转向。键盘同时发送三个轴，例如 `W+Z+A`。各轴独立渐进，单轴长按约 3 秒到上限。`3` 号松键时对应轴的指令直接归零，三轴都归零后完成当前摆动再站稳。同一轴的两个方向同时按住时，该轴的目标为零。空格立即清除键盘运动指令。

`3` 号接收三轴组合，平面速度合量限幅为 0.20 m/s，转向限幅为 ±0.30 rad/s（约 ±17.2°/s）。`4` 号使用 `W` 前行，最大前向指令为 0.25 m/s。`6`、`7` 号最大横移指令为 0.035 m/s，横移时前进和转向指令为零。

## v4 对照策略

| 键 | 版本 | 训练检查点 |
| --- | --- | --- |
| `3` | Windows 随机后拉力续训，InEKF 对角步态，固定目标俯仰 −3.4° | `2026-12-06_16-50-54/model_2725.pt` |
| `4` | Windows 四拍慢走 InEKF 对照，76 维，三轴速度 10 Hz 低通 | `2026-12-02_22-27-19/model_400.pt` |
| `5` | Windows 三轴机身加速度奖励版，74 维速度观测 | `2026-11-28_22-32-46/model_1050.pt` |
| `6` | Windows FIXEDSTAND 关节零点，75 维，含目标俯仰 | `2026-11-29_02-33-59/model_875.pt` |
| `7` | Windows FIXEDSTAND 整周期运动反馈，79 维 | `2026-11-29_14-20-32/model_550.pt` |
| `9` | 真机历史步态基准，加外部前后位置 PD | `2026-11-23_23-22-04/model_750.pt` |

`4` 的第 72–74 维为一阶 10 Hz 低通后的 InEKF 三轴线速度，XY 使用当前机身航向系，Z 使用世界竖直方向。滤波在 50 Hz 策略推理点更新，首个采样值直接初始化。第 75、76 维为目标俯仰 0° 和相对起步航向误差。

`5` 以当前航向对齐 InEKF 的 XY 速度，Z 保持世界竖直方向。策略以 50 Hz 更新一阶 10 Hz 低通，入场首帧直接初始化。观测最后三维为速度。运动键为 `W/S`、`A/D`。三轴机身加速度代价仅用于训练。

`6` 的前 74 维沿用速度版的观测顺序与滤波，关节观测和动作目标均以 FIXEDSTAND 为零点。第 75 维为目标俯仰。入场从 0° 开始，原地和近零指令时以 0.9°/s 过渡到训练范围的最低目标 −2°，两轴速度指令任一超过 3.5 cm/s 或转向指令超过 3°/s 时回到 0°。

`7` 沿用 FIXEDSTAND 关节零点和 10 Hz 线速度，目标俯仰采用 Windows 本次回放设定 0°。第 76 维对应航向误差，第 77–79 维对应整周期 XY 速度偏差和 yaw 角速度偏差。当前排查版在每次 ONNX 推理时将这四维固定为零。RViz 照常显示滤波后的整周期速度。

`3` 至 `7` 和后续新模型直接使用限幅后的运动指令。外层前后位置 PD 仅在表中 `9` 对应的历史模型上启用，按键和检查点须同时匹配。站立过渡完成且指令归零时，PD 锁定滤波后的 InEKF 位置和当时的前向，后退误差给正 `vx` 补偿。`Kd` 直接作用于滤波后的 InEKF 速度。有运动指令时补偿按配置的速率退回零，叠加补偿后的前后速度限在 ±0.30 m/s。

`9` 的 PD 参数见 `sysu219_description/config/pure_hybrid_gait_ppo.yaml` 的 `rl_key9_hold_*`。更新后可用上面的限制编译并行度命令构建，再沿用原启动命令。之后调参并重启即可。

真机和 Gazebo 沿用原来的键盘通道。`3/4/5/6/7/9` 的旧功能映射已取消，启用 `policy:=hybrid` 后专用于选策略，踏步中按这些键保持当前策略和运动指令。每个策略使用安装目录下的 `model/pure_hybrid_gait_key<N>.onnx`，同名 JSON 可核对轮次和校验值。控制器启动时预加载各策略，空位或模型校验失败时对应按键保持固定站姿。更新模型后需重启控制器以加载新文件。

真机的原地采集在收到原有踏步状态后延迟 0.5 秒开始。采集写入 ROS 2 工作区下的 `log/sysu219_hold/`。

## 维护

本工程的构建命令、环境加载或启动参数有变化时，同步更新本 README。
