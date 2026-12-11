# SYSU219 纯 PPO 真机与 Gazebo

## 启动

在当初执行 `colcon build` 的目录，每个终端只加载这一句。

```bash
source install/setup.bash
```

| 用途 | 命令 |
| --- | --- |
| Gazebo | `ros2 launch sysu219_guide_controller gazebo.launch.py` |
| 真机 | `ros2 launch sysu219_guide_controller robot_hardware.launch.py` |
| 键盘（另开终端） | `ros2 run keyboard_input keyboard_input` |

Gazebo 和真机都默认加载 Hybrid 策略并打开 RViz。Gazebo 优先使用显卡，启动日志会显示实际渲染器。

右上角的 CPU 小窗显示四脚的世界竖直力 Fz（N），向上为正，负值显示为蓝色。趴下、站立和走动时都能看。估算使用电机反馈力矩，走动时会受腿部惯性影响。

当前 3 号每 20 ms 用 76 维单帧观测输出关节位置目标，底层使用 250 Hz MIT 关节 PD，12 个关节的标称 `Kd=4.0`。机身姿态外环读[姿态微调调参表](ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/launch/attitude_trim_tuning.yaml)。有图形桌面时，控制器启动后自动打开平稳性评分与手动调参窗口。

给速度指令就显示实时评分，使用最近 0.8 秒的 IMU 数据，每 0.15 秒刷新。换速或换方向时继续评分，松键后保留最后一分。上下颠簸和机身摇晃越小，分数越高。80 分起为绿色，60–79 分为黄色，低于 60 分为红色。

当前 3 号在 Gazebo 和真机都关闭了承重腿的额外 +15% 关节 Kp。`loaded_stance_kp_enabled` 用于旧版 3 号的真机对照。稳定左移和右移时，采集器分别保存一段约 2 秒的 `lateral_kp_*.csv` 到终端提示的工作区 `log/sysu219_hold/`。

### 单点防倒限位测试

| 场景 | 专用启动命令 |
| --- | --- |
| Gazebo | `ros2 launch sysu219_guide_controller gazebo_stance_test.launch.py` |
| 真机 | `ros2 launch sysu219_guide_controller robot_hardware_stance_test.launch.py` |

Gazebo 的单点限位只限制俯仰、横滚，两轴各允许 ±8°。真机测试前固定好防倒绳，保留松量，让支撑腿正常踩地承重。进入 FIXEDSTAND 并站稳后，按 `0` 抬起一组对角腿，再按 `0` 换组。`W/S` 每次微调 3 mm，`Q` 写入编译目录下的 `log/suspended_stance/`，`2` 放腿并退出。

## 键盘与策略

- `2` 从被动状态依次进入全趴、半趴、固定站姿。每次等动作完成。踏步时按 `2` 返回固定站姿。
- 固定站姿稳定后，按 `3/4/5/6/7/9` 选择策略。`1` 被动阻尼，`8` 半趴后全趴。
- `W/S` 前后，`Z/C` 横移，`A/D` 转向，空格清零。`3` 号支持组合键，平移合量最大 0.20 m/s，转向最大 ±0.30 rad/s。

| 键 | 策略 | 检查点 |
| --- | --- | --- |
| `3` | 单帧 InEKF 水平对角步态，提前支撑线奖励，目标俯仰 0°，支撑 0.66 s，摆动 0.33 s | `2026-12-12_00-46-35_resume_support_diagonal_line_model_3600/model_3725.pt` |
| `4` | InEKF 四拍慢走对照 | `2026-12-02_22-27-19/model_400.pt` |
| `5` | 加速度奖励版 | `2026-11-28_22-32-46/model_1050.pt` |
| `6` | FIXEDSTAND 关节零点与目标俯仰 | `2026-11-29_02-33-59/model_875.pt` |
| `7` | 整周期运动反馈版 | `2026-11-29_14-20-32/model_550.pt` |
| `9` | 历史步态与前后位置 PD | `2026-11-23_23-22-04/model_750.pt` |

同步源码和模型后，先用下方的全局编译命令更新工作区，再按原流程启动。按 `3` 时可在终端确认 `period 0.990 s` 和 `obs[74] pitch target 0.000000000 rad`。原有原地采集仍写入工作区的 `log/sysu219_hold/`。

## 真机上下波动自动采集

1. 同步源码，按下方原命令编译一次。照常启动真机和键盘。
2. 按原流程用 `2` 进入固定站姿。终端出现 `[REAL_TRIAL]` 和目录后就已开录。站稳几秒，再按 `3`，零指令停几秒，然后分别录慢速前进和后退。场地够的话，再录左移和右移。每段几秒即可，换向前先停稳。
3. 测完回到固定站姿，按平时的流程结束真机程序。在启动终端 `Ctrl+C` 后，采集器会关闭最后一段并打印保存路径。
4. 在 VS Code 的源代码管理里提交并推送仓库根目录下最新的 `trial_data/z_motion/日期_时间/`。把目录里的 `session.json` 和 `samples_*.jsonl.gz` 一起提交。若另拍了慢放，附上视频并标一下哪段最明显。

从仓库根目录或 `ros2_ws` 编译都写到同一个 Git 根目录下。采集在第一次实际进入固定站姿时开始，持续到程序退出，每约 10 秒保存一个压缩分段。文件同步记录状态切换、按键消息接收时间、键盘速度请求、每次推理实际收到的 `vx/vy/wz`、IMU、关节目标与反馈、里程计和可用的姿态外环诊断。已保存的压缩分段可提交，测试进行中的 `.part` 文件会被 Git 忽略。

## 全局编译

在工作区的编译目录，从下面两种命令中选一种。首次编译使用已有 ROS 2 Humble 环境。

### 普通并行

```bash
colcon build \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 限制并行度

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
