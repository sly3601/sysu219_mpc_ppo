# SYSU219 大载重四足机器人 · 纯 PPO 行走 V1

**2026-12-12 真机基线 · 按键 `3` · 第 1700 轮 · 全关节 Kp 260、Kd 4.6**

42.5 kg 样机支持前进、后退、横移、转向和组合指令。前进落脚轻，仍有约 5 Hz 的轻微上下振动。这个频率来自真机目测，成因尚未确定。

[ROS 2 部署仓](https://github.com/sly3601/sysu219_mpc_ppo) · [Isaac Lab 训练仓](https://github.com/sly3601/sysu219_mpc_ppo_training) · [34 项奖励](#rewards) · [试错记录](#trials)

## 使用

ROS 2 Humble。通常在部署仓的 `ros2_ws/` 编译。若一直在仓库根目录编译，就在根目录加载环境。

<details>
<summary>首次安装或更新后编译，普通并行与限制并行二选一</summary>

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

</details>

Gazebo 和真机二选一。每个终端先在编译目录加载环境。

```bash
source install/setup.bash
```

| 用途 | 命令 |
|---|---|
| Gazebo | `ros2 launch sysu219_guide_controller gazebo.launch.py` |
| 真机 | `ros2 launch sysu219_guide_controller robot_hardware.launch.py` |
| 另开终端控制键盘 | `ros2 run keyboard_input keyboard_input` |

- **起步**　每次等动作完成再按 `2`，依次全趴、半趴、固定站立。站稳后按 `3`。
- **行走**　`W/S` 前后，`Z/C` 左右，`A/D` 左右转，可组合。平移合速度上限 0.15 m/s，转向上限 0.30 rad/s。
- **收步**　空格清零，完成当前摆步后站定。`2` 返回固定站立，才能切换策略。`8` 半趴后全趴，`1` 被动阻尼。

### 真机数据自动采集与回传

普通真机启动时会自动运行独立的采集进程。采集器只订阅已有话题，沿用原启动命令和按键。Gazebo 和单点防倒测试不启动这项采集。

1. 第一次进入固定站姿后，启动终端出现 `[REAL_TRIAL] 已进入固定站姿，开始采集` 和目录才表示开录。若未出现，先确认真机工作区已按上面的更新流程安装当前版本。旧控制器可能没有 `/sysu219/real_trial_state` 话题。
2. 照常使用 `3` 号。返回固定站姿后仍会记录，正常结束真机程序时会封存最后一段。等终端打印 `[REAL_TRIAL] 采集保存完毕`。
3. 在 VS Code 源代码管理中提交并推送最新的 `trial_data/z_motion/日期_时间/`。该目录位于部署仓根目录，包含模型清单和字段说明 `session.json` 及每约 10 秒分段的 `samples_*.jsonl.gz`。Git 忽略未写完的 `.part`。采集器只保存到本地仓库，不自动推送。

记录包括时间戳、状态和策略编号、键盘请求、推理时的速度指令、IMU、关节目标位置和反馈、里程计估计，以及已发布的姿态补偿诊断。

<details>
<summary>其他按键、实时评分、诊断与单点防倒限位测试</summary>

| 键 | 保留的对照策略 | 训练日期 / 轮次 |
|---|---|---|
| `4` | InEKF 四拍慢走 | 12-02 / 400 |
| `5` | 加速度奖励 | 11-28 / 1050 |
| `6` | 固定站姿关节零点与目标俯仰 | 11-29 / 875 |
| `7` | 整周期反馈对照，第 76–79 维已置零 | 11-29 / 550 |
| `9` | 旧对角步态，另加前后位置与速度 PD | 11-23 / 750 |

- RViz 显示 InEKF 原始、10 Hz 低通及整周期速度。CPU 小窗的四脚 Fz 由电机力矩估算，摆腿惯性会影响读数。
- 手动调参窗控制三轴姿态的六个增益。行走时每 0.15 s 评估过去 0.8 s 的颠簸与摇晃，绿 ≥80，黄 60–79，红 <60。默认值见控制器包的 `launch/attitude_trim_tuning.yaml`。
- 原有短记录仍在编译目录 `log/sysu219_hold/`，连续采集写入部署仓 `trial_data/z_motion/`。
- 硬件串口 `/dev/sysu219/ttyACM0…4` 依次接右后、右前、左前、左后和 IMU。离线辨识的阻尼、库仑摩擦和转子惯量见 `const.xacro`。Gazebo 质心诊断比较机身原点轨迹，整机质心另按连杆质量计算。

单点测试单独启动。Gazebo 限制横滚和俯仰各 ±8°。真机先固定防倒绳，留出让支撑腿正常承重的松量。

| 场景 | 命令 |
|---|---|
| Gazebo | `ros2 launch sysu219_guide_controller gazebo_stance_test.launch.py` |
| 真机 | `ros2 launch sysu219_guide_controller robot_hardware_stance_test.launch.py` |

固定站稳后按 `0` 抬对角腿，再按换组。`W/S` 每次微调 3 mm，`Q` 保存到 `log/suspended_stance/`，`2` 放腿退出。

</details>

## V1 用了什么

| 环节 | 第 1700 轮 |
|---|---|
| 步态 | 左前与右后同相，右前与左后同相。周期 0.99 s，支撑 0.66 s，摆动 0.33 s。摆线参考高 7 cm，横滚、俯仰目标 0° |
| 观测 | 76 维单帧。机身角速度、重力方向、指令、关节角与角速度、上次动作、步态参考、10 Hz 低通后的 InEKF 三轴速度、目标俯仰、航向误差。无绝对位置、原始加速度或历史堆叠 |
| 控制 | PPO 每 20 ms 输出 12 个关节位置目标，主控每 4 ms 更新 MIT 指令和三轴姿态 PD 微调。无在线 MPC/WBC，无 9 号速度补偿，无承重腿额外 Kp |
| 增益 | 训练 Kd 范围 4.0–7.2。`FlatPpoTracker.cpp` 识别到 1700 的模型指纹后，用 4.6 覆盖清单里的 3.8。MIT 编码上限 5.0，训练上界不能直接下发 |
| 扰动 | 躯干质心 X ±5 cm、Y/Z ±3 cm，关节零偏 ±0.03 rad，动作和观测延迟各 0–4 ms，电机响应 4–12 ms。另有质量、惯量、摩擦、软硬地面与横坡变化 |
| 训练 | 4096 环境从零训练，种子 42。每环境采样 24 步，策略与价值网络各三层，每层 128 单元。纯后退、纯横移覆盖到 0.25 m/s |

<details>
<summary>复现训练、8 环境回放、单狗窗口和曲线</summary>

Ubuntu 和 Windows 共用训练仓根目录入口，在现有 `isaaclab` 环境的独立前台终端运行。版本为 Python 3.11、Isaac Sim 5.1、Isaac Lab 2.3.2、PyTorch 2.7.0 cu128、RSL-RL 5.4.1。

**按 V1 参数从零训练**，上限 10000 轮。只运行 `python shared/train_key9.py` 会使用旧 9 号配方。

```bash
python shared/train_key9.py --fixed-trajectory-kd shared/2026-12-12_12-50-49 --num_envs 4096 --max_iterations 10000
```

**回放已验收的 1700**。以下命令在 Ubuntu 的训练仓根目录运行。

```bash
python ubuntu/training/IsaacLab/scripts/reinforcement_learning/rsl_rl/play.py --task Isaac-PurePPO-Gait-SYSU219-v4 --checkpoint "$PWD/shared/2026-12-12_12-50-49/model_1700.pt" --num_envs 8 --no-export --real-time --experience isaaclab.python.kit
```

`python shared/watch_key9.py` 打开单狗窗口，跟随本机最新完整检查点，可能显示后续试验。

[TensorBoard](http://127.0.0.1:6006/) 已运行时直接打开。要单看原始 V1 曲线，可在保存了原始日志的 Ubuntu 机器上用下面的命令启动。

```bash
tensorboard --logdir ubuntu/training/logs/rsl_rl/sysu219_pure_ppo_hybrid_gait/2026-12-12_12-50-49_fixed_trajectory_kd40_72
```

训练仓 `shared/2026-12-12_12-50-49/` 保存 `model_1700.pt` 与整套 `params/`。部署仓控制器包 `model/pure_hybrid_gait_key3.json` 记录来源。检查点 SHA-256 前缀 `7959966196d2`，ONNX 前缀 `ac75b6aa1cbb`。

</details>

<a id="rewards"></a>

## 34 项生效奖励

以 1700 的 `params/playback_inputs.json` 为准。表中名称对应 TensorBoard 的 `Episode_Reward/名称`。**同一项通常越高越好，负分越接近 0 越好。** 曲线已乘权重和 0.02 s 步长，回合累计后除以 20 s。各项单位和算法不同，权重大小不能直接比较贡献。

| 类别 | 曲线名称 | 权重 | 评什么 |
|---|---|---:|---|
| 机身 | `steady_trot` | +1 | 机身、足位、接触按 8∶2∶1 计分，接触时机错误也会拉低机身分 |
|  | `level_attitude` | -3 | 横滚和俯仰偏差，尺度 2° |
|  | `level_angular_rate` | -0.5 | 横滚和俯仰角速度，尺度 15°/s |
|  | `nominal_body_height` | -1 | 偏离名义离地高度 43.74 cm，尺度 18 mm |
|  | `lin_vel_z_l2` | -1 | 机体系竖直速度平方 |
|  | `base_acceleration` | -0.3 | 世界系竖直加速度除以重力加速度后的均方 |
|  | `rear_support` | -2 | 后髋下沉超过 15 mm，支撑中段承重不足加罚 |
| 跟踪 | `track_lin_vel_xy_exp` | +1.5 | 航向系平面速度，平移用 Huber 误差，零平移用指数评分 |
|  | `track_ang_vel_z_exp` | +1.5 | 绕世界竖轴的转速跟踪 |
|  | `planar_tracking_smoothness` | -0.15 | 运动中速度误差突变，切换指令时减弱 |
| 摆腿与落脚 | `swing_tracking` | +8 | 摆线位置、速度和中段加速度。中段 XY 权重降至 35%，碰地不给分 |
|  | `swing_clearance` | -1 | 摆动中段比当前相位目标低超过 15 mm |
|  | `swing_scrape` | -1.25 | 摆动中段擦地时长 |
|  | `swing_foothold_region` | -0.5 | 摆动中偏离动态 XY 目标超过 25 mm |
|  | `touchdown_xy` | -0.7 | 实际落点偏离本步目标，超过 25 mm 加罚，漏踩另扣 |
|  | `soft_touchdown` | +0.5 | 着地前下落和水平速度越小越好，过早、过晚或漏踩扣分 |
|  | `low_speed_touchdown_body_rate` | -2 | 触地前 40 ms 至后 80 ms 横滚、俯仰角速度峰值。等效速度 ≤3 cm/s 全罚，≥10 cm/s 退出 |
|  | `feet_slide` | -0.5 | 着地脚水平滑速 |
| 换撑 | `phase_swing_recontact` | -0.7 | 摆动期重复点地 |
|  | `phase_stance_no_contact` | -0.75 | 支撑中段未触地占比 |
|  | `phase_swing_air_time` | +0.15 | 连续腾空时长，中途没点地且落稳才给分 |
|  | `phase_contact_shaping` | -0.25 | 摆动脚带力、支撑脚滑移 |
|  | `pre_swing_unload` | -0.6 | 接管的对角腿承重向 85% 过渡，抑制过冲和俯仰力矩突变 |
|  | `support_midpoint_posture` | -0.2 | 整机质心投影距对角支撑线超过 15 mm。四脚着地时，抬脚前 80 ms 逐渐计入 |
| 停步 | `standing_joint_posture` | -0.25 | 站姿偏差和关节速度，横坡改按脚位与离地间隙评姿态 |
|  | `standing_support` | -0.6 | 计划支撑脚法向力不足 15 N |
|  | `standing_planar_speed` | -0.75 | 停步后仍有平面速度 |
|  | `settled_standing_posture` | -0.5 | 零指令且四脚稳定承重后，取站姿偏差最大的腿 |
| 关节 | `hip_zero_deviation` | -1 | 髋侧摆偏离零位，横移和转向时减弱 |
|  | `dof_torques_l2` | -2e-05 | 关节力矩平方和 |
|  | `dof_acc_l2` | -5e-07 | 关节加速度平方和 |
|  | `action_rate_l2` | -0.03 | 相邻两次策略动作之差的平方和 |
|  | `drive_transient` | -0.75 | 每 2 ms 实际施加的力矩变化 |
|  | `undesired_contacts` | -1 | 髋、大腿、小腿、转子等非足部接触超过 1 N |

四条腿用相同规则。支撑力、地面高度和整机质心等仿真真值用于评分，真机策略无需足底力传感器。

<details>
<summary>快照中另外 16 项未生效</summary>

权重为 0 的有 `dof_pos_limits`、`zero_yaw_rate`、`phase_liftoff_timing`、`stand_still_hip_deviation`。无转向指令时，`steady_trot` 仍考核航向。

未配置的有 `ang_vel_xy_l2`、`feet_air_time`、`flat_orientation_l2`、`hold_planar`、`standing_cycle_ripple`、`hold_cycle_drift`、`late_swing_xy`、`apex_swing_xy`、`body_sway`、`swing_feature_height`、`swing_lateral`、`hold_cycle_position`。

</details>

<a id="trials"></a>

## 试错记录

**为什么保留 1700？** 真机走得稳，落脚轻。也有仿真高分模型在真机上失稳。下面按问题归纳，比较时固定地面、实际速度和起停顺序，再看漂移、摇晃、点地和落脚冲击。下表轮次属于各自的训练。

| 问题 | 尝试与结果 | V1 取舍 |
|---|---|---|
| 步态从哪来 | 沿用原 MPC/WBC 的对角相位与世界系摆线，试过 7 段离线参考。早期纯 PPO 能走，但抬头、后退 | 保留相位和摆足参考，显式约束水平姿态 |
| 漂移与晃动 | 无里程计版曾后坐。旧 9 号的 74 维观测含相对位置，750 轮走得顺却持续后退。补全位置和速度后漂移减轻，机身更晃 | 只给滤波后的三轴线速度，单独约束姿态 |
| 左移、刹停 | 位置纠偏放大 5 倍、去掉 Y 位置、Y 速度分别放大 3 倍和 5 倍都没稳定解决左移。早期缺少横移训练，右移键很难纠偏 | 直接训练双向横移，零指令收步站立 |
| 后退、摆头 | 18 N 随机后拉曾减轻后退。30 N 与强偏航角速度惩罚同试时出现前腿外八 | 不加持续后拉或侧拉，保留转速跟踪和航向误差 |
| 落点歪、重复点地 | 固定落点和运动冲突。只考抬高也可能中途擦地或二次触地 | 从站姿推算本步落点，逐脚检查触地和持续承重 |
| 横移颠簸 | 3450 关闭承重腿额外 15% Kp 后，真机反馈横移颠簸减轻约七成。续训到 3525 保住效果 | 全腿同增益，保留姿态微调 |
| 换脚起伏 | 增加四脚 Fz 合力突变惩罚后，真机各方向上下起伏加剧 | 去掉合力平滑，保留承重交接与机身竖速、加速度 |
| 左前抬腿点头 | 仿真躯干质心前移 24 mm、左移 18 mm，卸载点头从 0.29° 增至 0.89°，镜像后换边。提前计分后真机改善有限 | 前后距离改为对角线垂距，容差从 25 降到 15 mm。偏置试验不能代替真机标定 |
| 六帧历史 | 4400 用 346 维观测，仿真高分，真机两次切入即剧抖。初始化修正未消除问题 | 弃用该模型，回到单帧。加速度敏感是线索，根因未证实 |
| 落脚声与右移 | 3600 全关节 Kd 3.8→4.0 后前进接近无声。扩速并叠加高速落地姿态惩罚后右移改善，前进又跺脚 | 保留扩速，撤额外惩罚。1700 实机 4.6 与 4.0 体感接近 |
| 自由摆腿 | 放宽中段追踪收益小。只管峰值区间和防拖地时，抬高不稳定 | 自由摆腿留在训练分支 `experiment/free-swing`。V1 恢复 7 cm 摆线，从零训练 |

<details>
<summary>早期对照与排查经验</summary>

- **动作平滑**　[早期 45 维对照](https://github.com/sunjy1029/sysu219-rl/tree/30f0ae822c95729504103c4f7488c778d5a5a1bd)比较了动作变化惩罚 −0.02、−0.03 和延迟放宽至 8 ms。复位扰动和驱动器死区是两件事。旧 `references_bootstrap/` 的 7 条 CSV 只用于早期参考实验。
- **9 号复现**　原模型从零训练。近 25 轮均分最高的是 825，实机选了 750。Windows 同配方重跑也有差异。部署后加了位置 P 项、速度 D 项，滤波太重时会反复前后追赶。
- **传感器**　修正 IMU 安装位置后多余摆动减轻。对比过整周期位移、秒级滤波、屏蔽宏观速度、历史 MLP 估速及 InEKF 直供。周期平均适合看漂移，过度滤波会拖慢反馈。
- **慢走与转向**　试过单腿四拍、Walk These Ways 全向、低摩擦、7 cm 高抬腿及缓停。部分版本接近满速能走，极低速摆腿仍剧烈。回到带四脚交接的对角步态，每次共同支撑 165 ms。
- **偏心与起步**　试过低头 3.4°、足点前移和质心修正，后退未稳定消失。2100 仿真中，起步时钟能诱发首步后扫。加负荷时策略读对速度仍可能推不动。旧静态质心辨识未通过质量检查。
- **仿真迁移**　陆续加入硬地与三档软垫、响应延迟、微横坡和固定零偏。坡面高度用于训练评分。停步试过补脚和缓收，V1 完成本次摆步后收回。
- **外环**　自动整定不适合短场地反复换向，改为手动调参和即时评分。关节 Kd 与机身角速度阻尼分别作用于关节和机身，数值不能混用。

旧版原始记录保留在 Git 历史中，可查[训练排查数据](https://github.com/sly3601/sysu219_mpc_ppo_training/blob/4d78fc38d9050f11631a09801e29c5664e61bb55/shared/调试经验.md)、[质心辨识流程](https://github.com/sly3601/sysu219_mpc_ppo/blob/ef9cffe6599d5d9c6e7903b16cf3772347e6b030/ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/src/COM_identification/README.md)和[动力学参数说明](https://github.com/sly3601/sysu219_mpc_ppo/blob/ef9cffe6599d5d9c6e7903b16cf3772347e6b030/ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/docs/IdentifiedDynamics.md)。

</details>

### 最后一项对照 · 约 5 Hz 细振

全关节 Kd 4.6，取相同 76 组仿真工况的平均值。两项都越小越好。

| 检查点 | 3.5–6.5 Hz 竖直速度有效值 | 机身高度波动（95 分位减 5 分位） |
|---|---:|---:|
| **V1 · 1700** | **1.453 cm/s** | **7.01 mm** |
| 原配方 1900 | 1.692 cm/s | 7.27 mm |
| 从 1700 加高通续训至 1900 | 1.558 cm/s | 7.81 mm |

`vertical_speed_highpass` 是单独试验的 3 Hz 高通惩罚，权重 −0.25。它比同轮原配方减小了该频段的振动，但两项波动均大于 1700。试验停在 1975，按各检查点前 25 轮（含当轮）平均奖励归档 1850 到 `shared/2026-12-12_18-45-18/`，未部署。

**仍待验证**　1425 平地回放中，1216 对落脚的时差中位数为 11 ms，95 分位为 35 ms。右移提速时落地时差增大，细振却减小。V1 约束步态相位，未额外惩罚两脚落地时差。
