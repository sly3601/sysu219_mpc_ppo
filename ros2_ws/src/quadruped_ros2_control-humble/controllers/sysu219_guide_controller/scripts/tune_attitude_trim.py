#!/usr/bin/env python3
"""Manually edit body-attitude gains or compare vibration with bounded gain trials."""

from dataclasses import dataclass, field
import math
import signal
from statistics import mean, pstdev
import sys
import time
import tkinter as tk
from tkinter import ttk

from control_input_msgs.msg import Inputs
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage


SERVICE_PREFIX = "/sysu219_guide_controller/attitude_trim"
AXES = (("roll", "横滚 Roll"), ("pitch", "俯仰 Pitch"), ("yaw", "偏航 Yaw"))
PARAMETERS = tuple(f"attitude_trim.{gain}_{axis}" for axis, _ in AXES for gain in ("kp", "kd"))
# 同窗口的 P/D 交错顺序。数值与 3 号的训练基准及服务增益上限对应。
TRAINING_GAINS = (12.0, 18.5, 58.0, 46.5, 5.0, 13.5)
MAX_GAIN_SCALE = 1.5
WINDOW_S = 3 * 0.990
SETTLE_S = 0.4
COMMAND_TIMEOUT_S = 0.25
FRESH_S = 0.6
STABLE_COMMAND_S = 0.45
COMMAND_TOLERANCE = 0.035
MIN_IMPROVEMENT = 0.05
MAX_TRIAL_TILT_DEG = 12.0
MOTION_KEYS = (("S", "W"), ("C", "Z"), ("A", "D"))
TRIM_FIELDS = (0, 5, *range(17, 29), 45, 46, 47)


def trial_presets(gains):
    """Try two nearby strengths; respect axes that were deliberately left at zero."""
    if any(gains):
        maximum = min(MAX_GAIN_SCALE * nominal / current for current, nominal in zip(gains, TRAINING_GAINS)
                      if current > 0.0)
        factors = dict.fromkeys((min(0.7, maximum), min(1.3, maximum)))
        return [(f"原增益 ×{factor:.2f}", tuple(x * factor for x in gains))
                for factor in factors if abs(factor - 1.0) > 0.02]
    return [(f"训练基准 ×{factor:.2f}", tuple(x * factor for x in TRAINING_GAINS))
            for factor in (0.25, 0.5)]


def motion_axes(message):
    axes = (message.ly, message.lx, message.rx)
    if (message.command & ~7) == 0x100:
        axes = tuple(value if message.command & (1 << axis) else 0.0 for axis, value in enumerate(axes))
    return axes if all(map(math.isfinite, axes)) else (0.0, 0.0, 0.0)


def same_command(first, second):
    return all(abs(a - b) <= COMMAND_TOLERANCE for a, b in zip(first, second))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def world_vertical_acceleration(message):
    if message.orientation_covariance[0] < 0.0 or message.linear_acceleration_covariance[0] < 0.0:
        return None
    q, acceleration = message.orientation, message.linear_acceleration
    norm = math.hypot(q.w, q.x, q.y, q.z)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    w, x, y, z = (value / norm for value in (q.w, q.x, q.y, q.z))
    az = (2.0 * (x * z - w * y) * acceleration.x + 2.0 * (y * z + w * x) * acceleration.y
          + (1.0 - 2.0 * (x * x + y * y)) * acceleration.z) - 9.81
    return az if math.isfinite(az) else None


@dataclass
class VibrationSample:
    stamp: float
    az: float
    omega: tuple
    tilt_deg: float
    yaw: float
    heading_error_deg: float
    xy: tuple
    odom_heading: float
    output_valid: bool
    requested_nm: float
    delivered_fraction: float


@dataclass
class TrialResult:
    vertical: float
    angular: float
    tilt_deg: float
    heading_error_deg: float
    speed: float
    output_fraction: float
    delivery: float

    def improvement(self, baseline):
        vertical = (baseline.vertical - self.vertical) / max(baseline.vertical, 0.10)
        angular = (baseline.angular - self.angular) / max(baseline.angular, 2.0)
        return 0.5 * (vertical + angular)

    def rejection(self, baseline, turning):
        if self.output_fraction < 0.45 or self.delivery < 0.20:
            return "补偿力矩分配不足"
        if self.speed < baseline.speed - max(0.04 if turning else 0.025, 0.2 * baseline.speed):
            return "实际走速下降"
        if self.tilt_deg > baseline.tilt_deg + max(0.6, 0.15 * baseline.tilt_deg):
            return "机身倾角增大"
        if self.heading_error_deg > baseline.heading_error_deg + max(0.8, 0.15 * baseline.heading_error_deg):
            return "航向误差增大"
        if self.vertical > baseline.vertical + max(0.04, 0.08 * baseline.vertical):
            return "上下颠簸增大"
        if self.angular > baseline.angular + max(0.6, 0.08 * baseline.angular):
            return "机身摇晃增大"
        if self.improvement(baseline) < MIN_IMPROVEMENT:
            return "减振幅度不足"
        return ""


def summarize(samples, command):
    vertical = pstdev(sample.az for sample in samples)
    roll, pitch, yaw = zip(*(sample.omega for sample in samples))
    angular = math.degrees(math.hypot(pstdev(roll), pstdev(pitch), 0.5 * pstdev(yaw)))
    percentile_index = math.ceil(0.95 * len(samples)) - 1
    tilt = sorted(sample.tilt_deg for sample in samples)[percentile_index]
    heading_error = sorted(sample.heading_error_deg for sample in samples)[percentile_index]
    first, last = samples[0], samples[-1]
    axis = max(range(3), key=lambda index: abs(command[index]))
    direction = math.copysign(1.0, command[axis])
    if axis == 2:
        speed = -direction * math.remainder(last.yaw - first.yaw, 2.0 * math.pi) / (last.stamp - first.stamp)
    else:
        dx, dy = (b - a for a, b in zip(first.xy, last.xy))
        heading = first.odom_heading + axis * math.pi / 2
        speed = direction * (dx * math.cos(heading) + dy * math.sin(heading)) / (last.stamp - first.stamp)
    requested = [s for s in samples if s.requested_nm >= 0.5]
    delivery = mean(s.delivered_fraction for s in requested) if len(requested) >= 6 else 0.0
    return TrialResult(vertical, angular, tilt, heading_error, speed, mean(s.output_valid for s in samples), delivery)


@dataclass
class AutoTune:
    original: tuple = ()
    stage: str = "read"
    deadline: float = 0.0
    last_synced: float = 0.0
    command: tuple = ()
    stable_at: float = 0.0
    preview_command: tuple = ()
    stage_stamp: float = 0.0
    last_stamp: float = -math.inf
    samples: list = field(default_factory=list)
    baseline: TrialResult | None = None
    candidates: list = field(default_factory=list)
    current: tuple | None = None
    best: tuple | None = None
    best_score: float = -math.inf
    verification: bool = False
    changed: bool = False
    stop_reason: str = ""
    rollback_deadline: float = 0.0


class AttitudeTrimWindow:
    def __init__(self, root, node, executor):
        self.root = root
        self.node = node
        self.executor = executor
        self.get_client = node.create_client(GetParameters, f"{SERVICE_PREFIX}/get_gains")
        self.set_client = node.create_client(SetParametersAtomically, f"{SERVICE_PREFIX}/set_gains")
        self.pending = None
        self.retry_at = 0.0
        self.loaded = False
        self.visible = False
        self.closing = self.closed = self.close_requested = False
        self.startup_deadline = time.monotonic() + 20.0
        self.auto = None
        self.undo_gains = None
        self.subscriptions = []
        self.trim = self.imu = self.pose = self.motion = None

        root.title("机身姿态在线调参")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)
        panel = ttk.Frame(root, padding=12)
        panel.grid(sticky="nsew")

        auto_panel = ttk.LabelFrame(panel, text="自动减振", padding=9)
        auto_panel.grid(sticky="ew", pady=(0, 8))
        ttk.Label(auto_panel, text="进入 3 号 → 点开始 → 切回键盘窗口，按住同一个方向键。",
                  wraplength=365).grid(columnspan=2, sticky="w")
        self.auto_status = tk.StringVar(root, value="约 15–18 秒，完成会提示松键。中途松键即恢复原增益。")
        ttk.Label(auto_panel, textvariable=self.auto_status, wraplength=365).grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(5, 4))
        self.auto_result = tk.StringVar(root)
        ttk.Label(auto_panel, textvariable=self.auto_result, wraplength=365).grid(
            row=2, column=0, columnspan=2, sticky="w")
        self.progress = ttk.Progressbar(auto_panel, maximum=100.0)
        self.progress.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(2, 0))
        self.start_button = ttk.Button(auto_panel, text="开始自整定", command=self.start_auto)
        self.start_button.grid(row=4, column=0, sticky="ew", padx=(0, 4), pady=(5, 0))
        self.stop_button = ttk.Button(auto_panel, text="停止并恢复", command=self.stop_or_undo)
        self.stop_button.grid(row=4, column=1, sticky="ew", pady=(5, 0))
        for column in (0, 1):
            auto_panel.columnconfigure(column, weight=1)

        manual = ttk.LabelFrame(panel, text="手动调参", padding=9)
        manual.grid(sticky="ew")
        ttk.Label(manual, text="姿态轴").grid(row=0, column=0, sticky="w")
        ttk.Label(manual, text="P 回正\nN·m/rad", justify="center").grid(row=0, column=1)
        ttk.Label(manual, text="D 阻尼\nN·m·s/rad", justify="center").grid(row=0, column=2)
        self.values = [tk.StringVar(root) for _ in PARAMETERS]
        self.entries = []
        for row, (_, label) in enumerate(AXES, start=1):
            ttk.Label(manual, text=label).grid(row=row, column=0, sticky="w", padx=(0, 12), pady=2)
            for column in (1, 2):
                entry = ttk.Entry(manual, width=9, textvariable=self.values[2 * (row - 1) + column - 1])
                entry.grid(row=row, column=column, padx=(3, 0), pady=2)
                self.entries.append(entry)
        self.status = tk.StringVar(root, value="正在等控制器连接")
        ttk.Label(manual, textvariable=self.status, wraplength=365).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(5, 3))
        self.apply_button = ttk.Button(manual, text="应用  Enter", command=self.apply)
        self.apply_button.grid(row=5, column=0, columnspan=3, sticky="ew")
        root.bind("<Return>", self.apply)
        self.refresh_buttons()
        root.after(0, self.poll)

    def refresh_buttons(self):
        editable = self.loaded and self.pending is None and self.auto is None and not self.closing
        state = "!disabled" if editable else "disabled"
        for entry in self.entries:
            entry.state([state])
        self.apply_button.state([state])
        self.start_button.state([state])
        undo = editable and self.undo_gains is not None
        self.stop_button.configure(text="恢复试调前" if undo else "停止并恢复")
        stopping = self.auto is not None and self.auto.stage != "restore" and not self.closing
        self.stop_button.state(["!disabled" if undo or stopping else "disabled"])

    def set_displayed_gains(self, gains):
        for variable, value in zip(self.values, gains):
            variable.set(f"{value:.8g}")

    def apply(self, _event=None):
        if not self.loaded or self.pending is not None or self.auto is not None or self.closing:
            return
        gains = []
        for variable, entry in zip(self.values, self.entries):
            try:
                value = float(variable.get())
            except ValueError:
                value = math.nan
            if not math.isfinite(value) or value < 0.0:
                self.status.set("请输入大于或等于 0 的有限数值")
                entry.focus_set()
                entry.selection_range(0, "end")
                return
            gains.append(value)
        self.status.set("正在应用六项增益")
        self.write_gains("manual", tuple(gains))

    def request(self, purpose, client, request, gains=()):
        try:
            if not client.service_is_ready():
                raise RuntimeError("控制器未连接")
            self.pending = (purpose, client, client.call_async(request), time.monotonic() + 2.0, gains)
        except Exception as error:
            self.request_failed(purpose, str(error))
        self.refresh_buttons()

    def read_gains(self, purpose):
        self.request(purpose, self.get_client, GetParameters.Request(names=list(PARAMETERS)))

    def write_gains(self, purpose, gains):
        parameters = [Parameter(name, value=value).to_parameter_msg() for name, value in zip(PARAMETERS, gains)]
        self.request(purpose, self.set_client, SetParametersAtomically.Request(parameters=parameters), gains)

    @staticmethod
    def response_gains(response):
        values = []
        for parameter in response.values:
            if parameter.type == ParameterType.PARAMETER_DOUBLE:
                values.append(parameter.double_value)
            elif parameter.type == ParameterType.PARAMETER_INTEGER:
                values.append(float(parameter.integer_value))
        if len(values) != len(PARAMETERS) or len(response.values) != len(values) or not all(
                math.isfinite(value) and value >= 0.0 for value in values):
            raise ValueError("没有收到完整的六项增益")
        return tuple(values)

    def receive(self, purpose, response, gains):
        if purpose in ("connect", "auto_read", "restore_check"):
            values = self.response_gains(response)
            self.set_displayed_gains(values)
            self.loaded = True
            if purpose == "connect":
                self.status.set("已读取当前值，修改后按回车")
                if not self.visible:
                    self.root.deiconify()
                    self.visible = True
            elif purpose == "auto_read":
                self.auto.original = values
                self.auto.candidates = trial_presets(values)
                if self.auto.stage != "restore":
                    self.auto.stage = "waiting"
            elif all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(values, self.auto.original)):
                self.finish_auto(f"{self.auto.stop_reason}，已恢复原增益。")
            else:
                self.request_failed(purpose, "原增益读回不一致")
            return

        if not response.result.successful:
            self.request_failed(purpose, response.result.reason)
            return
        self.set_displayed_gains(gains)
        if purpose == "trial":
            if self.auto.stage != "restore":
                self.begin_sampling()
        elif purpose == "restore_set":
            self.read_gains("restore_check")
        else:
            self.status.set("已恢复试调前的增益" if purpose == "undo" else "已应用，3 号运行时生效")
            self.undo_gains = None
            self.auto_result.set("")

    def request_failed(self, purpose, reason):
        if purpose in ("restore_set", "restore_check"):
            self.retry_at = time.monotonic() + 0.3
            self.auto_status.set("正在重新确认原增益")
        elif self.auto is not None:
            self.cancel_auto(f"自整定中止（{reason}）")
        else:
            self.loaded = False
            self.retry_at = time.monotonic() + 1.0
            self.status.set(f"操作未确认，正在读取当前值（{reason}）")

    def start_auto(self):
        if self.auto or self.pending or not self.loaded or self.closing:
            return
        self.undo_gains = None
        self.auto = AutoTune(deadline=time.monotonic() + 18.0)
        self.trim = self.imu = self.pose = self.motion = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            self.node.create_subscription(Float64MultiArray, "/sysu219/attitude_trim", self.on_trim, qos),
            self.node.create_subscription(Imu, "/imu_sensor_broadcaster/imu", self.on_imu, qos),
            self.node.create_subscription(TFMessage, "/tf", self.on_pose, qos),
            self.node.create_subscription(Inputs, "/trotting_motion_input", self.on_motion, qos),
            self.node.create_subscription(Inputs, "/control_input", self.on_control, 10),
        ]
        self.auto_status.set("切回键盘窗口，按住一个方向键，看到完成再松开。")
        self.auto_result.set("")
        self.progress["value"] = 0.0
        self.read_gains("auto_read")

    def stop_or_undo(self):
        if self.auto is not None:
            self.cancel_auto("已取消")
        elif self.undo_gains is not None and self.pending is None:
            self.write_gains("undo", self.undo_gains)

    def cancel_auto(self, reason):
        trial = self.auto
        if trial is None or trial.stage == "restore":
            return
        trial.stage = "restore"
        trial.stop_reason = reason
        trial.rollback_deadline = time.monotonic() + 8.0
        self.retry_at = 0.0
        self.progress["value"] = 0.0
        self.auto_status.set(f"{reason}，正在恢复原增益。")

    def finish_auto(self, text, keep_undo=False):
        if keep_undo:
            self.undo_gains = self.auto.original
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.subscriptions.clear()
        self.auto = None
        self.auto_status.set(text)
        if self.closing:
            self.destroy()

    def on_trim(self, message):
        data = message.data
        # Unobservable feet can carry NaN in the unused Fz fields during swing.
        if len(data) == 51 and data[0] >= 0.0 and all(math.isfinite(data[i]) for i in TRIM_FIELDS):
            self.trim = (time.monotonic(), data)

    def on_imu(self, message):
        az = world_vertical_acceleration(message)
        if az is not None:
            self.imu = (time.monotonic(), stamp_seconds(message.header.stamp), az)

    def on_pose(self, message):
        for transform in message.transforms:
            if transform.header.frame_id == "world" and transform.child_frame_id == "base":
                point = transform.transform.translation
                q = transform.transform.rotation
                norm = math.hypot(q.w, q.x, q.y, q.z)
                if math.isfinite(norm) and norm > 1.0e-6 and math.isfinite(point.x) and math.isfinite(point.y):
                    w, x, y, z = (value / norm for value in (q.w, q.x, q.y, q.z))
                    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
                    self.pose = (time.monotonic(), stamp_seconds(transform.header.stamp), (point.x, point.y), yaw)
                return

    def on_motion(self, message):
        self.motion = (time.monotonic(), motion_axes(message))
        if self.auto and self.auto.command and not same_command(self.auto.command, self.motion[1]):
            self.cancel_auto("方向键已松开或指令已改变")

    def on_control(self, message):
        if self.auto and message.command in (1, 2, 8):
            self.cancel_auto("已退出 3 号踏步")

    def current_sample(self, now):
        if self.trim is None or self.imu is None or self.pose is None:
            return None
        if now - min(self.trim[0], self.imu[0], self.pose[0]) > FRESH_S:
            return None
        _, data = self.trim
        stamp = data[0]
        if max(abs(stamp - self.imu[1]), abs(stamp - self.pose[1])) > 0.08:
            return None
        requested = data[21:24]
        request_norm = math.hypot(*requested)
        applied = data[5] == 1.0 and data[47] >= 2.0
        delivered = 0.0
        if applied and request_norm >= 0.5:
            delivered = sum(a * b for a, b in zip(requested, data[24:27])) / (request_norm ** 2)
            delivered = min(1.0, max(0.0, delivered))
        heading_error = abs(math.remainder(data[45] - data[46], 2.0 * math.pi))
        return VibrationSample(stamp, self.imu[2], (data[17], data[18], data[19] - data[20]),
                               math.degrees(math.hypot(data[27], data[28])), data[45],
                               math.degrees(heading_error), self.pose[2], self.pose[3],
                               applied, request_norm, delivered)

    def begin_sampling(self):
        trial = self.auto
        trial.stage = "sample"
        trial.stage_stamp = self.trim[1][0] + SETTLE_S
        trial.last_stamp = -math.inf
        trial.samples.clear()
        trial.last_synced = time.monotonic()
        trial.deadline = trial.last_synced + 30.0
        self.progress["value"] = 0.0
        name = trial.current[0] if trial.current else "原增益基准"
        prefix = "复测" if trial.verification else "正在测"
        axis = max(range(3), key=lambda i: abs(trial.command[i]))
        key = MOTION_KEYS[axis][int(trial.command[axis] > 0.0)]
        self.auto_status.set(f"{prefix}{name}，约 3 秒。请继续按住 {key}。")

    def next_trial(self):
        trial = self.auto
        if trial.candidates:
            trial.current = trial.candidates.pop(0)
        elif trial.best is not None:
            trial.current = trial.best
            trial.verification = True
        else:
            self.cancel_auto("试调未达到减振条件")
            return
        trial.stage = "apply"
        trial.changed = True  # A request whose reply times out might still reach the controller.
        self.write_gains("trial", trial.current[1])

    def finish_sample(self):
        trial = self.auto
        result = summarize(trial.samples, trial.command)
        turning = abs(trial.command[2]) > 0.1
        if trial.baseline is None:
            if result.output_fraction < 0.45 or result.speed < (0.10 if turning else 0.02):
                self.cancel_auto("原工况的有效支撑或实际速度不足")
                return
            trial.baseline = result
            # Poor authority means larger gains mostly make larger requests.
            if any(trial.original) and result.delivery < 0.20:
                trial.candidates = [(name, gains) for name, gains in trial.candidates
                                    if all(a <= b for a, b in zip(gains, trial.original))]
            self.auto_result.set(self.display_result(result))
        else:
            reason = result.rejection(trial.baseline, turning)
            if trial.verification:
                if reason:
                    self.cancel_auto(f"复测未通过（{reason}）")
                else:
                    self.auto_result.set(self.display_result(result, trial.baseline))
                    self.finish_auto(f"已应用 {trial.current[0]}。现在可以松开方向键。", keep_undo=True)
                return
            if not reason and (trial.best is None or result.improvement(trial.baseline) > trial.best_score):
                trial.best = trial.current
                trial.best_score = result.improvement(trial.baseline)
            if result.delivery < 0.20:
                trial.candidates = [(name, gains) for name, gains in trial.candidates
                                    if not all(a >= b for a, b in zip(gains, trial.current[1]))]
            display = self.display_result(result, trial.baseline)
            self.auto_result.set(f"{trial.current[0]}  {reason or '减振通过'}\n{display}")
        self.next_trial()

    @staticmethod
    def display_result(result, baseline=None):
        if baseline is None:
            return f"原值｜上下颠簸 {result.vertical:.2f} m/s²｜转动摇晃 {result.angular:.1f} °/s"
        return (f"上下颠簸 {baseline.vertical:.2f} → {result.vertical:.2f} m/s²\n"
                f"转动摇晃 {baseline.angular:.1f} → {result.angular:.1f} °/s")

    def advance_auto(self, now):
        trial = self.auto
        if trial is None:
            return
        if trial.stage == "restore":
            if not self.pending:
                if not trial.changed:
                    self.finish_auto(f"{trial.stop_reason}，继续使用原增益。")
                elif now >= trial.rollback_deadline:
                    message = "未能确认原增益。请按 2 停止踏步，恢复连接后点「恢复试调前」。"
                    print(message, file=sys.stderr, flush=True)
                    self.finish_auto(message, keep_undo=True)
                elif now >= self.retry_at and self.set_client.service_is_ready():
                    self.write_gains("restore_set", trial.original)
            return
        if trial.stage == "read":
            return
        if self.motion is None or now - self.motion[0] > COMMAND_TIMEOUT_S:
            command = (0.0, 0.0, 0.0)
        else:
            command = self.motion[1]
        sample = self.current_sample(now)
        if (self.trim and now - self.trim[0] <= FRESH_S
                and math.degrees(math.hypot(self.trim[1][27], self.trim[1][28])) > MAX_TRIAL_TILT_DEG):
            self.cancel_auto("机身倾角过大")
            return
        if trial.stage == "waiting":
            axes = [i for i, x in enumerate(command) if abs(x) > 0.1]
            if now >= trial.deadline:
                self.cancel_auto("未检测到 3 号稳定行走及完整传感器数据")
            elif len(axes) != 1:
                trial.preview_command = ()
            elif not trial.preview_command or not same_command(trial.preview_command, command):
                trial.preview_command, trial.stable_at = command, now
                key = MOTION_KEYS[axes[0]][int(command[axes[0]] > 0.0)]
                self.auto_status.set(f"保持按住 {key}，等指令稳定后开始采样。")
            elif sample and sample.output_valid and now - trial.stable_at >= STABLE_COMMAND_S:
                trial.command = command
                self.begin_sampling()
            return
        if not same_command(trial.command, command):
            self.cancel_auto("方向键已松开或指令已改变")
            return
        if sample is None and (self.trim is None or self.imu is None or self.pose is None or
                               now - min(self.trim[0], self.imu[0], self.pose[0]) > FRESH_S):
            self.cancel_auto("3 号或传感器数据中断")
            return
        if trial.stage != "sample":
            return
        if sample:
            trial.last_synced = now
        elif now - trial.last_synced > FRESH_S:
            self.cancel_auto("IMU 与姿态数据未能对齐")
            return
        if now >= trial.deadline:
            self.cancel_auto("采样时间不足或传感器时间戳未对齐")
        elif sample and sample.stamp >= trial.stage_stamp and sample.stamp > trial.last_stamp:
            trial.last_stamp = sample.stamp
            trial.samples.append(sample)
            elapsed = sample.stamp - trial.samples[0].stamp
            self.progress["value"] = min(100.0, 100.0 * elapsed / WINDOW_S)
            if elapsed >= WINDOW_S:
                if len(trial.samples) >= 60:
                    self.finish_sample()
                else:
                    self.cancel_auto("有效采样过少")

    def close(self):
        if self.auto is not None:
            self.closing = True
            self.cancel_auto("窗口正在关闭")
            self.refresh_buttons()
        else:
            self.destroy()

    def destroy(self):
        self.closed = True
        self.root.destroy()

    def poll(self):
        if self.close_requested:
            self.close_requested = False
            self.close()
            if self.closed:
                return
        if not rclpy.ok():
            self.destroy()
            return
        try:
            for _ in range(8 if self.auto else 1):
                self.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            self.destroy()
            return
        now = time.monotonic()
        if not self.visible and now >= self.startup_deadline:
            self.destroy()
            return
        if self.pending is not None:
            purpose, client, future, deadline, gains = self.pending
            if future.done():
                self.pending = None
                try:
                    self.receive(purpose, future.result(), gains)
                except Exception as error:
                    self.request_failed(purpose, str(error))
            elif now >= deadline:
                client.remove_pending_request(future)
                self.pending = None
                self.request_failed(purpose, "控制器响应超时")
        elif self.auto is None:
            if not (self.get_client.service_is_ready() and self.set_client.service_is_ready()):
                if self.loaded:
                    self.loaded = False
                    self.status.set("控制器连接已断开，正在等待")
            elif not self.loaded and now >= self.retry_at:
                self.read_gains("connect")
        if not self.closed:
            self.advance_auto(now)
        if not self.closed:
            self.refresh_buttons()
            self.root.after(20 if self.auto else 50, self.poll)


def main():
    try:
        root = tk.Tk()
    except tk.TclError as error:
        print(f"在线调参窗口无法打开 {error}", file=sys.stderr)
        return 1
    root.withdraw()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sysu219_attitude_trim_tuner")
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(node)
        window = AttitudeTrimWindow(root, node, executor)

        def request_close(_signum, _frame):
            window.close_requested = True

        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, request_close)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
