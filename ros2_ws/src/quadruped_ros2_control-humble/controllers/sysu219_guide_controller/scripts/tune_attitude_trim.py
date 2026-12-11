#!/usr/bin/env python3
"""Show short-window gait smoothness and edit the six attitude gains manually."""

from collections import deque
import math
from statistics import pstdev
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
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty


SERVICE_PREFIX = "/sysu219_guide_controller/attitude_trim"
AXES = (("roll", "横滚 Roll"), ("pitch", "俯仰 Pitch"), ("yaw", "偏航 Yaw"))
PARAMETERS = tuple(f"attitude_trim.{gain}_{axis}" for axis, _ in AXES for gain in ("kp", "kd"))

STABLE_SECONDS = 2.0
SCORE_WINDOW_SECONDS = 0.80
SCORE_UPDATE_SECONDS = 0.15
COMMAND_TIMEOUT_SECONDS = 0.25
COMMAND_TOLERANCE = 0.03
MOTION_THRESHOLD = 0.02
# 固定的对照尺度，便于同一工况下横向比较不同手动增益。
VERTICAL_SCALE_M_S2 = 1.6
ANGULAR_SCALE_DEG_S = 18.0
DIRECTION_LABELS = (("后退", "前进"), ("右移", "左移"), ("左转", "右转"))


def motion_axes(message):
    axes = (message.ly, message.lx, message.rx)
    if (message.command & ~7) == 0x100:
        axes = tuple(value if message.command & (1 << index) else 0.0 for index, value in enumerate(axes))
    return axes if all(map(math.isfinite, axes)) else (0.0, 0.0, 0.0)


def motion_direction(command):
    return tuple(1 if value > MOTION_THRESHOLD else -1 if value < -MOTION_THRESHOLD else 0
                 for value in command)


def score_colour(score):
    if score >= 80:
        return "高分", "#e6f4ec", "#16633d"
    if score >= 60:
        return "中分", "#fff4d6", "#785000"
    return "低分", "#fde8e7", "#9b2529"


def imu_motion(message):
    acceleration = message.linear_acceleration
    rates = message.angular_velocity
    ax, ay, az = acceleration.x, acceleration.y, acceleration.z
    wx, wy, wz = rates.x, rates.y, rates.z
    if (message.linear_acceleration_covariance[0] < 0.0 or message.angular_velocity_covariance[0] < 0.0
            or not all(map(math.isfinite, (ax, ay, az, wx, wy, wz)))):
        return None
    q = message.orientation
    norm = math.hypot(q.w, q.x, q.y, q.z)
    approximate = message.orientation_covariance[0] < 0.0 or not math.isfinite(norm) or norm < 1e-6
    if approximate:
        vertical = math.hypot(ax, ay, az)
    else:
        w, x, y, z = (value / norm for value in (q.w, q.x, q.y, q.z))
        vertical = 2.0 * (x * z - w * y) * ax + 2.0 * (y * z + w * x) * ay + (1.0 - 2.0 * (x * x + y * y)) * az
    return vertical, wx, wy, wz, approximate


class StabilityMeter:
    """Use only hold time, gait activity and current IMU to rate a motion segment."""

    def __init__(self):
        self.command = None
        self.direction = ()
        self.command_at = self.active_at = -math.inf
        self.stable_since = 0.0
        self.samples = deque(maxlen=512)
        self.next_score_at = 0.0
        self.last_stamp_ns = 0
        self.approximate_vertical = None

    def stop(self):
        self.command = None
        self.direction = ()
        self.next_score_at = 0.0

    def motion(self, command, now):
        direction = motion_direction(command)
        if not any(direction):
            self.stop()
        elif (self.command is None or now - self.command_at > COMMAND_TIMEOUT_SECONDS or
              direction != self.direction or any(abs(a - b) > COMMAND_TOLERANCE
                                                 for a, b in zip(command, self.command))):
            self.command = command
            self.direction = direction
            self.stable_since = now
            self.next_score_at = 0.0
        self.command_at = now

    def record_imu(self, message, now):
        values = imu_motion(message)
        if values is None:
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns and stamp_ns == self.last_stamp_ns:
            return
        if ((stamp_ns and stamp_ns < self.last_stamp_ns) or
                values[-1] != self.approximate_vertical or
                (self.samples and now - self.samples[-1][0] > SCORE_WINDOW_SECONDS)):
            self.samples.clear()
        self.last_stamp_ns = stamp_ns
        self.approximate_vertical = values[-1]
        self.samples.append((now, *values[:-1]))

    def read(self, now):
        """Return score only after a stable command, using recent samples already in memory."""
        if now - self.active_at > COMMAND_TIMEOUT_SECONDS:
            self.stop()
            return "进入踏步后开始测", None, False
        if self.command is None or now - self.command_at > COMMAND_TIMEOUT_SECONDS:
            self.stop()
            return "给一个速度指令，保持稳定 2 秒", None, False
        label = "＋".join(labels[int(direction > 0)] for labels, direction in zip(DIRECTION_LABELS, self.direction)
                          if direction)
        stable_for = now - self.stable_since
        if stable_for < STABLE_SECONDS:
            return f"{label} · 等待指令稳定 {stable_for:.1f} / {STABLE_SECONDS:.0f} 秒", None, False
        lower = max(now - SCORE_WINDOW_SECONDS, self.stable_since)
        while self.samples and self.samples[0][0] < lower:
            self.samples.popleft()
        if (len(self.samples) < 12 or self.samples[-1][0] - self.samples[0][0] < 0.35
                or now - self.samples[-1][0] > 0.2):
            return "等待有效 IMU 数据", None, False
        detail = " · 竖直加速度为近似值" if self.approximate_vertical else ""
        status = f"{label} · 实时评分{detail}"
        if now < self.next_score_at:
            return status, None, True

        _, az, roll, pitch, yaw = zip(*self.samples)
        vertical = pstdev(az)
        angular = math.degrees(math.hypot(pstdev(roll), pstdev(pitch), 0.5 * pstdev(yaw)))
        vibration = 0.5 * ((vertical / VERTICAL_SCALE_M_S2) ** 2 + (angular / ANGULAR_SCALE_DEG_S) ** 2)
        score = round(100.0 / (1.0 + vibration))
        self.next_score_at = now + SCORE_UPDATE_SECONDS
        return status, (score, label, vertical, angular), True


class AttitudeTrimWindow:
    def __init__(self, root, node, executor):
        self.root = root
        self.executor = executor
        self.get_client = node.create_client(GetParameters, f"{SERVICE_PREFIX}/get_gains")
        self.set_client = node.create_client(SetParametersAtomically, f"{SERVICE_PREFIX}/set_gains")
        self.pending = None
        self.retry_at = 0.0
        self.loaded = False
        self.meter = StabilityMeter()
        self.last_score_label = None

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        latest_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Imu, "/imu_sensor_broadcaster/imu", self.on_imu, sensor_qos)
        node.create_subscription(Inputs, "/trotting_motion_input", self.on_motion, latest_qos)
        node.create_subscription(Inputs, "/control_input", self.on_control, 10)
        node.create_subscription(Empty, "/trotting_active", self.on_trotting, latest_qos)

        root.title("机身姿态调参 · 平稳性评分")
        root.resizable(False, False)
        panel = ttk.Frame(root, padding=12)
        panel.grid(sticky="nsew")

        self.score_card = tk.Frame(panel, background="#edf1f5", padx=12, pady=7, width=360)
        self.score_card.grid(sticky="ew", pady=(0, 9))
        self.score_title = tk.Label(self.score_card, text="平稳性评分", font=("TkDefaultFont", 10, "bold"))
        self.score_title.grid(row=0, column=0, columnspan=2, sticky="w")
        self.score_number = tk.Label(self.score_card, text="—", font=("TkDefaultFont", 35, "bold"))
        self.score_number.grid(row=1, column=0, sticky="w")
        self.score_grade = tk.Label(self.score_card, text="/ 100", font=("TkDefaultFont", 13, "bold"))
        self.score_grade.grid(row=1, column=1, sticky="w", padx=(7, 0))
        self.score_detail = tk.Label(self.score_card, text="上下颠簸  —     机身摇晃  —", anchor="w", width=46, padx=0)
        self.score_detail.grid(row=2, column=0, columnspan=2, sticky="ew")
        for label in (self.score_title, self.score_number, self.score_grade, self.score_detail):
            label.configure(background="#edf1f5", foreground="#33475a")
        self.score_status = tk.StringVar(root, value="进入踏步后开始测")
        ttk.Label(panel, textvariable=self.score_status, wraplength=365).grid(sticky="w", pady=(0, 8))

        manual = ttk.LabelFrame(panel, text="手动调整姿态增益", padding=9)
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
        self.status = tk.StringVar(root, value="正在连接调参服务")
        ttk.Label(manual, textvariable=self.status, wraplength=365).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(5, 3))
        self.apply_button = ttk.Button(manual, text="应用  Enter", command=self.apply)
        self.apply_button.grid(row=5, column=0, columnspan=3, sticky="ew")
        root.bind("<Return>", self.apply)
        self.set_editable(False)
        root.after(0, self.poll)

    def on_imu(self, message):
        self.meter.record_imu(message, time.monotonic())

    def on_motion(self, message):
        self.meter.motion(motion_axes(message), time.monotonic())

    def on_control(self, message):
        if message.command in (1, 2, 8):
            self.meter.stop()
            self.meter.active_at = -math.inf

    def on_trotting(self, _message):
        now = time.monotonic()
        if now - self.meter.active_at > COMMAND_TIMEOUT_SECONDS:
            self.meter.stop()
        self.meter.active_at = now

    def show_score(self, now):
        status, result, live = self.meter.read(now)
        if result is not None:
            score, direction, vertical, angular = result
            grade, background, foreground = score_colour(score)
            self.last_score_label = direction
            self.score_card.configure(background=background)
            for label in (self.score_title, self.score_number, self.score_grade, self.score_detail):
                label.configure(background=background, foreground=foreground)
            self.score_number.configure(text=str(score))
            self.score_grade.configure(text=f"/ 100   {grade}")
            self.score_detail.configure(text=f"上下颠簸 {vertical:.2f} m/s²    机身摇晃 {angular:.1f} °/s")
        if self.last_score_label is not None and not live:
            status = f"{status}  |  保留上次{self.last_score_label}评分"
        if self.score_status.get() != status:
            self.score_status.set(status)

    def set_editable(self, enabled):
        state = "!disabled" if enabled else "disabled"
        for widget in (*self.entries, self.apply_button):
            widget.state([state])

    def apply(self, _event=None):
        if not self.loaded or self.pending is not None or not self.set_client.service_is_ready():
            return
        parameters = []
        for name, variable, entry in zip(PARAMETERS, self.values, self.entries):
            try:
                value = float(variable.get())
            except ValueError:
                value = math.nan
            if not math.isfinite(value) or value < 0.0:
                self.status.set("请输入大于或等于 0 的有限数值")
                entry.focus_set()
                entry.selection_range(0, "end")
                return
            parameters.append(Parameter(name, value=value).to_parameter_msg())
        self.status.set("正在应用六项增益")
        self.send(self.set_client, SetParametersAtomically.Request(parameters=parameters))

    def send(self, client, request):
        self.set_editable(False)
        try:
            self.pending = (client, client.call_async(request), time.monotonic() + 3.0)
        except Exception as error:
            self.connection_failed(f"通信失败（{error}）")

    def connection_failed(self, message):
        self.loaded = False
        self.retry_at = time.monotonic() + 1.0
        self.set_editable(False)
        self.status.set(message)

    def receive(self, client, response):
        if client is self.set_client:
            if response.result.successful:
                self.meter.stop()
                self.status.set("已应用，新指令稳定 2 秒后重新评分")
            else:
                self.status.set(f"控制器拒绝修改（{response.result.reason}）")
            self.set_editable(True)
            return
        values = []
        for parameter in response.values:
            if parameter.type == ParameterType.PARAMETER_DOUBLE:
                values.append(parameter.double_value)
            elif parameter.type == ParameterType.PARAMETER_INTEGER:
                values.append(float(parameter.integer_value))
        if len(response.values) != len(PARAMETERS) or len(values) != len(PARAMETERS) or not all(
                math.isfinite(value) and value >= 0.0 for value in values):
            self.connection_failed("等待控制器提供六项增益")
            return
        for variable, value in zip(self.values, values):
            variable.set(str(value))
        self.loaded = True
        self.set_editable(True)
        self.status.set("已读取当前值，修改后按回车")

    def poll(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        try:
            for _ in range(10):
                self.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            self.root.destroy()
            return
        now = time.monotonic()
        self.show_score(now)
        if self.pending is not None:
            client, future, deadline = self.pending
            if future.done():
                self.pending = None
                try:
                    self.receive(client, future.result())
                except Exception as error:
                    self.connection_failed(f"读取控制器响应失败（{error}）")
            elif now >= deadline:
                client.remove_pending_request(future)
                self.pending = None
                self.connection_failed("控制器响应超时，正在重新读取")
        elif not (self.get_client.service_is_ready() and self.set_client.service_is_ready()):
            if self.loaded:
                self.connection_failed("调参服务已断开，评分仍可用")
            elif self.status.get() == "正在连接调参服务":
                self.status.set("等待调参服务，评分可单独使用")
        elif not self.loaded and now >= self.retry_at:
            self.send(self.get_client, GetParameters.Request(names=list(PARAMETERS)))
        self.root.after(20, self.poll)


def main():
    try:
        root = tk.Tk()
    except tk.TclError as error:
        print(f"在线调参窗口无法打开 {error}", file=sys.stderr)
        return 1
    rclpy.init()
    node = rclpy.create_node("sysu219_attitude_trim_tuner")
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(node)
        AttitudeTrimWindow(root, node, executor)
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
