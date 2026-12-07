#!/usr/bin/env python3
"""Edit the six running body-attitude gains in one small ROS 2 window."""

import math
import sys
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter


SERVICE_PREFIX = "/sysu219_guide_controller/attitude_trim"
AXES = (("roll", "横滚 Roll"), ("pitch", "俯仰 Pitch"), ("yaw", "偏航 Yaw"))
PARAMETERS = tuple(f"attitude_trim.{gain}_{axis}" for axis, _ in AXES for gain in ("kp", "kd"))


class AttitudeTrimWindow:
    def __init__(self, root, node, executor):
        self.root = root
        self.executor = executor
        self.get_client = node.create_client(GetParameters, f"{SERVICE_PREFIX}/get_gains")
        self.set_client = node.create_client(SetParametersAtomically, f"{SERVICE_PREFIX}/set_gains")
        self.pending = None
        self.retry_at = 0.0
        self.loaded = False
        self.visible = False
        self.startup_deadline = time.monotonic() + 20.0

        root.title("机身姿态在线调参")
        root.resizable(False, False)
        panel = ttk.Frame(root, padding=12)
        panel.grid()
        ttk.Label(panel, text="姿态轴").grid(row=0, column=0, sticky="w")
        ttk.Label(panel, text="P  回正\nN·m/rad", justify="center").grid(row=0, column=1)
        ttk.Label(panel, text="D  阻尼\nN·m·s/rad", justify="center").grid(row=0, column=2)
        self.values = [tk.StringVar(root) for _ in PARAMETERS]
        self.entries = []
        for row, (_, label) in enumerate(AXES, start=1):
            ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", padx=(0, 12), pady=3)
            for column in (1, 2):
                entry = ttk.Entry(panel, width=9, textvariable=self.values[2 * (row - 1) + column - 1])
                entry.grid(row=row, column=column, padx=(3, 0), pady=3)
                self.entries.append(entry)
        self.status = tk.StringVar(root, value="正在等控制器连接")
        ttk.Label(panel, textvariable=self.status, wraplength=275).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(7, 4))
        self.apply_button = ttk.Button(panel, text="应用  Enter", command=self.apply)
        self.apply_button.grid(row=5, column=0, columnspan=3, sticky="ew")
        root.bind("<Return>", self.apply)
        self.set_editable(False)
        root.after(0, self.poll)

    def set_editable(self, enabled):
        state = "!disabled" if enabled else "disabled"
        for entry in self.entries:
            entry.state([state])
        self.apply_button.state([state])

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
        request = SetParametersAtomically.Request(parameters=parameters)
        self.send(self.set_client, request)
        if self.pending is not None:
            self.status.set("正在应用六项增益")

    def send(self, client, request):
        self.set_editable(False)
        try:
            self.pending = (client, client.call_async(request), time.monotonic() + 3.0)
        except Exception as error:
            self.status.set(f"通信失败 {error}")
            self.loaded = False
            self.retry_at = time.monotonic() + 1.0

    def receive(self, client, response):
        if client is self.set_client:
            if response.result.successful:
                self.status.set("已提交，3 号运行时生效")
            else:
                self.status.set(f"控制器拒绝修改 {response.result.reason}")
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
            self.status.set("等待控制器提供六项增益")
            self.retry_at = time.monotonic() + 1.0
            return
        for variable, value in zip(self.values, values):
            variable.set(str(value))
        self.loaded = True
        self.set_editable(True)
        self.status.set("已读取当前值，修改后按回车")
        if not self.visible:
            self.root.deiconify()
            self.visible = True

    def poll(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        try:
            self.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            self.root.destroy()
            return
        now = time.monotonic()
        if not self.visible and now >= self.startup_deadline:
            self.root.destroy()
            return
        if self.pending is not None:
            client, future, deadline = self.pending
            if future.done():
                self.pending = None
                try:
                    self.receive(client, future.result())
                except Exception as error:
                    self.loaded = False
                    self.retry_at = now + 1.0
                    self.status.set(f"读取控制器响应失败 {error}")
            elif now >= deadline:
                client.remove_pending_request(future)
                self.pending = None
                self.loaded = False
                self.retry_at = now + 1.0
                self.status.set("控制器响应超时，正在重新读取当前值")
        elif not (self.get_client.service_is_ready() and self.set_client.service_is_ready()):
            if self.loaded:
                self.loaded = False
                self.set_editable(False)
                self.status.set("控制器连接已断开，正在等待")
        elif not self.loaded and now >= self.retry_at:
            self.send(self.get_client, GetParameters.Request(names=list(PARAMETERS)))
        self.root.after(50, self.poll)


def main():
    try:
        root = tk.Tk()
    except tk.TclError as error:
        print(f"在线调参窗口无法打开 {error}", file=sys.stderr)
        return 1
    root.withdraw()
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
