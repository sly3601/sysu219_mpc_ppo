#!/usr/bin/env python3
"""Record short hardware holds and summarize attitude trim during straight walking."""

from bisect import bisect_right
from collections import Counter
from datetime import datetime
import math
from pathlib import Path
import sys
import time

import rclpy
from control_input_msgs.msg import Inputs
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from tf2_msgs.msg import TFMessage


PERIOD_S = 0.650
HALF_PERIOD_S = PERIOD_S / 2
START_DELAY_S = 0.5
DURATION_S = 10.0
ACTIVE_GAP_S = 0.25
MESSAGE_ORDER_GRACE_S = 0.08
STAMP_SKEW_NS = 20_000_000
SAMPLE_TIMES = (*(i * HALF_PERIOD_S for i in range(math.ceil(DURATION_S / HALF_PERIOD_S))), DURATION_S)
JOINTS = tuple(f"{leg}_{joint}" for leg in ("FL", "FR", "RL", "RR")
               for joint in ("hip", "thigh", "calf"))
HEADER = ("t_since_policy_s", "phase_approx", "inekf_x_cm", "inekf_y_cm", "pitch_deg", "stamp_skew_ms",
          *(f"{prefix}_{joint}_deg" for prefix in ("target", "actual") for joint in JOINTS))
TRIM_BLOCK_REASONS = (
    "状态无效", "承重脚不足", "摩擦或关节余量不足", "换脚", "支撑几何退化", "上一帧不再可行", "零输出",
)


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class ForwardTrimSummary:
    """Summarize the first short stretch of a steady forward command in the terminal."""

    def __init__(self):
        self.level = None
        self.steady_since = self.last_motion = 0.0
        self.done = False
        self.clear_samples()

    def clear_samples(self):
        self.first_sample = self.last_sample = 0.0
        self.count = self.active = 0
        self.requested = [0.0] * 3
        self.allocated = [0.0] * 3
        self.peak_effort = 0.0
        self.blocked = Counter()
        self.excluded = Counter()

    def on_motion(self, msg, now):
        # The v2 policy uses the keyboard's held axes to stop as soon as a key is released.
        tagged = (msg.command & ~0b111) == 0x100
        forward_only = (msg.command & 0b111) == 0b001 if tagged else (
            abs(msg.lx) <= 0.01 and abs(msg.rx) <= 0.01)
        if not forward_only or not math.isfinite(msg.ly) or msg.ly <= 0.01:
            self.finish()
            return
        if self.level is None or (not self.done and abs(msg.ly - self.level) > 0.03):
            self.level = msg.ly
            self.steady_since = now
            self.clear_samples()
        self.last_motion = now

    def on_trim(self, data, now):
        if self.level is None or self.done or len(data) < 47:
            return
        if now - self.last_motion > ACTIVE_GAP_S:
            self.finish()
            return
        if now - self.steady_since < START_DELAY_S:
            return
        if self.count == 0:
            self.first_sample = now
        self.last_sample = now
        self.count += 1
        if len(data) >= 51:
            for i, reason in enumerate(("接触力", "关节余量", "运动学"), start=48):
                if data[i] > 0:
                    self.excluded[reason] += 1
        for axis in range(3):
            self.requested[axis] = max(self.requested[axis], abs(data[21 + axis]))
            self.allocated[axis] = max(self.allocated[axis], abs(data[24 + axis]))
        effort = max(map(abs, data[29:41])) if data[5] == 1 else 0.0
        self.peak_effort = max(self.peak_effort, effort)
        if effort > 0.0:
            self.active += 1
        elif data[3] != 1:
            self.blocked["接触估计未就绪"] += 1
        elif data[2] > 600.0:
            self.blocked["超时"] += 1
        else:
            status = int(data[6])
            reason = TRIM_BLOCK_REASONS[status] if 0 <= status < len(TRIM_BLOCK_REASONS) else "未知状态"
            self.blocked[reason] += 1
        if now - self.first_sample >= 2.0:
            self.report()
            self.done = True

    def report(self):
        if not self.count:
            return
        request = "/".join(f"{value:.2f}" for value in self.requested)
        allocation = "/".join(f"{value:.2f}" for value in self.allocated)
        common_block = ", ".join(f"{reason} {count}帧" for reason, count in self.blocked.most_common(2)) or "无"
        excluded = ""
        if self.excluded:
            excluded = "，剔除 " + "/".join(f"{reason} {count}帧" for reason, count in self.excluded.items())
        print(f"[PPO_TRIM_FORWARD] 前进 {self.last_sample - self.first_sample:.1f}s，"
              f"非零前馈 {self.active}/{self.count}帧，关节峰值 {self.peak_effort:.3f} N·m，"
              f"机身力矩峰值 横滚/俯仰/偏航 请求 {request}、分配 {allocation} N·m，"
              f"主要归零原因 {common_block}{excluded}", flush=True)

    def finish(self):
        if self.level is None:
            return
        if not self.done:
            self.report()
        self.level = None
        self.done = False
        self.clear_samples()


class HoldCapture(Node):
    def __init__(self, log_dir):
        super().__init__("sysu219_hybrid_hold_capture")
        self.log_dir = log_dir
        self.key_at = self.phase_origin = self.origin = None
        self.active_since = self.last_active = self.motion_at = -math.inf
        self.pose = None
        self.joints = {}
        self.next_sample = 0
        self.rows = []
        self.forward_trim = ForwardTrimSummary()
        qos = qos_profile_sensor_data
        self.create_subscription(Inputs, "/control_input", self.on_control, 10)
        self.create_subscription(TFMessage, "/tf", self.on_tf, qos)
        self.create_subscription(JointState, "/joint_cmd_states",
                                 lambda msg: self.on_joints(msg, "target"), qos)
        self.create_subscription(JointState, "/joint_states",
                                 lambda msg: self.on_joints(msg, "actual"), qos)
        self.create_subscription(Empty, "/trotting_active", self.on_active, qos)
        self.create_subscription(Inputs, "/trotting_motion_input", self.on_motion, qos)
        self.create_subscription(Float64MultiArray, "/sysu219/attitude_trim", self.on_trim, qos)
        self.create_timer(0.02, self.record)

    def on_control(self, msg):
        if msg.command in (1, 2):
            self.finish()
            self.forward_trim.finish()

    def on_tf(self, msg):
        now = time.monotonic()
        if self.key_at is None and self.pose is not None and now - self.pose[1] < 0.04:
            return
        for tf in msg.transforms:
            if tf.header.frame_id != "world" or tf.child_frame_id != "base":
                continue
            q = tf.transform.rotation
            norm = math.hypot(q.w, q.x, q.y, q.z)
            p = tf.transform.translation
            if not math.isfinite(norm) or norm < 1e-6 or not all(map(math.isfinite, (p.x, p.y))):
                continue
            w, x, y, z = (value / norm for value in (q.w, q.x, q.y, q.z))
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            nose_up = math.asin(max(-1.0, min(1.0, 2 * (x * z - w * y))))
            self.pose = (stamp_ns(tf), now, (p.x, p.y, yaw, math.degrees(nose_up)))
            if self.key_at is not None and self.origin is None and now - self.key_at <= START_DELAY_S:
                self.origin = self.pose[2][:3]

    def on_joints(self, msg, kind):
        if self.key_at is None:
            return
        positions = dict(zip(msg.name, msg.position))
        values = tuple(positions.get(f"{joint}_joint", math.nan) for joint in JOINTS)
        if all(map(math.isfinite, values)):
            self.joints[kind] = (stamp_ns(msg), time.monotonic(), tuple(map(math.degrees, values)))

    def on_active(self, _msg):
        now = time.monotonic()
        if now - self.last_active > ACTIVE_GAP_S:
            self.active_since = now
            if self.key_at is None:
                self.key_at = now
                if self.pose is not None and now - self.pose[1] <= MESSAGE_ORDER_GRACE_S:
                    self.origin = self.pose[2][:3]
        self.last_active = now

    def on_motion(self, msg):
        now = time.monotonic()
        self.forward_trim.on_motion(msg, now)
        if any(math.isfinite(axis) and axis != 0 for axis in (msg.ly, msg.rx)):
            self.motion_at = now

    def on_trim(self, msg):
        self.forward_trim.on_trim(msg.data, time.monotonic())

    def finish(self):
        rows, self.rows = self.rows, []
        self.key_at = self.phase_origin = self.origin = None
        self.next_sample = 0
        if not rows:
            return
        path = self.log_dir / f"hold_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f')}.csv"
        try:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8") as output:
                output.write("\n".join((",".join(HEADER), *rows)) + "\n")
        except OSError as error:
            print(f"[PPO_HOLD] 保存失败 {error}", file=sys.stderr, flush=True)
        else:
            print(f"[PPO_HOLD] {path}（{len(rows)} 行）", flush=True)

    def record(self):
        if self.key_at is None:
            return
        now = time.monotonic()
        elapsed = now - self.key_at
        if self.motion_at >= self.key_at or elapsed > START_DELAY_S + DURATION_S + ACTIVE_GAP_S:
            self.finish()
            return
        active = self.last_active >= self.key_at - MESSAGE_ORDER_GRACE_S and now - self.last_active <= ACTIVE_GAP_S
        if not active:
            if self.phase_origin is not None or elapsed > START_DELAY_S + ACTIVE_GAP_S:
                self.finish()
            return
        if self.phase_origin is None:
            self.phase_origin = self.active_since
        sample_at = self.key_at + START_DELAY_S
        next_sample = bisect_right(SAMPLE_TIMES, now - sample_at)
        if next_sample <= self.next_sample:
            return
        target, actual = self.joints.get("target"), self.joints.get("actual")
        if self.pose is None or target is None or actual is None:
            return
        samples = (self.pose, target, actual)
        stamps = [sample[0] for sample in samples]
        skew = max(stamps) - min(stamps)
        if min(stamps) <= 0 or skew > STAMP_SKEW_NS or any(s[1] < sample_at or now - s[1] > 0.1 for s in samples):
            return
        x, y, yaw, pitch = self.pose[2]
        if self.origin is None:
            self.origin = x, y, yaw
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = x - x0, y - y0
        values = (elapsed, (0.5 + (now - self.phase_origin) / PERIOD_S) % 1, 100 * (c * dx + s * dy),
                  100 * (-s * dx + c * dy), pitch, skew / 1e6, *target[2], *actual[2])
        self.rows.append(",".join(f"{value:.4g}" for value in values))
        self.next_sample = next_sample
        if next_sample == len(SAMPLE_TIMES):
            self.finish()


def workspace_log_dir(script):
    for parent in script.resolve().parents:
        if parent.name in ("src", "install"):
            workspace = parent.parent
            log_dir = workspace / "log" / "sysu219_hold"
            if not log_dir.resolve().is_relative_to(workspace):
                raise RuntimeError(f"拒绝写入工作区外的采集目录 {log_dir}")
            return log_dir
    raise RuntimeError(f"无法识别采集脚本所属的 ROS 2 工作区 {script}")


def main():
    log_dir = workspace_log_dir(Path(__file__))
    rclpy.init()
    node = HoldCapture(log_dir)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.forward_trim.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
