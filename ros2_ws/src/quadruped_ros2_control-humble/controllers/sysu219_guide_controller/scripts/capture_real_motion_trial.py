#!/usr/bin/env python3
"""Record a short-chunk, timestamped trace outside the hardware control loop."""

import argparse
from collections import deque
from datetime import datetime
import gzip
import json
import math
from pathlib import Path
import time

import rclpy
from control_input_msgs.msg import Inputs
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray


ROWS = {
    "state": ["fsm", "fixedstand", "policy_key", "actor_command_fresh", "actor_vx_vy_wz",
              "planned_contact_fr_fl_rr_rl", "planned_phase_fr_fl_rr_rl",
              "estimated_world_position_xyz", "estimated_world_velocity_xyz", "odometry_valid"],
    "key": ["command", "lx", "ly", "rx", "ry"],
    "motion": ["active_axes_bits", "lx", "ly", "rx", "ry"],
    "imu": ["frame", "quat_xyzw", "angular_velocity_xyz", "specific_force_xyz",
            "orientation_covariance_0", "gyro_covariance_0", "force_covariance_0"],
    "joint_feedback": ["names", "position", "velocity", "effort"],
    "joint_target": ["names", "position", "velocity", "effort"],
    "trim": ["observer_ready", "output_valid", "status", "observer_contact_fr_fl_rr_rl",
             "world_angular_velocity_xyz", "requested_moment_xyz", "allocated_moment_xyz",
             "roll_rad", "pitch_rad", "candidate_effort", "estimated_fz_fr_fl_rr_rl"],
}


def trial_root(workspace):
    workspace = workspace.resolve()
    for parent in (workspace, *workspace.parents):
        if (parent / ".git").exists():
            output = parent / "trial_data" / "z_motion"
            if not output.resolve().is_relative_to(parent):
                raise ValueError(f"采集目录指向仓库外：{output}")
            return output
    raise ValueError(f"未找到包含这个工作区的 Git 仓库：{workspace}")


def stamp_ns(stamp):
    value = stamp.sec * 1_000_000_000 + stamp.nanosec
    return value or None


def finite(values):
    return [float(value) if math.isfinite(value) else None for value in values]


class ChunkWriter:
    def __init__(self, directory):
        self.directory = directory
        self.output = None
        self.chunk = 0
        self.opened_at = self.flushed_at = 0.0

    def write(self, row):
        now = time.monotonic()
        if self.output is None or now - self.opened_at >= 10.0:
            self.close()
            self.path = self.directory / f"samples_{self.chunk:04d}.jsonl.gz"
            self.partial = self.path.with_suffix(".gz.part")
            self.output = gzip.open(self.partial, "xt", compresslevel=1, encoding="utf-8")
            self.chunk += 1
            self.opened_at = self.flushed_at = now
        self.output.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        if now - self.flushed_at >= 1.0:
            self.output.flush()
            self.flushed_at = now

    def close(self):
        if self.output is None:
            return
        output, self.output = self.output, None
        output.close()
        self.partial.replace(self.path)


class MotionTrialCapture(Node):
    def __init__(self, directory, model_dir):
        super().__init__("sysu219_real_motion_capture")
        self.directory = directory
        self.model_dir = model_dir
        self.writer = None
        self.pre_stand_keys = deque(maxlen=64)
        # Keep the source timestamps for the original sensor messages. Inputs has no header.
        qos = qos_profile_sensor_data
        self.create_subscription(Float64MultiArray, "/sysu219/real_trial_state", self.on_state, qos)
        self.create_subscription(Inputs, "/control_input", self.on_key, 10)
        self.create_subscription(Inputs, "/trotting_motion_input", self.on_motion, 10)
        self.create_subscription(Imu, "/imu_sensor_broadcaster/imu", self.on_imu, qos)
        self.create_subscription(JointState, "/joint_states", self.on_joint_feedback, qos)
        self.create_subscription(JointState, "/joint_cmd_states", self.on_joint_target, qos)
        self.create_subscription(Float64MultiArray, "/sysu219/attitude_trim", self.on_trim, qos)

    def row(self, kind, source_ns, values):
        return [kind, self.get_clock().now().nanoseconds, source_ns, values]

    def start(self, first_fixedstand_ns):
        session = self.directory / datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        session.mkdir(parents=True, exist_ok=False)
        policies = {}
        for path in self.model_dir.glob("pure_hybrid_gait_key*.json"):
            try:
                info = json.loads(path.read_text(encoding="utf-8"))
                policies[path.stem] = {key: info.get(key) for key in
                                       ("checkpoint", "run", "checkpoint_sha256", "onnx_sha256")}
            except (OSError, ValueError):
                continue
        metadata = {
            "format": "sysu219.real_motion_trial.v1",
            "first_fixedstand_ns": first_fixedstand_ns,
            "row": ["kind", "ros_received_ns", "source_ns", "values"],
            "values": ROWS,
            "policy_files_at_record_start": policies,
        }
        (session / "session.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        self.writer = ChunkWriter(session)
        for row in self.pre_stand_keys:
            self.writer.write(row)
        self.pre_stand_keys.clear()
        print(f"[REAL_TRIAL] 已进入固定站姿，开始采集 {session}", flush=True)

    def on_state(self, msg):
        data = msg.data
        if len(data) != 24:
            return
        source = int(data[0]) * 1_000_000_000 + int(data[1])
        if self.writer is None:
            if not data[3]:
                return
            self.start(source)
        self.writer.write(self.row("state", source, [
            int(data[2]), bool(data[3]), int(data[4]), bool(data[5]),
            finite(data[6:9]) if data[5] else None,
            list(map(int, data[9:13])), finite(data[13:17]),
            finite(data[17:20]) if data[23] else None,
            finite(data[20:23]) if data[23] else None, bool(data[23]),
        ]))

    def on_key(self, msg):
        row = self.row("key", None, [msg.command, *finite((msg.lx, msg.ly, msg.rx, msg.ry))])
        if self.writer is None:
            if msg.command:
                self.pre_stand_keys.append(row)
        else:
            self.writer.write(row)

    def on_motion(self, msg):
        if self.writer is not None:
            self.writer.write(self.row("motion", None, [msg.command, *finite((msg.lx, msg.ly, msg.rx, msg.ry))]))

    def on_imu(self, msg):
        if self.writer is None:
            return
        q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self.writer.write(self.row("imu", stamp_ns(msg.header.stamp), [
            msg.header.frame_id, finite((q.x, q.y, q.z, q.w)), finite((w.x, w.y, w.z)),
            finite((a.x, a.y, a.z)), *finite((msg.orientation_covariance[0],
                                               msg.angular_velocity_covariance[0],
                                               msg.linear_acceleration_covariance[0])),
        ]))

    def on_joint_feedback(self, msg):
        self.on_joint(msg, "joint_feedback")

    def on_joint_target(self, msg):
        self.on_joint(msg, "joint_target")

    def on_joint(self, msg, kind):
        if self.writer is not None:
            self.writer.write(self.row(kind, stamp_ns(msg.header.stamp), [
                list(msg.name), finite(msg.position), finite(msg.velocity), finite(msg.effort),
            ]))

    def on_trim(self, msg):
        data = msg.data
        if self.writer is None or len(data) != 51 or not math.isfinite(data[0]):
            return
        self.writer.write(self.row("trim", round(data[0] * 1e9), [
            bool(data[3]), bool(data[5]), int(data[6]),
            list(map(int, data[9:13])) if data[3] else None, finite(data[17:20]),
            finite(data[21:24]), finite(data[24:27]), *finite(data[27:29]),
            finite(data[29:41]) if data[5] else None, finite(data[41:45]) if data[3] else None,
        ]))

    def finish(self):
        if self.writer is not None:
            self.writer.close()
            print(f"[REAL_TRIAL] 采集保存完毕 {self.writer.directory}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("model_dir", type=Path)
    args = parser.parse_args()
    directory = trial_root(args.workspace)
    rclpy.init(args=[])
    node = MotionTrialCapture(directory, args.model_dir)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.finish()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
