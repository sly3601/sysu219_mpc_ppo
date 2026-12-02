#!/usr/bin/env python3
"""Convert SYSU219 slow-walk training checkpoints to checked ROS 2 ONNX models on CPU."""

import argparse
import hashlib
import importlib.util
import io
import json
import math
from pathlib import Path


ODOMETRY_POLICY_ID = "sysu219.pure_hybrid_gait76.slow_walk.v1"
HISTORY_POLICY_ID = "sysu219.pure_hybrid_gait76.slow_walk_history_velocity.v1"
ESTIMATOR_ID = "sysu219.history_velocity49x30.slow_walk.v1"
MODEL_NAMES = {
    ODOMETRY_POLICY_ID: "pure_slow_walk_ppo",
    HISTORY_POLICY_ID: "pure_history_slow_walk_ppo",
    ESTIMATOR_ID: "slow_walk_history_velocity_estimator",
}
JOINTS = [f"{leg}_{kind}_joint" for kind in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")]
BOUNDS = {".*_hip_joint": [-0.638, 0.748], ".*_thigh_joint": [-0.623, 1.65], ".*_calf_joint": [-2.322, -0.888]}
Q0 = [0.0] * 4 + [0.9] * 4 + [-1.53] * 2 + [-1.3] * 2
POLICY_TERMS = [
    "base_ang_vel", "projected_gravity", "velocity_commands", "joint_pos", "joint_vel",
    "actions", "local_gait_reference", "odometry_linear_velocity", "pitch_target", "standing_yaw_error",
]
POLICY_WIDTH = 76
HISTORY_FRAMES = 30
HISTORY_WIDTH = 49
POLICY_PERIOD_S = 0.020
VELOCITY_ALPHA = 0.6726238018


def canonical_json(value):
    return json.dumps(value, separators=(",", ":"), sort_keys=True)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def actor_contract(contract_id):
    history = contract_id == HISTORY_POLICY_ID
    return {
        "id": contract_id,
        "observation_width": POLICY_WIDTH,
        "observation_terms": POLICY_TERMS,
        "actor_joint_order": JOINTS,
        "q0_rad": Q0,
        "policy_period_s": POLICY_PERIOD_S,
        "controller_period_s": 0.004,
        "action_scale_rad": 0.25,
        "kp": [260.0] * 12,
        "kd": [3.8] * 12,
        "joint_bounds_by_type_rad": list(BOUNDS.values()),
        "entry_duration_s": 0.5,
        "target_smoothing_each_tau_s": 0.01,
        "velocity_frame": "current heading axes in XY, world Z",
        "planar_velocity_source": ESTIMATOR_ID if history else "inekf_10hz",
        "odometry_velocity_alpha": VELOCITY_ALPHA,
        "planar_velocity_columns_zero_based": [71, 72],
        "command_abs_limits": [0.25, 0.0, 0.0],
        "forward_only": True,
        "period_s": 1.5,
        "stance_s": 1.175,
        "swing_s": 0.325,
        "phase_leg_order": ["FR", "FL", "RR", "RL"],
        "phase_bias_s": [0.75, 0.0, 0.375, 1.125],
        "entry_cycle": 0.5,
        "gait_reference_lookahead_s": 0.02,
        "gait_reference_command_slew_m_s2": 0.45,
        "gait_reference_command_filter_tau_s": 0.18,
        "gait_reference_swing_height_m": 0.07,
        "gait_reference_forward_bias_m": 0.0,
        "gait_reference_full_activity_speed_m_s": 0.10,
        "pitch_target_rad": 0.0,
        "heading_target": "first post-entry heading, retained until exit",
    }


def estimator_contract():
    return {
        "id": ESTIMATOR_ID,
        "input": {"name": "history", "shape": [1, HISTORY_FRAMES, HISTORY_WIDTH], "dtype": "float32"},
        "output": {"name": "velocity", "shape": [1, 2], "dtype": "float32"},
        "policy_period_s": POLICY_PERIOD_S,
        "history_order": "oldest to newest",
        "history_reset": "fill all frames with first sample",
        "actor_joint_order": JOINTS,
        "frame_fields": [
            ["joint_position_rad", 12], ["joint_velocity_rad_s", 12], ["projected_gravity_body", 3],
            ["body_angular_velocity_rad_s", 3], ["previous_sent_joint_position_rad", 12],
            ["policy_command_vx_vy_yaw_rate", 3], ["stance_or_swing_progress", 4],
        ],
        "phase_leg_order": ["FR", "FL", "RR", "RL"],
        "phase_bias_s": [0.75, 0.0, 0.375, 1.125],
        "output_axes": ["forward", "left"],
        "output_frame": "current heading",
        "output_units": "m/s",
        "target_velocity_alpha": VELOCITY_ALPHA,
    }


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot load SYSU219 helper: {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_checkpoint(path, torch):
    data = path.read_bytes()
    checkpoint = torch.load(io.BytesIO(data), map_location="cpu", weights_only=True)
    if not isinstance(checkpoint, dict):
        raise ValueError(f"Expected a full checkpoint mapping: {path}")
    return checkpoint, sha256(data)


def validate_actor_params(path, contract_id, yaml):
    params = path.parent / "params"
    if (params / "policy_contract.txt").read_text(encoding="utf-8").strip() != contract_id:
        raise ValueError("The actor run and checkpoint declare different SYSU219 contracts.")
    agent = yaml.load((params / "agent.yaml").read_text(encoding="utf-8"), Loader=yaml.BaseLoader)
    env = yaml.load((params / "env.yaml").read_text(encoding="utf-8"), Loader=yaml.BaseLoader)
    actor = agent["actor"]
    if (agent["experiment_name"] != "sysu219_pure_ppo_hybrid_gait"
            or actor["activation"] != "elu" or actor["obs_normalization"] != "false"
            or agent["clip_actions"] != "null"):
        raise ValueError("Expected the unnormalized SYSU219 slow-walk ELU actor.")
    terms = env["observations"]["policy"]
    ordered = [key for key, value in terms.items() if isinstance(value, dict) and "func" in value]
    if ordered != POLICY_TERMS or any(terms[key][field] != "null" for key in ordered for field in ("clip", "scale")):
        raise ValueError(f"Unexpected slow-walk observation order or preprocessing: {ordered}")
    command = env["commands"]["base_velocity"]
    if (any(command[field] != "true" for field in ("walking", "single_leg_walk", "fixedstand_pitch", "fixedstand_heading"))
            or not command["class_type"].endswith("hybrid_gait_env_cfg:HybridTrotCommand")
            or float(command["gait_stance_time_s"]) != 1.175
            or float(command["odometry_velocity_filter_cutoff_hz"]) != 10.0
            or list(map(float, command["standing_pitch_range_rad"])) != [0.0, 0.0]):
        raise ValueError("Expected the 1.50 s slow-walk recipe with zero target pitch and 10 Hz velocity observations.")
    robot = env["scene"]["robot"]
    q0 = robot["init_state"]["joint_pos"]
    if [float(q0[joint]) for joint in JOINTS] != Q0:
        raise ValueError("Expected FIXEDSTAND training joint offsets.")
    action = env["actions"]["joint_pos"]
    dt = float(env["sim"]["dt"])
    if (not action["class_type"].endswith("pure_actuator:PureGaitJointPositionAction")
            or action["smooth_targets"] != "true" or action["use_default_offset"] != "true"
            or dt != 0.002 or not math.isclose(dt * int(env["decimation"]), POLICY_PERIOD_S)
            or tuple(float(action[field]) for field in ("scale", "controller_period_s", "entry_duration",
                                                       "entry_stiffness", "entry_damping"))
            != (0.25, 0.004, 0.5, 260.0, 3.8)):
        raise ValueError("Unexpected control timing, target processing, or entry gains.")
    motor = robot["actuators"]["base_legs"]
    if (not motor["class_type"].endswith("pure_actuator:PureGaitMotor")
            or any(list(map(float, action["clip"][pattern])) != bounds for pattern, bounds in BOUNDS.items())
            or any((float(motor["stiffness"][pattern]), float(motor["damping"][pattern])) != (260.0, 3.8)
                   for pattern in BOUNDS)):
        raise ValueError("The exported actor's training gains or joint bounds differ from ROS 2.")


def bundle_files(model, checkpoint_path, checkpoint_sha, contract, max_error, onnx, *, additional_metadata=None):
    contract_json = canonical_json(contract)
    contract_sha = sha256(contract_json.encode())
    metadata = {
        "sysu219.contract_id": contract["id"],
        "sysu219.contract_sha256": contract_sha,
        "sysu219.checkpoint_sha256": checkpoint_sha,
        "sysu219.contract_json": contract_json,
    }
    metadata.update(additional_metadata or {})
    onnx.helper.set_model_props(model, metadata)
    onnx.checker.check_model(model, full_check=True)
    data = model.SerializeToString()
    manifest = {
        "checkpoint": checkpoint_path.name,
        "run": checkpoint_path.parent.name,
        "checkpoint_sha256": checkpoint_sha,
        "contract": contract,
        "contract_sha256": contract_sha,
        "onnx_sha256": sha256(data),
        "onnx_reference_vs_torch_max_abs": max_error,
    }
    manifest.update({key.removeprefix("sysu219."): value for key, value in (additional_metadata or {}).items()})
    return data, manifest


def export_actor(path, exporter, torch, onnx, yaml, estimator_manifest):
    checkpoint, checkpoint_sha = read_checkpoint(path, torch)
    infos = checkpoint.get("infos") or {}
    contract_id = infos.get("sysu219_policy_contract")
    if contract_id not in (ODOMETRY_POLICY_ID, HISTORY_POLICY_ID):
        raise ValueError(f"Checkpoint does not declare a supported slow-walk policy: {contract_id!r}")
    validate_actor_params(path, contract_id, yaml)
    extra = {}
    if contract_id == HISTORY_POLICY_ID:
        expected_sha = infos.get("sysu219_history_estimator_sha256")
        if estimator_manifest is None or estimator_manifest["checkpoint_sha256"] != expected_sha:
            raise ValueError("Export the history actor with the exact estimator checkpoint used for training.")
        extra = {
            "sysu219.history_estimator_sha256": expected_sha,
            "sysu219.history_estimator_onnx_sha256": estimator_manifest["onnx_sha256"],
        }
    state = checkpoint["actor_state_dict"]
    model = exporter.create_graph(state, POLICY_WIDTH, reference_start=45)
    with torch.inference_mode():
        max_error = exporter.check_numerics(model, state, POLICY_WIDTH, gravity_z_index=5)
    return bundle_files(model, path, checkpoint_sha, actor_contract(contract_id), max_error, onnx,
                        additional_metadata=extra)


def export_estimator(path, training_root, torch, onnx):
    import numpy as np
    from onnx.reference import ReferenceEvaluator

    payload = path.read_bytes()
    checkpoint_sha = sha256(payload)
    training_model = load_module(training_root / "shared/history_velocity.py", "_sysu219_history_velocity_export")
    estimator = training_model.load_estimator(payload, device="cpu")
    if any(not torch.isfinite(p).all() for p in estimator.state_dict().values()):
        raise ValueError("The estimator checkpoint contains nonfinite parameters or buffers.")

    input_shape = (1, HISTORY_FRAMES, HISTORY_WIDTH)
    graph_bytes = io.BytesIO()
    rng = np.random.default_rng(219)
    max_error = 0.0
    with torch.inference_mode():
        torch.onnx.export(estimator, (torch.zeros(input_shape, dtype=torch.float32),), graph_bytes,
                          input_names=["history"], output_names=["velocity"], opset_version=13, dynamo=False)
        model = onnx.load_model_from_string(graph_bytes.getvalue())
        if model.ir_version > 8:
            raise ValueError("Estimator graph is too new for the deployed ONNX Runtime.")
        oracle = ReferenceEvaluator(model)
        for scale in (0.0, 0.1, 1.0, 3.0):
            history = rng.normal(0.0, scale, input_shape).astype(np.float32)
            history[:, :, 26] = -1.0
            expected = estimator(torch.from_numpy(history)).numpy()
            actual = oracle.run(["velocity"], {"history": history})[0]
            if actual.shape != (1, 2) or actual.dtype != np.float32 or not np.isfinite(actual).all():
                raise ValueError("Estimator must return a finite float32 tensor of shape [1, 2].")
            np.testing.assert_allclose(actual, expected, rtol=2e-5, atol=2e-5)
            max_error = max(max_error, float(np.abs(actual - expected).max()))
    return bundle_files(model, path, checkpoint_sha, estimator_contract(), max_error, onnx)


def publish_models(output, models, exporter):
    history_name = MODEL_NAMES[HISTORY_POLICY_ID]
    estimator_name = MODEL_NAMES[ESTIMATOR_ID]
    existing_pair = output / f"{history_name}.json"
    if estimator_name in models and history_name not in models and existing_pair.is_file():
        existing = json.loads(existing_pair.read_text(encoding="utf-8"))
        estimator = models[estimator_name][1]
        if existing.get("history_estimator_onnx_sha256") != estimator["onnx_sha256"]:
            raise ValueError("This output folder already contains a history actor paired with another estimator. "
                             "Export the new matched pair or select another output folder.")
    output.mkdir(parents=True, exist_ok=True)
    for name, (data, manifest) in models.items():
        exporter.atomic_write(output / f"{name}.onnx", data)
        exporter.atomic_write(output / f"{name}.json", (json.dumps(manifest, indent=2) + "\n").encode())
        print(f"{output / (name + '.onnx')}  sha256={manifest['onnx_sha256']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--actor", type=Path, help="Archived baseline or history PPO checkpoint, with its params/.")
    parser.add_argument("--estimator", type=Path, help="Archived supervised estimation checkpoint.")
    parser.add_argument("--slot", type=int, choices=(4,), help="Export a slow-walk InEKF baseline to Hybrid key 4.")
    parser.add_argument("--training-root", type=Path, default=Path.home() / "sysu219_mpc_ppo_training",
                        help="Local copy of the SYSU219 training repository.")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[1] / "model",
                        help="Deployment model folder. Defaults to the controller's model directory.")
    args = parser.parse_args()
    if args.actor is None and args.estimator is None:
        parser.error("at least one of --actor or --estimator is required")
    if args.slot is not None and args.actor is None:
        parser.error("--slot requires --actor")

    import onnx
    import torch
    import yaml

    exporter = load_module(args.training_root / "ubuntu/training/export_mpc_policy.py", "_sysu219_actor_export")
    models = {}
    estimator_manifest = None
    if args.estimator:
        estimator = export_estimator(args.estimator, args.training_root, torch, onnx)
        estimator_manifest = estimator[1]
        models[MODEL_NAMES[ESTIMATOR_ID]] = estimator
    if args.actor:
        data, manifest = export_actor(args.actor, exporter, torch, onnx, yaml, estimator_manifest)
        contract_id = manifest["contract"]["id"]
        name = MODEL_NAMES[contract_id]
        if args.slot is not None:
            if contract_id != ODOMETRY_POLICY_ID:
                parser.error("--slot requires a slow-walk InEKF baseline")
            name = f"pure_hybrid_gait_key{args.slot}"
            manifest["keyboard_slot"] = args.slot
        models[name] = data, manifest
    publish_models(args.output_dir, models, exporter)


if __name__ == "__main__":
    main()
