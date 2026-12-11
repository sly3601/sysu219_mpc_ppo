#!/usr/bin/env python3
"""Convert SYSU219 slow-walk training checkpoints to checked ROS 2 ONNX models on CPU."""

import argparse
import hashlib
import importlib.util
import io
import json
import math
from pathlib import Path
import sys


ODOMETRY_POLICY_ID = "sysu219.pure_hybrid_gait76.slow_walk.v1"
HISTORY_POLICY_ID = "sysu219.pure_hybrid_gait76.slow_walk_history_velocity.v1"
ESTIMATOR_ID = "sysu219.history_velocity49x30.slow_walk.v1"
OMNI_WALK_POLICY_ID = "sysu219.omni_walk.wtw_history49x30.v1"
LOW_FRICTION_WTW_POLICY_ID = "sysu219.omni_walk.wtw_history49x30.low_friction.v1"
GENTLE_STOP_POLICY_ID = "sysu219.pure_hybrid_gait76.inekf_low_speed_walk.v1"
DIAGONAL_STAND_POLICY_ID = "sysu219.pure_hybrid_gait76.fixedstand_standard_trot.v1"
LEVEL_DIAGONAL_STAND_POLICY_ID = "sysu219.pure_hybrid_gait76.fixedstand_standard_trot.v2"
EXPERIENCE_DIAGONAL_POLICY_ID = "sysu219.pure_hybrid_gait76.fixedstand_standard_trot.v3"
DIAGONAL_HISTORY_POLICY_ID = "sysu219.pure_hybrid_diagonal.history6.no_trim.v1"
LEVEL_DIAGONAL_POLICY_IDS = (LEVEL_DIAGONAL_STAND_POLICY_ID, DIAGONAL_HISTORY_POLICY_ID)
DIAGONAL_STAND_POLICY_IDS = (DIAGONAL_STAND_POLICY_ID, *LEVEL_DIAGONAL_POLICY_IDS)
MODEL_NAMES = {
    ODOMETRY_POLICY_ID: "pure_slow_walk_ppo",
    HISTORY_POLICY_ID: "pure_history_slow_walk_ppo",
    ESTIMATOR_ID: "slow_walk_history_velocity_estimator",
}
JOINTS = [f"{leg}_{kind}_joint" for kind in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")]
BOUNDS = {".*_hip_joint": [-0.638, 0.748], ".*_thigh_joint": [-0.623, 1.65], ".*_calf_joint": [-2.322, -0.888]}
Q0 = [0.0] * 4 + [0.9] * 4 + [-1.53] * 2 + [-1.3] * 2
LEVEL_Q0 = (
    [0.0] * 4
    + [0.899420240848] * 2 + [0.992370954531] * 2
    + [-1.453994486517] * 2 + [-1.380859671511] * 2
)
POLICY_TERMS = [
    "base_ang_vel", "projected_gravity", "velocity_commands", "joint_pos", "joint_vel",
    "actions", "local_gait_reference", "odometry_linear_velocity", "pitch_target", "standing_yaw_error",
]
POLICY_WIDTH = 76
DIAGONAL_HISTORY_FRAMES = 6
DIAGONAL_HISTORY_FIELDS = (
    ("relative_joint_position_rad", 12), ("relative_joint_velocity_rad_s", 12),
    ("projected_gravity_body", 3), ("body_angular_velocity_rad_s", 3),
    ("previous_host_target_minus_measured_joint_position_rad", 12),
    ("body_origin_specific_force_m_s2", 3),
)
DIAGONAL_HISTORY_FRAME_WIDTH = sum(width for _, width in DIAGONAL_HISTORY_FIELDS)
HISTORY_FRAMES = 30
HISTORY_WIDTH = 49
POLICY_PERIOD_S = 0.020
VELOCITY_ALPHA = 0.6726238018


def canonical_json(value):
    return json.dumps(value, separators=(",", ":"), sort_keys=True)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def actor_contract(contract_id, *, hold_swing_apex=True, diagonal_pitch_target_rad=0.0):
    history = contract_id == HISTORY_POLICY_ID
    contract = {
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
    if contract_id == GENTLE_STOP_POLICY_ID:
        contract.update(
            command_abs_limits=[0.30, 0.25, 0.30],
            forward_only=False,
            period_s=1.0,
            stance_s=0.78,
            swing_s=0.22,
            phase_bias_s=[0.5, 0.0, 0.25, 0.75],
            gait_reference_command_filter_tau_s=0.0,
            gait_reference_axis_speed=[1.0, 1.0, 0.35],
            gait_reference_swing_apex_hold_s=POLICY_PERIOD_S if hold_swing_apex else 0.0,
            gait_reference_swing_lift_scale="sqrt of activity latched at lift-off",
            pitch_target_rad=math.radians(-3.4),
            heading_target="first post-entry heading plus integrated effective yaw rate",
            gentle_stop={
                "zero_command": "all three operator axes equal zero",
                "min_duration_s": 0.36,
                "max_duration_s": 1.40,
                "duration": "ceil to policy ticks with linear max-normalized-axis speed interpolation",
                "curve": "quintic remaining fraction",
                "first_sample": "one policy tick into stop",
                "allow_liftoff": "at least one swing remains before stop ends",
            },
        )
    elif contract_id in DIAGONAL_STAND_POLICY_IDS:
        contract.update(
            command_abs_limits=[0.20, 0.20, 0.30],
            planar_command_norm_limit_m_s=0.20,
            forward_only=False,
            period_s=0.650,
            stance_s=0.325,
            swing_s=0.325,
            phase_bias_s=[0.0, 0.325, 0.325, 0.0],
            gait_reference_swing_apex_hold_s=0.0,
            gait_reference_swing_lift_scale="binary per-leg activity latched at lift-off",
            pitch_target_rad=diagonal_pitch_target_rad,
            heading_target="first post-entry IMU heading plus integrated raw yaw rate",
            stop_at_zero="finish active swing; zero clock, nominal feet and zero foot velocities after contact",
        )
        if contract_id in LEVEL_DIAGONAL_POLICY_IDS:
            contract.update(q0_rad=LEVEL_Q0, period_s=0.990, stance_s=0.660, swing_s=0.330,
                            phase_bias_s=[0.0, 0.495, 0.495, 0.0], pitch_target_rad=0.0)
        del contract["gait_reference_command_slew_m_s2"], contract["gait_reference_full_activity_speed_m_s"]
    if contract_id == DIAGONAL_HISTORY_POLICY_ID:
        contract.update(
            observation_width=POLICY_WIDTH + DIAGONAL_HISTORY_FRAMES * DIAGONAL_HISTORY_FRAME_WIDTH,
            observation_terms=[*POLICY_TERMS, "diagonal_history"],
            base_observation_width=POLICY_WIDTH,
            history={
                "frames": DIAGONAL_HISTORY_FRAMES,
                "frame_width": DIAGONAL_HISTORY_FRAME_WIDTH,
                "order": "oldest to newest",
                "reset": "repeat first frame with zero joint tracking error",
                "frame_fields": DIAGONAL_HISTORY_FIELDS,
            },
            attitude_trim_enabled=False,
        )
    return contract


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


def omni_walk_contract(contract_id=OMNI_WALK_POLICY_ID):
    if contract_id not in (OMNI_WALK_POLICY_ID, LOW_FRICTION_WTW_POLICY_ID):
        raise ValueError("Hybrid key 3 requires a supported WTW actor with an embedded history estimator.")
    contract = {
        "id": contract_id,
        "input": {"name": "history", "shape": [1, HISTORY_FRAMES, HISTORY_WIDTH], "dtype": "float32"},
        "output": {"name": "actions", "shape": [1, len(JOINTS)], "dtype": "float32"},
        "policy_period_s": POLICY_PERIOD_S,
        "controller_period_s": 0.004,
        "history_order": "oldest to newest",
        "history_reset": "fill all frames with first sample",
        "actor_joint_order": JOINTS,
        "frame_fields": [
            ["joint_position_rad", 12], ["joint_velocity_rad_s", 12], ["projected_gravity_body", 3],
            ["body_angular_velocity_rad_s", 3], ["previous_sent_joint_position_rad", 12],
            ["policy_command_vx_vy_yaw_rate", 3], ["stance_or_swing_progress", 4],
        ],
        "first_previous_target": "first observed joint position",
        "estimated_features": ["body_vx_m_s", "body_vy_m_s", "body_vz_m_s", "effective_dynamic_foot_friction"],
        "command_abs_limits": [0.30, 0.25, 0.30],
        "period_s": 1.5,
        "stance_s": 1.175,
        "swing_s": 0.325,
        "phase_leg_order": ["FR", "FL", "RR", "RL"],
        "phase_bias_s": [0.75, 0.0, 0.375, 1.125],
        "entry_cycle": 0.5,
        "phase_advances_at_zero_command": True,
        "training_pitch_target_rad": math.radians(-3.4),
        "q0_rad": Q0,
        "action_scale_rad": 0.25,
        "kp": [260.0] * 12,
        "kd": [3.8] * 12,
        "joint_bounds_by_type_rad": list(BOUNDS.values()),
        "entry_duration_s": 0.5,
        "target_smoothing_each_tau_s": 0.01,
    }
    if contract_id == LOW_FRICTION_WTW_POLICY_ID:
        contract.update(
            period_s=1.0,
            stance_s=0.78,
            swing_s=0.22,
            phase_bias_s=[0.5, 0.0, 0.25, 0.75],
            phase_activity={
                "reference_initial": [0.0, 0.0, 0.0],
                "reference_slew_per_tick": 0.009,
                "full_activity_speed_m_s": 0.10,
                "yaw_weight_m": 0.35,
                "curve": "smoothstep",
            },
        )
        contract["frame_fields"][-1][0] = "activity_scaled_stance_or_swing_progress"
    return contract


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


def validate_direct_inekf_actor_params(params, agent, env, contract):
    playback = json.loads((params / "playback_inputs.json").read_text(encoding="utf-8"))
    if playback["policy_contract"] != contract["id"]:
        raise ValueError("The playback archive and checkpoint declare different InEKF contracts.")
    if (agent["actor"]["class_name"] != "MLPModel" or agent["algorithm"]["class_name"] != "PPO"
            or list(map(int, agent["actor"]["hidden_dims"])) != [128, 128, 128]):
        raise ValueError("Expected the direct InEKF PPO actor.")
    terms = env["observations"]["policy"]
    expected_functions = [
        "base_angular_velocity", "gravity_projection", "generated_commands",
        "relative_joint_position", "relative_joint_velocity", "last_action", "local_gait_reference",
        "odometry_linear_velocity", "pitch_target", "standing_yaw_error",
    ]
    if (terms["concatenate_terms"] != "true" or terms["history_length"] != "null"
            or terms["velocity_commands"]["params"] != {"command_name": "base_velocity"}
            or [terms[name]["func"].rsplit(":", 1)[-1] for name in POLICY_TERMS] != expected_functions
            or any(terms[name]["history_length"] != "0" or terms[name]["modifiers"] != "null"
                   for name in POLICY_TERMS)):
        raise ValueError("The direct InEKF actor expects the archived 76 base observation functions.")
    return playback["environment"]["commands"]["base_velocity"]


def validate_gentle_stop_params(params, agent, env, contract):
    playback_command = validate_direct_inekf_actor_params(params, agent, env, contract)
    command = env["commands"]["base_velocity"]
    cosine_profile = contract["gait_reference_swing_apex_hold_s"] == 0.0
    if playback_command.get("gait_key9_swing_tracking", False) is not cosine_profile:
        raise ValueError("The InEKF environment and playback archive declare different swing profiles.")
    enabled = ("omni_walking", "low_friction_walking", "gait_low_speed_scaling", "gait_gentle_stop")
    disabled = ("standard_trot", "free_swing", "feature_swing", "buffered_operator",
                "odometry_hold_feedback", "fixedstand_cycle_motion", "pure_lateral_motion")
    if (not all(command[name] == "true" for name in enabled)
            or not all(command[name] == "false" for name in disabled)
            or list(map(float, command["omni_velocity_limits"])) != contract["command_abs_limits"]
            or float(command["gait_swing_time_s"]) != contract["swing_s"]
            or float(command["gait_swing_height_m"]) != contract["gait_reference_swing_height_m"]
            or float(command["gait_minimum_swing_height_m"]) != contract["gait_reference_swing_height_m"]
            or float(command["odometry_period_s"]) != contract["controller_period_s"]
            or float(command["odometry_policy_filter_tau_s"]) != 0.0
            or float(command["policy_y_velocity_scale"]) != 1.0):
        raise ValueError("The InEKF archive does not match the 1 s omnidirectional gentle-stop recipe.")


def validate_diagonal_stand_params(params, agent, env, contract):
    playback_command = validate_direct_inekf_actor_params(params, agent, env, contract)
    command = env["commands"]["base_velocity"]
    enabled = ("standard_trot", "standard_trot_stop_at_zero", "standard_trot_follow_planar_commands",
               "standard_trot_axis_commands", "nominal_fixstand_footholds")
    disabled = ("walking", "single_leg_walk", "omni_walking", "low_friction_walking", "gait_low_speed_scaling",
                "gait_gentle_stop", "free_swing", "feature_swing", "buffered_operator", "odometry_hold_feedback",
                "fixedstand_cycle_motion", "pure_lateral_motion")
    required = {
        "gait_stance_time_s": contract["stance_s"],
        "gait_swing_time_s": contract["swing_s"],
        "gait_swing_height_m": contract["gait_reference_swing_height_m"],
        "gait_minimum_swing_height_m": 0.0,
        "odometry_period_s": contract["controller_period_s"],
        "odometry_velocity_filter_cutoff_hz": 10.0,
        "odometry_policy_filter_tau_s": 0.0,
        "policy_y_velocity_scale": 1.0,
    }
    playback_pitch_rad = playback_command.get("fixed_pitch_target_rad")
    if playback_pitch_rad is None:
        playback_pitch_rad = 0.0
    if (not all(command[name] == "true" and playback_command[name] is True for name in enabled)
            or not all(command[name] == "false" and playback_command[name] is False for name in disabled)
            or any(float(command[name]) != value or playback_command[name] != value for name, value in required.items())
            or type(playback_pitch_rad) not in (int, float)
            or playback_pitch_rad != contract["pitch_target_rad"]
            or playback_command["standing_pitch_range_rad"] != [0.0, 0.0]
            or float(command["omni_velocity_limits"][2]) != contract["command_abs_limits"][2]
            or playback_command["omni_velocity_limits"][2] != contract["command_abs_limits"][2]):
        raise ValueError("The InEKF archive does not match the stop-at-zero diagonal trot recipe.")


def validate_diagonal_history_params(params, env):
    snapshot = json.loads((params / "playback_inputs.json").read_text(encoding="utf-8"))["environment"]
    yaml_history = env["observations"]["policy"]["diagonal_history"]
    json_history = snapshot["observations"]["policy"]["diagonal_history"]
    func = ("isaaclab_tasks.manager_based.locomotion.velocity.config.sysu219."
            "diagonal_history_observation:diagonal_history_frame")
    if (yaml_history["func"] != func or json_history["func"] != func
            or int(yaml_history["history_length"]) != DIAGONAL_HISTORY_FRAMES
            or json_history["history_length"] != DIAGONAL_HISTORY_FRAMES
            or yaml_history["flatten_history_dim"] != "true" or json_history["flatten_history_dim"] is not True
            or yaml_history["params"] != {} or json_history["params"] != {}
            or any(yaml_history[field] != "null" or json_history[field] is not None
                   for field in ("modifiers", "noise", "clip", "scale"))):
        raise ValueError("Diagonal history must append six native, unmodified observation frames.")
    json_action = snapshot["actions"]["joint_pos"]
    if (env["actions"]["joint_pos"]["attitude_trim_enabled"] != "false"
            or json_action["attitude_trim_enabled"] is not False
            or json_action["phase_gain_stance_kp_scale"] != 1.0
            or json_action["phase_gain_swing_scale"] != 1.0):
        raise ValueError("Diagonal history requires attitude trim and phase-dependent gain increases to be off.")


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
    expected_order = [*POLICY_TERMS, "diagonal_history"] if contract_id == DIAGONAL_HISTORY_POLICY_ID else POLICY_TERMS
    if ordered != expected_order or any(terms[key][field] != "null" for key in ordered for field in ("clip", "scale")):
        raise ValueError(f"Unexpected slow-walk observation order or preprocessing: {ordered}")
    command = env["commands"]["base_velocity"]
    key9_swing = command.get("gait_key9_swing_tracking", "false")
    if contract_id == GENTLE_STOP_POLICY_ID and key9_swing not in ("true", "false"):
        raise ValueError("The archived InEKF swing-profile flag must be boolean.")
    diagonal_pitch_rad = 0.0
    if contract_id in DIAGONAL_STAND_POLICY_IDS:
        fixed_pitch_rad = command.get("fixed_pitch_target_rad", "null")
        if fixed_pitch_rad != "null":
            diagonal_pitch_rad = float(fixed_pitch_rad)
        allowed_pitch = (0.0,) if contract_id in LEVEL_DIAGONAL_POLICY_IDS else (0.0, math.radians(-3.4))
        if diagonal_pitch_rad not in allowed_pitch:
            raise ValueError(f"Unexpected fixed pitch for {contract_id}: {diagonal_pitch_rad} rad.")
    contract = actor_contract(contract_id, hold_swing_apex=key9_swing != "true",
                              diagonal_pitch_target_rad=diagonal_pitch_rad)
    # Diagonal snapshots retain the zero-valued standing range when the fixed target overrides it.
    range_pitch_rad = 0.0 if contract_id in DIAGONAL_STAND_POLICY_IDS else contract["pitch_target_rad"]
    required_flags = ("fixedstand_pitch", "fixedstand_heading")
    if contract_id not in DIAGONAL_STAND_POLICY_IDS:
        required_flags += ("walking", "single_leg_walk")
    if (any(command[field] != "true" for field in required_flags)
            or not command["class_type"].endswith("hybrid_gait_env_cfg:HybridTrotCommand")
            or float(command["gait_stance_time_s"]) != contract["stance_s"]
            or float(command["odometry_velocity_filter_cutoff_hz"]) != 10.0
            or list(map(float, command["standing_pitch_range_rad"])) != [range_pitch_rad] * 2):
        raise ValueError("Unexpected slow-walk timing, target pitch, or 10 Hz velocity settings.")
    if contract_id == GENTLE_STOP_POLICY_ID:
        validate_gentle_stop_params(params, agent, env, contract)
    elif contract_id in DIAGONAL_STAND_POLICY_IDS:
        validate_diagonal_stand_params(params, agent, env, contract)
    if contract_id == DIAGONAL_HISTORY_POLICY_ID:
        validate_diagonal_history_params(params, env)
    robot = env["scene"]["robot"]
    q0 = [float(robot["init_state"]["joint_pos"][joint]) for joint in JOINTS]
    if contract_id in LEVEL_DIAGONAL_POLICY_IDS:
        matches_nominal = all(math.isclose(actual, expected, rel_tol=0.0, abs_tol=1e-10)
                              for actual, expected in zip(q0, contract["q0_rad"]))
    else:
        matches_nominal = q0 == contract["q0_rad"]
    if not matches_nominal:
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
    posture_bias_m = float(command.get("gait_support_posture_bias_m", 0))
    stance_kp_scale = float(action.get("phase_gain_stance_kp_scale", 1))
    phase_safe = command.get("standard_trot_phase_safe_transition", "false")
    if phase_safe not in ("true", "false"):
        raise ValueError("The archived phase-safe transition flag must be boolean.")
    if contract_id == DIAGONAL_HISTORY_POLICY_ID:
        if (posture_bias_m != 0.035 or stance_kp_scale != 1.0 or phase_safe != "false"
                or float(action["phase_gain_transition_s"]) != 0.04
                or float(action["phase_gain_swing_scale"]) != 1.0
                or command["standard_trot_stop_recovery"] != "false"):
            raise ValueError("The history actor does not match the supported no-trim experience profile.")
        contract.update(
            training_contract_id=contract_id,
            support_posture_bias_m=posture_bias_m,
            support_posture_rate_limit_m_s=0.12,
            full_stance_kp_scale=stance_kp_scale,
            full_stance_transition_s=0.04,
        )
    elif posture_bias_m != 0.0 or stance_kp_scale != 1.0:
        gain_range = list(map(float, action["attitude_trim_gain_range"]))
        supported_stance_kp = stance_kp_scale == 1.15 or (
            stance_kp_scale == 1.0 and gain_range == [0.0, 1.5] and phase_safe == "false"
        )
        if (contract_id != LEVEL_DIAGONAL_STAND_POLICY_ID or posture_bias_m != 0.035
                or not supported_stance_kp
                or float(action["phase_gain_transition_s"]) != 0.04
                or float(action["phase_gain_swing_scale"]) != 1.0
                or action["attitude_trim_enabled"] != "true"
                or gain_range not in ([0.0, 1.0], [0.0, 1.5])
                or command["standard_trot_stop_recovery"] != "false"):
            raise ValueError("The experience actor does not match the supported v3 deployment profile.")
        contract.update(
            id=EXPERIENCE_DIAGONAL_POLICY_ID,
            training_contract_id=contract_id,
            support_posture_bias_m=posture_bias_m,
            support_posture_rate_limit_m_s=0.12,
            full_stance_kp_scale=stance_kp_scale,
            full_stance_transition_s=0.04,
            attitude_trim_training_gain_range=gain_range,
        )
        if phase_safe == "true":
            contract["phase_safe_transitions"] = True
    elif phase_safe == "true":
        raise ValueError("Phase-safe transitions require the v3 experience deployment profile.")
    return contract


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


def check_diagonal_history_numerics(model, state, torch):
    import numpy as np
    from onnx.reference import ReferenceEvaluator

    runtime = ReferenceEvaluator(model)
    rng = np.random.default_rng(219)
    max_error = 0.0
    for command in ((0.0, 0.0, 0.0), (0.18, 0.0, 0.0), (0.0, -0.18, 0.0), (0.0, 0.0, 0.25)):
        current = rng.normal(0.0, 0.1, POLICY_WIDTH).astype(np.float32)
        current[5] = -1.0
        current[6:9] = command
        history = rng.normal(0.0, 0.1, (DIAGONAL_HISTORY_FRAMES, DIAGONAL_HISTORY_FRAME_WIDTH)).astype(np.float32)
        history[:, 24:27] = [0.0, 0.0, -1.0]
        history[:, 42:45] += [0.0, 0.0, 9.81]
        if command == (0.0, 0.0, 0.0):
            current.fill(0.0)
            current[5] = -1.0
            history.fill(0.0)
            history[:, 26] = -1.0
            history[:, 44] = 9.81
        else:
            history[-1, :24] = current[9:33]
            history[-1, 27:30] = current[:3]
        obs = np.concatenate((current, history.flatten()))[None, :]
        expected = torch.from_numpy(obs)
        for layer in (0, 2, 4, 6):
            expected = torch.nn.functional.linear(expected, state[f"mlp.{layer}.weight"], state[f"mlp.{layer}.bias"])
            if layer != 6:
                expected = torch.nn.functional.elu(expected)
        actual = runtime.run(["actions"], {"obs": obs})[0]
        if actual.shape != (1, len(JOINTS)) or actual.dtype != np.float32 or not np.isfinite(actual).all():
            raise ValueError("Diagonal history actor must return finite float32 actions of shape [1, 12].")
        np.testing.assert_allclose(actual, expected.numpy(), rtol=2e-5, atol=2e-5)
        max_error = max(max_error, float(np.abs(actual - expected.numpy()).max()))
    return max_error


def export_actor(path, exporter, torch, onnx, yaml, estimator_manifest, *, key3=False):
    checkpoint, checkpoint_sha = read_checkpoint(path, torch)
    infos = checkpoint.get("infos") or {}
    contract_id = infos.get("sysu219_policy_contract")
    supported = (GENTLE_STOP_POLICY_ID, *DIAGONAL_STAND_POLICY_IDS) if key3 else (ODOMETRY_POLICY_ID, HISTORY_POLICY_ID)
    if contract_id not in supported:
        raise ValueError(f"Checkpoint does not declare a supported slow-walk policy: {contract_id!r}")
    contract = validate_actor_params(path, contract_id, yaml)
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
    width = contract["observation_width"]
    diagonal_history = contract_id == DIAGONAL_HISTORY_POLICY_ID
    model = exporter.create_graph(state, width, reference_start=POLICY_WIDTH if diagonal_history else 45)
    with torch.inference_mode():
        max_error = exporter.check_numerics(model, state, width, gravity_z_index=5)
        if diagonal_history:
            max_error = max(max_error, check_diagonal_history_numerics(model, state, torch))
    return bundle_files(model, path, checkpoint_sha, contract, max_error, onnx,
                        additional_metadata=extra)


def validate_omni_walk_params(path, contract, yaml):
    params = path.parent / "params"
    playback = json.loads((params / "playback_inputs.json").read_text(encoding="utf-8"))
    if (playback["policy_contract"] != contract["id"]
            or (params / "policy_contract.txt").read_text(encoding="utf-8").strip() != contract["id"]):
        raise ValueError("The archived playback parameters and checkpoint do not declare the same WTW policy.")
    env = playback["environment"]
    command = env["commands"]["base_velocity"]
    policy = env["observations"]["policy"]
    low_friction = contract["id"] == LOW_FRICTION_WTW_POLICY_ID
    if (not all(command[key] for key in ("walking", "omni_walking", "single_leg_walk"))
            or command.get("low_friction_walking", False) != low_friction
            or command["omni_velocity_limits"] != contract["command_abs_limits"]
            or command["gait_stance_time_s"] != contract["stance_s"]
            or (low_friction and command["gait_swing_time_s"] != contract["swing_s"])
            or command["standing_pitch_range_rad"] != [contract["training_pitch_target_rad"]] * 2
            or command["odometry_hold_feedback"]
            or any(policy[key] is not None for key in ("base_lin_vel", "odometry_linear_velocity", "odometry_position_delta"))):
        raise ValueError("The WTW archive does not match the omnidirectional odometry-free input contract.")
    action = env["actions"]["joint_pos"]
    robot = env["scene"]["robot"]
    motor = robot["actuators"]["base_legs"]
    q0 = robot["init_state"]["joint_pos"]
    if (not math.isclose(env["decimation"] * env["sim"]["dt"], contract["policy_period_s"], abs_tol=1e-9)
            or action["controller_period_s"] != contract["controller_period_s"]
            or action["entry_duration"] != contract["entry_duration_s"]
            or action["scale"] != contract["action_scale_rad"]
            or not action["smooth_targets"] or not action["use_default_offset"]
            or not action["class_type"].endswith("pure_actuator:PureGaitJointPositionAction")
            or not motor["class_type"].endswith("pure_actuator:PureGaitMotor")
            or action["clip"] != BOUNDS or [q0[joint] for joint in JOINTS] != contract["q0_rad"]
            or action["entry_stiffness"] != contract["kp"][0]
            or action["entry_damping"] != contract["kd"][0]
            or any((motor["stiffness"][pattern], motor["damping"][pattern]) != (260.0, 3.8) for pattern in BOUNDS)):
        raise ValueError("WTW policy control timing, target processing, or gains differ from the ROS 2 contract.")
    agent = yaml.safe_load((params / "agent.yaml").read_text(encoding="utf-8"))
    if (agent["algorithm"]["class_name"] != "wtw_history_ppo:WalkTheseWaysPPO"
            or agent["actor"]["obs_normalization"] or agent["clip_actions"] is not None):
        raise ValueError("Unexpected WTW trainer, observation normalization, or action clipping.")
    return agent["actor"]["distribution_cfg"]


def wtw_fixture_motion(contract, ticks, command, np):
    """Generate command and phase histories for a numerical export check."""
    commands = np.tile(command, (ticks, 1))
    period_ms = round(1000 * contract["period_s"])
    stance_ms = round(1000 * contract["stance_s"])
    step_ms = round(1000 * contract["policy_period_s"])
    offsets = np.rint(1000 * np.array(contract["phase_bias_s"], dtype=np.float64)).astype(np.int64)
    phase_ms = (period_ms // 2 + step_ms * np.arange(ticks)[:, None] - offsets) % period_ms
    phase = np.where(phase_ms < stance_ms, phase_ms / stance_ms, (phase_ms - stance_ms) / (period_ms - stance_ms))
    if "phase_activity" in contract:
        cfg = contract["phase_activity"]
        commands[-8:] = 0.0
        reference = np.array(cfg["reference_initial"])
        activity = np.zeros(ticks)
        slew = cfg["reference_slew_per_tick"]
        for i in range(1, ticks):
            reference += np.clip(commands[i] - reference, -slew, slew)
            speed = math.hypot(math.hypot(*reference[:2]), cfg["yaw_weight_m"] * reference[2])
            ratio = min(1.0, speed / cfg["full_activity_speed_m_s"])
            activity[i] = ratio**2 * (3.0 - 2.0 * ratio)
        phase *= activity[:, None]
    return commands, phase


def export_omni_walk_actor(path, training_root, torch, onnx, yaml):
    import numpy as np
    from onnx.reference import ReferenceEvaluator
    from tensordict import TensorDict

    checkpoint, checkpoint_sha = read_checkpoint(path, torch)
    infos = checkpoint.get("infos") or {}
    if infos.get("sysu219_history_estimator_online") is not True:
        raise ValueError("Hybrid key 3 requires an omni-walk WTW actor with an embedded history estimator.")
    contract = omni_walk_contract(infos.get("sysu219_policy_contract"))
    distribution_cfg = validate_omni_walk_params(path, contract, yaml)
    sys.path[:0] = [str(training_root / "shared"), str(training_root / "ubuntu/training/rsl_rl")]
    wtw = load_module(training_root / "shared/wtw_history_ppo.py", "_sysu219_wtw_export")
    input_shape = tuple(contract["input"]["shape"])
    output_shape = tuple(contract["output"]["shape"])
    state = checkpoint["actor_state_dict"]
    if any(not isinstance(value, torch.Tensor) or value.dtype != torch.float32
           or not torch.isfinite(value).all() for value in state.values()):
        raise ValueError("The WTW actor checkpoint must contain finite float32 weights.")
    with torch.inference_mode():
        dummy = torch.zeros(input_shape, dtype=torch.float32)
        observations = TensorDict({"policy": dummy.flatten(1)}, batch_size=[input_shape[0]])
        actor = wtw.WalkTheseWaysActor(observations, {"actor": ["policy"]}, output_shape[1], distribution_cfg)
        actor.load_state_dict(state, strict=True)
        actor.eval()
        combined = actor.as_onnx().eval()
        graph_bytes = io.BytesIO()
        torch.onnx.export(combined, combined.get_dummy_inputs(), graph_bytes, input_names=combined.input_names,
                          output_names=combined.output_names, opset_version=13, dynamo=False)
        model = onnx.load_model_from_string(graph_bytes.getvalue())
        if model.ir_version > 8:
            raise ValueError("WTW graph is too new for the deployed ONNX Runtime.")
        oracle = ReferenceEvaluator(model)
        rng = np.random.default_rng(219)
        max_error = 0.0
        commands = ((0, 0, 0), (0.3, 0, 0), (-0.3, 0, 0), (0, 0.25, 0), (0, -0.25, 0), (0.2, -0.2, 0.3))
        if "phase_activity" in contract:
            commands += ((0, 0, 0.30), (0, 0, -0.30))
        for command in commands:
            history = rng.normal(0.0, 0.1, input_shape).astype(np.float32)
            history[:, :, :12] += contract["q0_rad"]
            history[:, :, 26] = -1.0
            history[:, :, 30:42] = history[:, :, :12]
            history[:, :, 42:45], history[:, :, 45:49] = wtw_fixture_motion(contract, input_shape[1], command, np)
            observations["policy"] = torch.from_numpy(history).flatten(1)
            expected = actor(observations).numpy()
            actual = oracle.run(combined.output_names, {combined.input_names[0]: history})[0]
            if actual.shape != output_shape or actual.dtype != np.float32 or not np.isfinite(actual).all():
                raise ValueError("WTW actor must return a finite float32 tensor of shape [1, 12].")
            np.testing.assert_allclose(actual, expected, rtol=3e-5, atol=3e-5)
            max_error = max(max_error, float(np.abs(actual - expected).max()))
    return bundle_files(model, path, checkpoint_sha, contract, max_error, onnx)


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
    parser.add_argument("--actor", type=Path, help="Archived baseline, history, or WTW PPO checkpoint with its params/.")
    parser.add_argument("--estimator", type=Path, help="Archived supervised estimation checkpoint.")
    parser.add_argument("--slot", type=int, choices=(3, 4),
                        help="Export a diagonal-trot, gentle-stop or WTW actor to key 3, or the InEKF baseline to key 4.")
    parser.add_argument("--training-root", type=Path, default=Path.home() / "sysu219_mpc_ppo_training",
                        help="Local copy of the SYSU219 training repository.")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[1] / "model",
                        help="Deployment model folder. Defaults to the controller's model directory.")
    args = parser.parse_args()
    if args.actor is None and args.estimator is None:
        parser.error("at least one of --actor or --estimator is required")
    if args.slot is not None and args.actor is None:
        parser.error("--slot requires --actor")
    if args.slot == 3 and args.estimator is not None:
        parser.error("Key 3 does not use a separate history estimator")

    import onnx
    import torch
    import yaml

    exporter = load_module(args.training_root / "ubuntu/training/export_mpc_policy.py", "_sysu219_actor_export")
    if args.slot == 3:
        contract_id = (args.actor.parent / "params" / "policy_contract.txt").read_text(encoding="utf-8").strip()
        if contract_id in (GENTLE_STOP_POLICY_ID, *DIAGONAL_STAND_POLICY_IDS):
            data, manifest = export_actor(args.actor, exporter, torch, onnx, yaml, None, key3=True)
        else:
            data, manifest = export_omni_walk_actor(args.actor, args.training_root, torch, onnx, yaml)
        manifest["keyboard_slot"] = args.slot
        publish_models(args.output_dir, {"pure_hybrid_gait_key3": (data, manifest)}, exporter)
        return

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
