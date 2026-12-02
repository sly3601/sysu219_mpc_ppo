"""Validate the slow-walk artifacts before launching either controller."""

import hashlib
import json


POLICIES = {
    'slow_walk': (
        'pure_slow_walk_ppo',
        'sysu219.pure_hybrid_gait76.slow_walk.v1',
        '5f64036ebfc5a800e7d9bb7c153eb5a9109cde0953e32b54aa76aa4398567ff6',
    ),
    'history_slow_walk': (
        'pure_history_slow_walk_ppo',
        'sysu219.pure_hybrid_gait76.slow_walk_history_velocity.v1',
        '4dc53aa4fe27817b8d3442d481b0b8b1b6b795847fdeac95bb343277eb2189af',
    ),
}
ESTIMATOR = (
    'slow_walk_history_velocity_estimator',
    'sysu219.history_velocity49x30.slow_walk.v1',
    'a6a2bec07fcff664649457e98460066b193ae4101d3908be19aa2f184171d7c3',
)


def _verify(model_dir, spec):
    name, contract_id, contract_sha = spec
    model, manifest = model_dir / f'{name}.onnx', model_dir / f'{name}.json'
    try:
        info = json.loads(manifest.read_text(encoding='utf-8'))
        contract = info['contract']
        canonical = json.dumps(contract, separators=(',', ':'), sort_keys=True).encode()
        valid = (
            contract['id'] == contract_id
            and hashlib.sha256(canonical).hexdigest() == info['contract_sha256'] == contract_sha
            and hashlib.sha256(model.read_bytes()).hexdigest() == info['onnx_sha256']
        )
        checkpoint_sha = info['checkpoint_sha256']
        valid = valid and len(checkpoint_sha) == 64 and all(c in '0123456789abcdef' for c in checkpoint_sha)
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f'无法读取慢走模型和清单 {model}、{manifest}') from error
    if not valid:
        raise RuntimeError(f'慢走模型的契约、清单或校验和不一致 {model}')
    return info


def require_slow_walk_bundle(model_dir, kind):
    actor = _verify(model_dir, POLICIES[kind])
    estimator_present = any(
        (model_dir / (ESTIMATOR[0] + extension)).exists() for extension in ('.onnx', '.json')
    )
    if kind == 'history_slow_walk' or estimator_present:
        estimator = _verify(model_dir, ESTIMATOR)
        if kind == 'history_slow_walk' and (
            actor.get('history_estimator_sha256') != estimator['checkpoint_sha256']
            or actor.get('history_estimator_onnx_sha256') != estimator['onnx_sha256']
        ):
            raise RuntimeError('慢走策略与训练时的历史速度估计器不匹配')
