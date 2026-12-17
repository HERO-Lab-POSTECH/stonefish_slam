"""config/slam.yaml loop.camera stereo keys — T7 of tracks/stereo-loop-module-design.md: every new key has a source
comment, the file's defaults are the ones the input declares, and the package ships no weights.
(U8, the new modules read no ground truth, is in test_no_ground_truth_in_estimation_path.py.)
"""
import ast
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'config' / 'slam.yaml'
STEREO_KEYS = ('method', 'stereo_cov_scale', 'stereo_time_offset', 'device', 'max_keypoints', 'detector_resize', 'torch_threads',
               'weights_dir')


def _camera_block():
    return yaml.safe_load(CONFIG.read_text(encoding='utf-8'))['/**']['ros__parameters']['loop']['camera']


def test_every_stereo_key_is_in_the_yaml_with_a_comment_that_says_what_it_is_or_where_it_comes_from():
    camera = _camera_block()
    lines = CONFIG.read_text(encoding='utf-8').splitlines()
    for key in STEREO_KEYS:
        assert key in camera, key
        at = [line for line in lines if line.startswith(f'        {key}:')]
        assert len(at) == 1, key
        comment = at[0].split('#', 1)[1] if '#' in at[0] else ''
        assert len(comment.strip()) >= 20, (key, at[0])


def test_the_yaml_defaults_are_the_defaults_the_input_declares():
    declared = {}
    tree = ast.parse((ROOT / 'stonefish_slam' / 'core' / 'camera_loop_input.py').read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'd' and len(node.args) >= 2
                and isinstance(node.args[0], ast.Constant) and str(node.args[0].value).startswith('loop.camera.')):
            declared[node.args[0].value.split('.', 2)[2]] = ast.literal_eval(node.args[1])
    camera = _camera_block()
    for key in STEREO_KEYS:
        assert camera[key] == declared[key], (key, camera[key], declared[key])
    assert camera['method'] == 'ground'        # D3 is undecided: the default changes nothing for existing runs


def test_the_package_ships_no_weights_and_no_vendored_feature_code():
    names = {p.name.lower() for p in ROOT.rglob('*')
             if p.is_file() and '.git' not in p.parts and '__pycache__' not in p.parts}
    assert not any(n.endswith(('.pth', '.pt', '.onnx', '.ckpt')) for n in names), sorted(names)
    assert 'superpoint.py' not in names and 'lightglue.py' not in names
