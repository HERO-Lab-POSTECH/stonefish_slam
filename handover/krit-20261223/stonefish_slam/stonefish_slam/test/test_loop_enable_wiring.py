"""`loop.enable` is the one loop-closure gate and the old NSSM search is gone (12-08).

core/loop_closure.py replaced the NSSM search (tracks/loop.md §9 in the krit work folder; operator
12-08: 「루프는 켜야하지 않겠나」, 「지울것들 지워도 돼」). One switch turns it on, on by default; the
NSSM code, its parameters and the old PCM queue are deleted, so no profile can bring them back.

Read through the AST like test_fft_roi_wiring.py: slam.py pulls rclpy, gtsam and cv_bridge in at
import time.
"""
import ast
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
GONE_PARAMS = ('nssm.enable', 'nssm.min_st_sep', 'nssm.min_points', 'nssm.max_translation', 'nssm.max_rotation',
               'nssm.source_frames', 'nssm.cov_samples', 'nssm.try_interval', 'pcm_queue_size', 'min_pcm',
               'slam_loop_along_sigma_scale', 'loop.method', 'loop.min_pcm')
LOOP_PARAMS = ('loop.enable', 'loop.source_frames', 'loop.try_interval', 'loop.confidence',
               'loop.pcm_window', 'loop.null_per_attempt', 'loop.covariance_scale', 'loop.dump_path')


def _tree(rel):
    return ast.parse((ROOT / rel).read_text(encoding='utf-8'), filename=rel)


def _string_args(tree, attr):
    return {n.args[0].value for n in ast.walk(tree)
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
            and n.func.attr == attr and n.args and isinstance(n.args[0], ast.Constant)}


def _defs(tree):
    return {n.name for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.ClassDef))}


def _yaml(rel):
    return yaml.safe_load((ROOT.parent / rel).read_text(encoding='utf-8'))['/**']['ros__parameters']


def test_loop_parameters_are_declared_and_read_and_the_nssm_ones_are_gone():
    tree = _tree('core/slam.py')
    declared, read = _string_args(tree, 'declare_parameter'), _string_args(tree, 'get_parameter')
    for p in LOOP_PARAMS:
        assert p in declared and p in read, p
    for p in GONE_PARAMS:
        assert p not in declared and p not in read, p


def test_the_nssm_search_and_its_pcm_queue_are_deleted():
    assert 'add_nonsequential_scan_matching' not in _defs(_tree('core/slam.py'))
    assert 'initialize_nonsequential_scan_matching' not in _defs(_tree('core/localization.py'))
    fg = _defs(_tree('core/factor_graph.py'))
    for name in ('add_loop_closure', 'verify_pcm', '_trim_nssm_queue', 'inflate_loop_cov'):
        assert name not in fg, name
    assert 'find_cliques' in fg and 'create_robust_full_noise_model' in fg   # the loop module uses both
    for rel in ('core/slam.py', 'core/localization.py', 'core/factor_graph.py'):
        assert 'nssm_' not in (ROOT / rel).read_text(encoding='utf-8'), rel


def test_the_module_is_built_only_under_loop_enable_in_slam_mode_and_called_once():
    tree = _tree('core/slam.py')
    ifs = [n for n in ast.walk(tree) if isinstance(n, ast.If)
           and any(isinstance(c, ast.Call) and isinstance(c.func, ast.Name) and c.func.id == 'LoopClosure'
                   for b in n.body for c in ast.walk(b))]
    assert len(ifs) == 1
    test = ast.dump(ifs[0].test)
    assert "'loop.enable'" in test and "'slam'" in test
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'on_keyframe']
    assert len(calls) == 1


def test_profiles_use_the_new_names_and_loop_closure_is_on_by_default():
    base = _yaml('config/slam.yaml')
    assert base['loop']['enable'] is True and base['loop']['try_interval'] == 1
    assert base['loop']['source_frames'] == 5 and base['loop']['pcm_window'] == 20
    assert 'min_pcm' not in base['loop']   # derived from the window and the confidence
    assert 'nssm' not in base and 'pcm_queue_size' not in base and 'min_pcm' not in base
    for rel in ('config/real_bag_overrides.yaml', 'config/v2_7_scenario_overrides.yaml',
                'config/sim_eval_fusion.yaml'):
        assert not [k for k in _yaml(rel) if k.startswith('nssm.') or k in GONE_PARAMS], rel
    assert _yaml('config/real_bag_overrides.yaml').get('loop.enable', True) is True
    assert _yaml('config/v2_7_scenario_overrides.yaml')['loop.enable'] is False
    launch = (ROOT.parent / 'launch/slam.launch.py').read_text(encoding='utf-8')
    assert "'nssm.enable'" not in launch and launch.count("'loop.enable': False") == 2


def test_the_camera_source_comes_with_the_loop_module_and_is_fed_before_each_attempt():
    """The camera is the loop module's second source (core/camera_loop_input.py): built only where the
    loop module is (and the dead reckoning gives the image attitude), handed to it, fed each keyframe's
    image right before on_keyframe — no switch of its own."""
    tree = _tree('core/slam.py')
    ifs = [n for n in ast.walk(tree) if isinstance(n, ast.If)
           and any(isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == 'create'
                   and isinstance(c.func.value, ast.Name) and c.func.value.id == 'CameraLoopInput'
                   for b in n.body for c in ast.walk(b))]
    assert len(ifs) == 1
    test = ast.dump(ifs[0].test)
    assert "attr='loop_closure'" in test and "'odometry'" in test
    body = ast.dump(ifs[0])
    assert "attr='attach_camera'" in body and "attr='recognition'" in body
    feeds = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'keyframe' and 'camera_loop' in ast.dump(n.func.value)]
    assert len(feeds) == 1
    src = (ROOT / 'core/slam.py').read_text(encoding='utf-8')
    assert src.index('self.camera_loop.keyframe(') < src.index('self.loop_closure.on_keyframe(')
    assert 'camera.enable' not in src and 'loop.camera.enable' not in src
    declared = {n.args[0].value for n in ast.walk(_tree('core/camera_loop_input.py'))   # d = node.declare_parameter
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'd'
                and n.args and isinstance(n.args[0], ast.Constant)}
    cam = _yaml('config/slam.yaml')['loop']['camera']
    for k in cam:
        assert f'loop.camera.{k}' in declared, k
    assert 'alpha' not in cam and cam['top_k'] == 5 and cam['vocabulary'] == ''   # alpha is derived
    assert cam['ground_sigma'] > 0 and cam['covariance_scale'] > 0
    # tracks/camera-loop.md §10.4: the scale split's term and the calibration recordings' null pool shipped with
    # the package ('' = config/camera_null_prior.npz). No loop tolerance: the evaluation's 1 m bound is not a run
    # gate (2026-12-19, krit tracks/sonar-main-code.md)
    assert cam['scale_sigma'] > 0 and 'tolerance' not in cam and cam['null_prior'] == ''
    assert 'loop.camera.tolerance' not in declared
    import numpy as np
    prior = np.load(ROOT.parent / 'config/camera_null_prior.npz')['null']
    assert prior.ndim == 1 and len(prior) >= 499 and np.issubdtype(prior.dtype, np.integer)
    import numpy as np
    voc = np.load(ROOT.parent / 'config/camera_vocabulary.npz')
    assert voc['words'].shape == (1024, 32) and voc['words'].dtype == np.uint8 and voc['idf'].shape == (1024,)
