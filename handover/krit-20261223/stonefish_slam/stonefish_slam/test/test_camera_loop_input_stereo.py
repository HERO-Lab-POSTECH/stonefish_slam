"""core/camera_loop_input.py, loop.camera.method — U6 (create without torch / CUDA / weights) and U7 of tracks/stereo-
loop-module-design.md: the right image, the IMU and the two-image rule of the stereo method, and that the ground
method's image choice and subscriptions are what they were. Fake node, fake recognition, no ROS graph, no GPU.
"""
import sys
import types
from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

gtsam = pytest.importorskip('gtsam')
cv2 = pytest.importorskip('cv2')
pytest.importorskip('sensor_msgs')
pytest.importorskip('nav_msgs')
pytest.importorskip('rclpy')

K = np.array([[417.0, 0.0, 320.0], [0.0, 417.0, 240.0], [0.0, 0.0, 1.0]])
XYZ = [[0.30, -0.06, 0.0], [0.30, 0.06, 0.0]]
RPY = [[1.0472, 0.0, 1.571], [1.0472, 0.0, 1.571]]
LEFT_T, RIGHT_T, IMU_T = '/cam/left', '/cam/right', '/imu'


@pytest.fixture
def mods(load_module):
    vo = load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    load_module('stonefish_slam/core/camera_place_recognition.py', 'stonefish_slam.core.camera_place_recognition')
    load_module('stonefish_slam/core/camera_vo_input.py', 'stonefish_slam.core.camera_vo_input')
    load_module('stonefish_slam/core/stereo_registration.py', 'stonefish_slam.core.stereo_registration')
    load_module('stonefish_slam/core/stereo_camera_backend.py', 'stonefish_slam.core.stereo_camera_backend')
    load_module('stonefish_slam/core/learned_features.py', 'stonefish_slam.core.learned_features')
    return vo, load_module('stonefish_slam/core/camera_loop_input.py', 'camera_loop_input_under_test')


class _Param:
    def __init__(self, value):
        self.value = value


class _Node:
    """The SLAM node as the input sees it: parameters (a second declaration raises, as rclpy's), subscriptions."""

    def __init__(self, overrides=None, declared=None):
        from rclpy.exceptions import ParameterAlreadyDeclaredException
        self._exc = ParameterAlreadyDeclaredException
        self.params = {'loop.confidence': 0.99, 'odom_noise_density': [1.12e-3, 1.0e-3, 6.17e-3], **(declared or {})}
        self.overrides, self.subs, self.cbs, self.lines = overrides or {}, [], {}, []

    def declare_parameter(self, name, default):
        if name in self.params:
            raise self._exc(name)
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return _Param(self.params[name])

    def create_subscription(self, typ, topic, cb, qos, callback_group=None, event_callbacks=None):
        self.subs.append(topic)
        self.cbs[topic] = cb

    def get_logger(self):
        node = self

        class _Log:
            def info(self, m):
                node.lines.append(('info', m))

            def error(self, m):
                node.lines.append(('error', m))

            def warn(self, m):
                node.lines.append(('warn', m))
        return _Log()


def _stamp(msg, t):
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9))
    return msg


def _image(t):
    from sensor_msgs.msg import Image
    return _stamp(Image(height=48, width=64, encoding='bgr8', step=192, data=bytes(3 * 48 * 64)), t)


def _imu(t, wz):
    return _stamp(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)),
                                  angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=wz)), t)


def _stub_recognition(vo):
    rig = vo.CameraRig(K, 640, 480, XYZ, RPY)
    backend = SimpleNamespace(method='stereo', rig=rig, count=Counter(), cov_scale=21.36,
                              front=SimpleNamespace(conditions=lambda: dict(detector='fake')),
                              set_rig=lambda r: setattr(backend, 'rig', r))
    calls = []
    rec = SimpleNamespace(ground=object(), backend=backend, alpha=0.002, null_min=499, top_k=5,
                          null_prior=np.zeros(0), last_dt_img=float('nan'), last_add_s=0.0,
                          add=lambda *a, **kw: calls.append((a, kw)) or True,
                          set_camera=lambda *a: setattr(rec, 'ground', object()))
    return rec, calls


def _stereo_params(tau=-0.028):
    return {'loop.camera.image_topic': LEFT_T, 'loop.camera.camera_info_topic': '/cam/info',
            'loop.camera.camera_xyz': XYZ[0], 'loop.camera.camera_rpy': RPY[0],
            'camera_vo.image_topics': [LEFT_T, RIGHT_T], 'camera_vo.imu_topic': IMU_T,
            'camera_vo.camera_xyz': [*XYZ[0], *XYZ[1]], 'camera_vo.camera_rpy': [*RPY[0], *RPY[1]],
            'loop.camera.stereo_time_offset': tau}


def _stereo_input(mods, tau=-0.028, right_lag=-0.032, n=10, rig_params=None):
    """A stereo input with left images at 10.0 + 0.1 k, their right partners at +right_lag, poses x = t."""
    vo, m = mods
    rec, calls = _stub_recognition(vo)
    node = _Node(declared={**_stereo_params(tau), **(rig_params or {})})
    inp = m.CameraLoopInput(node, None, lambda ns: gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(ns * 1e-9, 0.0, 0.0)), rec)
    for k in range(n):
        inp._on_image(_image(round(10.0 + 0.1 * k, 3)))
        if right_lag is not None:
            inp._on_right(_image(round(10.0 + 0.1 * k + right_lag, 3)))
    return inp, rec, calls, node


# ------------------------------------------------------------------ U7: stereo
def test_the_stereo_input_subscribes_to_the_right_image_and_the_imu_of_camera_vo(mods):
    inp, rec, calls, node = _stereo_input(mods)
    assert node.subs == ['/cam/info', LEFT_T, RIGHT_T, IMU_T]
    assert inp.right_topic == RIGHT_T and inp.tau == -0.028
    assert [l for k, l in node.lines if k == 'warn'] == []            # loop.camera and camera_vo agree


def test_two_images_per_keyframe_item_at_the_keyframe_stamp_stereo_at_stamp_minus_tau(mods):
    """The item image is the one nearest the keyframe stamp (no tau); the stereo image the one nearest
    stamp - tau (tau = -0.028 s: 28 ms later), its D read at its content instant stamp + tau (its level frame at its
    stamp: test_the_stereo_images_times_are_the_offline_experiments...)."""
    inp, rec, calls, _ = _stereo_input(mods)
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    (args, kw), = calls
    item_D, st = args[4], kw['stereo']
    assert item_D.x() == pytest.approx(10.5, abs=1e-6)                 # the 10.5 image, its own stamp
    assert rec.last_dt_img == pytest.approx(-0.03, abs=1e-6)
    assert st['D'].x() == pytest.approx(10.6 - 0.028, abs=1e-6)        # the 10.6 image's content instant
    assert st['left'] is not args[1] and st['right'] is not None
    # one keyframe where both rules pick the 10.5 image: the grey image is the item's, not decoded twice
    inp.keyframe(2, 10.49, 4.0, gtsam.Pose2())
    (args, kw) = calls[1]
    assert kw['stereo']['left'] is args[1] and kw['stereo']['D'].x() == pytest.approx(10.5 - 0.028, abs=1e-6)


def test_the_stereo_images_times_are_the_offline_experiments_not_one_time_for_all(mods):
    """Quality review S4 / spec S1: with a pose that is NOT linear in t (roll and x quadratic) a wrong time fails. As
    feat2.py reads them: D at the content instant stamp + tau (line 152), level <- body at the stamp (line 134), T_rl
    from the navigation at the two stamps (line 123) — not everything at stamp + tau."""
    vo, m = mods
    cpr = sys.modules['stonefish_slam.core.camera_place_recognition']
    roll = lambda t: 0.3 * (t - 10.0) ** 2                                       # noqa: E731
    pos = lambda t: 2.0 * (t - 10.0) ** 2                                        # noqa: E731

    def pose(ns):
        t = ns * 1e-9
        return gtsam.Pose3(gtsam.Rot3.Roll(roll(t)), gtsam.Point3(pos(t), 0.0, 0.0))

    def matrix(t):
        return np.asarray(pose(round(t * 1e9)).matrix())

    inp, rec, calls, _ = _stereo_input(mods)
    inp.pose3_at = pose
    rig = rec.backend.rig
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    st = calls[0][1]['stereo']
    t_l, t_r, tau = 10.6, 10.568, -0.028                                          # the stereo image, its right partner
    # D: the navigation at the content instant (x = 2 (t - 10)^2 at 10.572), the item's would be at 10.5
    assert st['D'].x() == pytest.approx(pos(t_l + tau), abs=1e-9) and abs(pos(t_l + tau) - pos(t_l)) > 0.05
    # R_lb: the attitude at the stamp, not at stamp + tau (they differ by 0.0098 rad of roll)
    want = cpr.level_from_body(matrix(t_l)[:3, :3])
    np.testing.assert_allclose(st['R_lb'], want, atol=1e-12)
    assert not np.allclose(st['R_lb'], cpr.level_from_body(matrix(t_l + tau)[:3, :3]), atol=1e-4)
    # T_rl: the navigation's motion from the left stamp to the right stamp (no IMU samples: its attitude difference)
    M = np.linalg.inv(matrix(t_l)) @ matrix(t_r)
    np.testing.assert_allclose(st['T_rl'], vo.right_from_left(rig.T_bc[0], rig.T_bc[1], M), atol=1e-9)
    M_wrong = np.linalg.inv(matrix(t_l + tau)) @ matrix(t_r + tau)
    assert not np.allclose(st['T_rl'], vo.right_from_left(rig.T_bc[0], rig.T_bc[1], M_wrong), atol=1e-6)


def test_the_right_camera_is_placed_at_its_own_stamp_by_gyro_rotation_and_navigation_translation(mods):
    vo, _ = mods
    inp, rec, calls, _ = _stereo_input(mods)
    rig = rec.backend.rig
    inp.keyframe(1, 10.53, 4.0, gtsam.Pose2())
    t_l, t_r = 10.6, 10.568                                            # the stereo image and its right partner
    M = vo.se3(np.eye(3), np.array([t_r - t_l, 0.0, 0.0]))             # navigation: 1 m/s along x
    np.testing.assert_allclose(calls[0][1]['stereo']['T_rl'], vo.right_from_left(rig.T_bc[0], rig.T_bc[1], M), atol=1e-9)
    assert inp.count['no_gyro'] == 1                                    # no IMU sample: the navigation's attitude
    for k in range(300):                                               # IMU 100 Hz, 0.5 rad/s yaw
        inp._on_imu(_imu(9.0 + 0.01 * k, 0.5))
    inp.keyframe(2, 10.53, 4.0, gtsam.Pose2())
    M[:3, :3], _ = cv2.Rodrigues(np.array([0.0, 0.0, 0.5 * (t_r - t_l)]))
    np.testing.assert_allclose(calls[1][1]['stereo']['T_rl'], vo.right_from_left(rig.T_bc[0], rig.T_bc[1], M), atol=1e-6)
    assert inp.count['no_gyro'] == 1


def test_no_right_image_or_no_pose_costs_the_stereo_frame_not_the_entry(mods):
    inp, rec, calls, _ = _stereo_input(mods, right_lag=None)
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    st = calls[0][1]['stereo']
    assert st['right'] is None and st['T_rl'] is None and inp.count['no_right'] == 1
    inp, rec, calls, _ = _stereo_input(mods)
    # poses only around the item image (10.5 s): none at any stereo image's content instant (stamp - 28 ms)
    inp.pose3_at = lambda ns: gtsam.Pose3() if 10.49 <= ns * 1e-9 <= 10.51 else None
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    assert calls[0][1]['stereo'] is None and inp.count['no_stereo_image'] == 1


def test_no_navigation_pose_at_the_right_stamp_is_no_stereo_frame_never_a_synchronous_pair(mods):
    """Spec review S3: the right image is there, the navigation has no pose at its stamp (the left stamp and its
    content instant are covered): no T_rl and no right image handed on — the pair is not attempted — and
    ``no_motion`` counts it. The entry itself is still made."""
    inp, rec, calls, _ = _stereo_input(mods)
    right_stamp = 10.568                                                # the right partner of the 10.6 left image
    real = inp.pose3_at
    inp.pose3_at = lambda ns: None if abs(ns * 1e-9 - right_stamp) < 1e-6 else real(ns)
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    st = calls[0][1]['stereo']
    assert st is not None and st['left'] is not None                    # the stereo image itself was found
    assert st['right'] is None and st['T_rl'] is None
    assert inp.count['no_motion'] == 1 and inp.count['no_right'] == 0


def test_the_right_partner_is_the_nearest_within_half_the_left_streams_own_period_else_none(mods):
    """Quality review S3: no hand constant — half the left period, the period from the left images' own stamps. The
    same 80 ms offset is a partner in a 5 Hz stream and none in a 10 Hz one; a hole in the right stream is no partner
    (V00 paired the nearest without a bound: equal wherever the right stream is whole)."""
    # 5 Hz left images, right images 80 ms after them: |dt| 0.08 <= 0.1 — paired
    inp, rec, calls, _ = _stereo_input(mods, n=0)
    for k in range(6):
        inp._on_image(_image(round(10.0 + 0.2 * k, 3)))
        inp._on_right(_image(round(10.0 + 0.2 * k + 0.08, 3)))
    assert inp.keyframe(1, 10.63, 4.0, gtsam.Pose2()) is True
    st = calls[0][1]['stereo']
    assert st['right'] is not None and st['T_rl'] is not None and inp.count['right_too_far'] == 0
    # 10 Hz left images, the only right image 80 ms after the 10.6 one: 0.08 > 0.05 — not paired
    inp, rec, calls, _ = _stereo_input(mods, right_lag=None)
    inp._on_right(_image(10.68))
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    st = calls[0][1]['stereo']
    assert st['left'] is not None and st['right'] is None and st['T_rl'] is None
    assert inp.count['right_too_far'] == 1 and inp.count['no_right'] == 0 and inp.count['no_motion'] == 0
    # a hole in the right stream (the only right image is 0.6 s from the left one): not paired either
    inp, rec, calls, _ = _stereo_input(mods, right_lag=None)
    inp._on_right(_image(10.0))
    inp.keyframe(1, 10.53, 4.0, gtsam.Pose2())
    assert calls[0][1]['stereo']['right'] is None and inp.count['right_too_far'] == 1
    # the edge: 45 ms after is still a partner at 10 Hz (nearest, and within 50 ms)
    inp, rec, calls, _ = _stereo_input(mods, right_lag=0.045)
    inp.keyframe(1, 10.53, 4.0, gtsam.Pose2())
    assert calls[0][1]['stereo']['right'] is not None and inp.count['right_too_far'] == 0
    # one left image: no period, so no partner can be vouched for
    inp, rec, calls, _ = _stereo_input(mods, n=1)
    inp._on_right(_image(10.0))
    inp.keyframe(1, 10.0, 4.0, gtsam.Pose2())
    assert calls[0][1]['stereo']['right'] is None and inp.count['right_too_far'] == 1


def test_right_images_are_pruned_to_the_partner_of_the_oldest_left_image_kept(mods):
    inp, rec, calls, _ = _stereo_input(mods)
    inp.keyframe(1, 10.5, 4.0, gtsam.Pose2())
    inp.keyframe(2, 10.8, 4.0, gtsam.Pose2())                          # prunes the left images before 10.5
    assert inp.images[0][0] == pytest.approx(10.5) and inp.right[0][0] == pytest.approx(10.468)
    inp._on_image(_image(3.0))                                         # a bag played again: both buffers restart
    inp._on_right(_image(3.0))
    assert [round(t, 3) for t, _ in inp.images] == [3.0] and [round(t, 3) for t, _ in inp.right] == [3.0]


def test_the_stereo_rig_comes_from_camera_vo_mounts_and_a_bad_pair_is_an_error_not_a_crash(mods):
    inp, rec, calls, node = _stereo_input(mods)
    rec.ground, got = None, []
    rec.backend.set_rig = got.append
    info = SimpleNamespace(k=K.ravel(), width=640, height=480)
    inp._on_info(info)
    assert len(got) == 1 and got[0].stereo and got[0].baseline == pytest.approx(0.12) and rec.ground is not None
    bad = [0.30, -0.06, 0.0, 0.30, 0.06, 0.1]                           # a right camera 0.1 m below: not rectified
    inp, rec, calls, node = _stereo_input(mods, rig_params={'camera_vo.camera_xyz': bad})
    rec.ground = None
    for _ in range(5):                                                  # a CameraInfo per image: said once (review S5)
        inp._on_info(info)
    assert rec.ground is None and len([l for k, l in node.lines if k == 'error' and 'rig unusable' in l]) == 1


# ------------------------------------------------------------------ U7: ground unchanged
def test_the_ground_method_chooses_its_image_as_before_and_subscribes_to_no_right_image(mods, tmp_path):
    """loop.camera.method ground: the left image nearest the keyframe stamp, camera_vo's time offset unused, no
    right-image or IMU subscription, no stereo input handed to add, no extra counters."""
    vo, m = mods
    cpr = sys.modules['stonefish_slam.core.camera_place_recognition']
    voc = tmp_path / 'voc.npz'
    cpr.train_vocabulary([np.random.default_rng(1).integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(5)],
                         k=32, iters=2).save(str(voc))
    node = _Node(overrides={'loop.camera.vocabulary': str(voc), 'loop.camera.method': 'ground'},
                 declared={'camera_vo.time_offset': 0.3, 'camera_vo.imu_topic': IMU_T,
                           'camera_vo.image_topics': [LEFT_T, RIGHT_T]})
    inp = m.CameraLoopInput.create(node, None, lambda ns: gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(ns * 1e-9, 0, 0)))
    assert inp is not None and inp.stereo is False and inp.recognition.backend.method == 'ground'
    assert node.subs == ['/bluerov2/stereo/left/camera_info', '/bluerov2/stereo/left/image_color']
    inp.recognition.set_camera(K, np.eye(4))
    calls = []
    inp.recognition.add = lambda *a, **kw: calls.append((a, kw)) or True
    for k in range(10):
        inp._on_image(_image(round(10.0 + 0.1 * k, 3)))
    assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
    assert calls[0][1] == {} and calls[0][0][4].x() == pytest.approx(10.5, abs=1e-6)     # the 10.5 image, no tau
    assert inp.recognition.last_dt_img == pytest.approx(-0.03, abs=1e-6)
    assert set(inp.count) == {'keyframes', 'added', 'no_image', 'no_pose', 'no_floor', 'error', 'received', 'lost'}


# ------------------------------------------------------------------ U6: create
def _voc(tmp_path):
    cpr = sys.modules['stonefish_slam.core.camera_place_recognition']
    path = tmp_path / 'voc.npz'
    cpr.train_vocabulary([np.random.default_rng(1).integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(5)],
                         k=32, iters=2).save(str(path))
    return str(path)


def test_the_stereo_method_without_torch_or_cuda_or_weights_is_off_not_replaced(mods, tmp_path, monkeypatch):
    """U6: torch missing, no CUDA for device 'auto', weights missing: create() is None with an error in the log; it
    does not hand back a bird's-eye camera. An unknown method is the same."""
    vo, m = mods
    voc = _voc(tmp_path)
    base = {'loop.camera.vocabulary': voc, 'loop.camera.method': 'stereo'}
    monkeypatch.setitem(sys.modules, 'torch', None)                     # import torch fails
    node = _Node(overrides=base)
    assert m.CameraLoopInput.create(node, None, lambda ns: None) is None and node.subs == []
    errors = [l for k, l in node.lines if k == 'error']
    # the log names the exception class; a halted import is ModuleNotFoundError, a subclass of ImportError
    assert len(errors) == 1 and 'stereo method cannot start' in errors[0] \
        and any(name in errors[0] for name in ('ImportError', 'ModuleNotFoundError'))
    for fake_cuda, weights, says in ((False, str(tmp_path), 'CUDA'), (True, str(tmp_path / 'none'), 'weights not on disk')):
        torch = types.ModuleType('torch')
        torch.set_num_threads = lambda n: None
        torch.cuda = SimpleNamespace(is_available=lambda: fake_cuda)
        torch.hub = SimpleNamespace(set_dir=lambda d: None, get_dir=lambda: weights)
        torch.device = lambda d: d
        lg = types.ModuleType('lightglue')
        lg.SuperPoint = lg.LightGlue = lambda **kw: SimpleNamespace(eval=lambda: SimpleNamespace(to=lambda d: None))
        monkeypatch.setitem(sys.modules, 'torch', torch)
        monkeypatch.setitem(sys.modules, 'lightglue', lg)
        node = _Node(overrides=base)
        assert m.CameraLoopInput.create(node, None, lambda ns: None) is None and node.subs == []
        assert says in [l for k, l in node.lines if k == 'error'][0]
    node = _Node(overrides={**base, 'loop.camera.method': 'orb'})
    assert m.CameraLoopInput.create(node, None, lambda ns: None) is None and "'orb'" in node.lines[-1][1]


def _fake_front_end(monkeypatch, tmp_path):
    """Fake torch and lightglue modules and the two weight files on disk: a front end that builds on a CPU."""
    weights = tmp_path / 'w'
    (weights / 'checkpoints').mkdir(parents=True, exist_ok=True)
    lf = sys.modules['stonefish_slam.core.learned_features']
    (weights / 'checkpoints' / lf.SUPERPOINT_FILE).write_bytes(b'sp')
    (weights / 'checkpoints' / lf.LIGHTGLUE_FILE).write_bytes(b'lg')
    net = lambda **kw: SimpleNamespace(eval=lambda: SimpleNamespace(to=lambda d: object()))      # noqa: E731
    torch = types.ModuleType('torch')
    torch.set_num_threads = lambda n: None
    torch.cuda = SimpleNamespace(is_available=lambda: False)
    torch.hub = SimpleNamespace(set_dir=lambda d: None, get_dir=lambda: str(weights))
    torch.device = lambda d: d
    lg = types.ModuleType('lightglue')
    lg.SuperPoint = lg.LightGlue = net
    monkeypatch.setitem(sys.modules, 'torch', torch)
    monkeypatch.setitem(sys.modules, 'lightglue', lg)


def _create_stereo(mods, tmp_path, monkeypatch, **overrides):
    vo, m = mods
    _fake_front_end(monkeypatch, tmp_path)
    node = _Node(overrides={'loop.camera.vocabulary': _voc(tmp_path),
                            'loop.camera.device': 'cpu', **overrides})
    pose = lambda ns: gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(ns * 1e-9, 0.0, 0.0))     # noqa: E731
    return m.CameraLoopInput.create(node, None, pose), node


@pytest.mark.parametrize('key, value', [
    ('stereo_cov_scale', 0.0), ('stereo_cov_scale', -21.36), ('stereo_cov_scale', float('nan')),
    ('stereo_cov_scale', float('inf')), ('stereo_time_offset', float('nan')), ('max_keypoints', 0),
    ('detector_resize', -1), ('torch_threads', 0), ('device', 'tpu')])
def test_a_stereo_setting_that_cannot_be_used_is_a_value_error_naming_it_not_a_missing_dependency(
        mods, tmp_path, monkeypatch, key, value):
    """Quality review S6: checked at load, each with its own message; the front end (fake, would build) is never
    reached, and the log does not say a dependency is missing."""
    inp, node = _create_stereo(mods, tmp_path, monkeypatch, **{f'loop.camera.{key}': value})
    assert inp is None and node.subs == []
    errors = [l for k, l in node.lines if k == 'error']
    assert len(errors) == 1 and f'loop.camera.{key}' in errors[0] and 'cannot start' not in errors[0]
    assert repr(value) in errors[0] and 'sonar loops only' in errors[0]


def test_the_configured_tau_reaches_the_stereo_image_selection(mods, tmp_path, monkeypatch):
    """Spec review S2: tau is config (loop.camera.stereo_time_offset, default -0.028 s, source in config/slam.yaml) and
    method stereo applies it — the stereo image is the one nearest (keyframe stamp - tau) and its D is read at stamp +
    tau — through create(), not through a hand-set attribute."""
    for overrides, tau, image in (({}, -0.028, 10.6), ({'loop.camera.stereo_time_offset': 0.0}, 0.0, 10.5),
                                  ({'loop.camera.stereo_time_offset': -0.1}, -0.1, 10.6)):
        inp, node = _create_stereo(mods, tmp_path, monkeypatch, **overrides)
        assert inp is not None and inp.tau == tau
        inp._on_info(SimpleNamespace(k=K.ravel(), width=640, height=480))
        calls = []
        inp.recognition.add = lambda *a, **kw: calls.append((a, kw)) or True
        for k in range(10):
            inp._on_image(_image(round(10.0 + 0.1 * k, 3)))
            inp._on_right(_image(round(10.0 + 0.1 * k - 0.032, 3)))
        assert inp.keyframe(1, 10.53, 4.0, gtsam.Pose2()) is True
        (args, kw), = calls
        assert args[4].x() == pytest.approx(10.5, abs=1e-6)                     # the item image: nearest the keyframe
        assert kw['stereo']['D'].x() == pytest.approx(image + tau, abs=1e-6), (overrides, kw['stereo']['D'].x())
        assert f'stereo_time_offset {tau} s' in [l for k, l in node.lines if k == 'info' and 'stereo,' in l][0]


def test_the_stereo_method_with_a_front_end_builds_the_backend_and_no_null_prior(mods, tmp_path, monkeypatch):
    vo, m = mods
    # camera_vo may have declared its own keys: the loop reads them, declares only the rest
    inp, node = _create_stereo(mods, tmp_path, monkeypatch, **{'loop.camera.null_prior': '/some/ground_prior.npz'})
    assert inp is not None and inp.stereo and inp.tau == -0.028
    assert node.subs == ['/bluerov2/stereo/left/camera_info', '/bluerov2/stereo/left/image_color',
                         '/bluerov2/stereo/right/image_color', '/bluerov2/imu']
    rec = inp.recognition
    assert rec.backend.method == 'stereo' and rec.backend.cov_scale == 21.36 and len(rec.null_prior) == 0
    assert rec.null_conditions()['method'] == 'stereo' and rec.null_conditions()['max_keypoints'] == 2048
    assert [l for k, l in node.lines if k == 'warn' and 'ignored' in l] and not [1 for k, _ in node.lines if k == 'error']
    # torch's thread count is process-wide: said once, at INFO (quality review S1)
    said = [l for k, l in node.lines if k == 'info' and 'whole process' in l]
    assert len(said) == 1 and 'torch_threads 2' in said[0]
